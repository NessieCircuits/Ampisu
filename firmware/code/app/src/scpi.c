#include "scpi.h"

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "channel.h"
#include "channel_manager.h"

LOG_MODULE_REGISTER(scpi, CONFIG_APP_LOG_LEVEL);

#define SCPI_STACK_SIZE 2048
#define SCPI_PRIORITY 6
#define SCPI_LINE_MAX 128

static const struct device* scpi_uart_dev = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart1));

/* Minimal depth-1 SCPI error queue: holds only the most recent error, which
 * is cleared when read via SYSTem:ERRor?. A real IEEE 488.2 instrument keeps
 * a FIFO of several errors; this is a deliberate simplification. It is now
 * shared across both the UART and WebUSB interfaces (whichever produced the
 * error most recently), guarded by a mutex since scpi_execute() can be
 * called concurrently from either. */
struct scpi_error {
  int code;
  const char* message;
};
static struct scpi_error last_error = {0, "No error"};
static K_MUTEX_DEFINE(error_mutex);

/* Accumulates one command's response. scpi_format() is a no-op once a
 * response has already been written - a command produces at most one
 * reply. */
struct scpi_out {
  char* buf;
  size_t cap;
  size_t len;
};

static void scpi_set_error(int code, const char* message) {
  k_mutex_lock(&error_mutex, K_FOREVER);
  last_error.code = code;
  last_error.message = message;
  k_mutex_unlock(&error_mutex);
  LOG_WRN("SCPI error %d: %s", code, message);
}

static void scpi_format(struct scpi_out* out, const char* fmt, ...) {
  if (out->len > 0) {
    return;
  }

  va_list args;
  va_start(args, fmt);
  int ret = vsnprintf(out->buf, out->cap, fmt, args);
  va_end(args);

  out->len = (ret < 0) ? 0 : MIN((size_t)ret, out->cap - 1);
}

/*
 * Match a header token against a keyword's SCPI short and long form
 * (case-insensitive, e.g. short "VOLT" / long "VOLTAGE"). On match, *rest is
 * set to whatever follows the matched keyword in the token (e.g. a trailing
 * channel digit, or "" if nothing follows).
 */
static bool match_keyword(const char* token, const char* short_form, const char* long_form, const char** rest) {
  size_t long_len = strlen(long_form);
  size_t short_len = strlen(short_form);

  if (strncasecmp(token, long_form, long_len) == 0) {
    *rest = token + long_len;
    return true;
  }
  if (strncasecmp(token, short_form, short_len) == 0) {
    *rest = token + short_len;
    return true;
  }
  return false;
}

/* Channel suffix is user-facing (1 or 2); channel_from_number (channel.h)
 * converts to the internal 0-indexed channel_t. */
static bool parse_channel_index(const char* rest, channel_t* channel_out) {
  if (*rest == '\0') {
    return false;
  }

  char* endptr;
  long number = strtol(rest, &endptr, 10);
  if (*endptr != '\0' || !channel_from_number(number, channel_out)) {
    return false;
  }

  return true;
}

static bool parse_bool_arg(const char* arg, bool* out) {
  if (strcasecmp(arg, "ON") == 0 || strcmp(arg, "1") == 0) {
    *out = true;
    return true;
  }
  if (strcasecmp(arg, "OFF") == 0 || strcmp(arg, "0") == 0) {
    *out = false;
    return true;
  }
  return false;
}

static char* trim(char* str) {
  while (*str == ' ' || *str == '\t') {
    str++;
  }
  if (*str == '\0') {
    return str;
  }

  char* end = str + strlen(str) - 1;
  while (end > str && (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n')) {
    *end = '\0';
    end--;
  }
  return str;
}

static void handle_common_command(const char* header, struct scpi_out* out) {
  if (strcasecmp(header, "*IDN?") == 0) {
    scpi_format(out, "Nessie Circuits,Ampisu,0,0.1\n");
  } else if (strcasecmp(header, "*RST") == 0) {
    disable_channel(CHANNEL_A);
    disable_channel(CHANNEL_B);
    aux_switch_set(false);
    set_channel_voltage(CHANNEL_A, 0.0f);
    set_channel_voltage(CHANNEL_B, 0.0f);
    set_channel_current(CHANNEL_A, 0.0f);
    set_channel_current(CHANNEL_B, 0.0f);
  } else if (strcasecmp(header, "*CLS") == 0) {
    scpi_set_error(0, "No error");
  } else if (strcasecmp(header, "*OPC?") == 0) {
    scpi_format(out, "1\n");
  } else if (strcasecmp(header, "*OPC") == 0) {
    /* Device is synchronous: nothing to wait for */
  } else {
    scpi_set_error(-113, "Undefined header");
  }
}

static void handle_source(const char* index_suffix, bool is_query, const char* seg2, const char* arg,
                           struct scpi_out* out) {
  channel_t channel;
  if (!parse_channel_index(index_suffix, &channel)) {
    scpi_set_error(-109, "Missing or invalid channel index");
    return;
  }

  const char* ignored;
  if (match_keyword(seg2, "VOLT", "VOLTAGE", &ignored)) {
    if (is_query) {
      scpi_format(out, "%.3f\n", (double)get_channel_voltage_setpoint(channel));
      return;
    }
    char* endptr;
    float value = strtof(arg, &endptr);
    if (endptr == arg) {
      scpi_set_error(-109, "Missing parameter");
      return;
    }
    if (set_channel_voltage(channel, value) != 0) {
      scpi_set_error(-200, "Execution error");
    }
  } else if (match_keyword(seg2, "CURR", "CURRENT", &ignored)) {
    if (is_query) {
      scpi_format(out, "%.3f\n", (double)get_channel_current_setpoint(channel));
      return;
    }
    char* endptr;
    float value = strtof(arg, &endptr);
    if (endptr == arg) {
      scpi_set_error(-109, "Missing parameter");
      return;
    }
    if (set_channel_current(channel, value) != 0) {
      scpi_set_error(-200, "Execution error");
    }
  } else {
    scpi_set_error(-113, "Undefined header");
  }
}

static void handle_output(const char* seg1, const char* seg2, bool is_query, const char* arg,
                           struct scpi_out* out) {
  const char* index_suffix;
  if (!match_keyword(seg1, "OUTP", "OUTPUT", &index_suffix)) {
    scpi_set_error(-113, "Undefined header");
    return;
  }

  if (seg2 != NULL) {
    if (strcasecmp(seg2, "AUX") == 0) {
      if (is_query) {
        scpi_format(out, "%d\n", aux_switch_get() ? 1 : 0);
        return;
      }

      bool enable;
      if (!parse_bool_arg(arg, &enable)) {
        scpi_set_error(-109, "Missing or invalid parameter");
        return;
      }
      if (aux_switch_set(enable) != 0) {
        scpi_set_error(-200, "Execution error");
      }
      return;
    }

    if (strcasecmp(seg2, "MODE") == 0) {
      if (!is_query) {
        scpi_set_error(-113, "Undefined header");
        return;
      }

      channel_t channel;
      if (!parse_channel_index(index_suffix, &channel)) {
        scpi_set_error(-109, "Missing or invalid channel index");
        return;
      }

      scpi_format(out, "%s\n", channel_in_current_limit(channel) ? "CC" : "CV");
      return;
    }

    scpi_set_error(-113, "Undefined header");
    return;
  }

  channel_t channel;
  if (!parse_channel_index(index_suffix, &channel)) {
    scpi_set_error(-109, "Missing or invalid channel index");
    return;
  }

  if (is_query) {
    scpi_format(out, "%d\n", channel_is_enabled(channel) ? 1 : 0);
    return;
  }

  bool enable;
  if (!parse_bool_arg(arg, &enable)) {
    scpi_set_error(-109, "Missing or invalid parameter");
    return;
  }

  int ret = enable ? enable_channel(channel) : disable_channel(channel);
  if (ret != 0) {
    scpi_set_error(-200, "Execution error");
  }
}

static void handle_measure(const char* index_suffix, const char* seg2, struct scpi_out* out) {
  channel_t channel;
  if (!parse_channel_index(index_suffix, &channel)) {
    scpi_set_error(-109, "Missing or invalid channel index");
    return;
  }

  float voltage, current;
  get_channel_measurements(channel, &voltage, &current, NULL);

  const char* ignored;
  if (match_keyword(seg2, "VOLT", "VOLTAGE", &ignored)) {
    scpi_format(out, "%.3f\n", (double)voltage);
  } else if (match_keyword(seg2, "CURR", "CURRENT", &ignored)) {
    scpi_format(out, "%.3f\n", (double)current);
  } else {
    scpi_set_error(-113, "Undefined header");
  }
}

static void handle_system(const char* seg2, bool is_query, struct scpi_out* out) {
  const char* ignored;
  if (!is_query || !match_keyword(seg2, "ERR", "ERROR", &ignored)) {
    scpi_set_error(-113, "Undefined header");
    return;
  }

  k_mutex_lock(&error_mutex, K_FOREVER);
  int code = last_error.code;
  const char* message = last_error.message;
  last_error.code = 0;
  last_error.message = "No error";
  k_mutex_unlock(&error_mutex);

  scpi_format(out, "%d,\"%s\"\n", code, message);
}

void scpi_execute(const char* line, char* response, size_t response_cap, size_t* response_len) {
  char line_copy[SCPI_LINE_MAX];
  strncpy(line_copy, line, sizeof(line_copy) - 1);
  line_copy[sizeof(line_copy) - 1] = '\0';

  struct scpi_out out = {.buf = response, .cap = response_cap, .len = 0};

  char* trimmed = trim(line_copy);
  if (*trimmed == '\0') {
    *response_len = 0;
    return;
  }

  LOG_DBG("SCPI: '%s'", trimmed);

  if (trimmed[0] == '*') {
    handle_common_command(trimmed, &out);
    *response_len = out.len;
    return;
  }

  /* Split off the argument (if any) at the first whitespace */
  char* header = trimmed;
  char* arg = "";
  char* space = strpbrk(trimmed, " \t");
  if (space != NULL) {
    *space = '\0';
    arg = trim(space + 1);
  }

  bool is_query = false;
  size_t header_len = strlen(header);
  if (header_len > 0 && header[header_len - 1] == '?') {
    is_query = true;
    header[header_len - 1] = '\0';
  }

  char* colon = strchr(header, ':');
  char* seg1 = header;
  char* seg2 = NULL;
  if (colon != NULL) {
    *colon = '\0';
    seg2 = colon + 1;
  }

  const char* rest;
  if (match_keyword(seg1, "SOUR", "SOURCE", &rest)) {
    if (seg2 == NULL) {
      scpi_set_error(-109, "Missing parameter");
    } else {
      handle_source(rest, is_query, seg2, arg, &out);
    }
  } else if (match_keyword(seg1, "OUTP", "OUTPUT", &rest)) {
    handle_output(seg1, seg2, is_query, arg, &out);
  } else if (match_keyword(seg1, "MEAS", "MEASURE", &rest)) {
    if (seg2 == NULL || !is_query) {
      scpi_set_error(-113, "Undefined header");
    } else {
      handle_measure(rest, seg2, &out);
    }
  } else if (match_keyword(seg1, "SYST", "SYSTEM", &rest)) {
    ARG_UNUSED(rest);
    if (seg2 == NULL) {
      scpi_set_error(-113, "Undefined header");
    } else {
      handle_system(seg2, is_query, &out);
    }
  } else {
    scpi_set_error(-113, "Undefined header");
  }

  *response_len = out.len;
}

static void scpi_thread(void* arg1, void* arg2, void* arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  char line[SCPI_LINE_MAX];
  size_t len = 0;

  LOG_INF("SCPI thread started");

  while (1) {
    unsigned char c;
    if (uart_poll_in(scpi_uart_dev, &c) == 0) {
      if (c == '\r') {
        continue;
      }
      if (c == '\n') {
        line[len] = '\0';

        char response[SCPI_RESPONSE_MAX];
        size_t response_len;
        scpi_execute(line, response, sizeof(response), &response_len);
        for (size_t i = 0; i < response_len; i++) {
          uart_poll_out(scpi_uart_dev, response[i]);
        }

        len = 0;
        continue;
      }
      if (len < sizeof(line) - 1) {
        line[len++] = (char)c;
      } else {
        len = 0;
        scpi_set_error(-100, "Input buffer overflow");
      }
    } else {
      k_msleep(5);
    }
  }
}

static K_THREAD_STACK_DEFINE(scpi_stack, SCPI_STACK_SIZE);
static struct k_thread scpi_thread_data;

int scpi_init(void) {
  if (!device_is_ready(scpi_uart_dev)) {
    LOG_ERR("SCPI UART device not ready");
    return -ENODEV;
  }

  /*
   * This CDC-ACM UART only arms its first USB OUT transfer (i.e. starts
   * actually receiving bytes into its internal ring buffer) once
   * uart_irq_rx_enable() has been called - uart_poll_in() alone never
   * triggers that. No callback is registered: bytes are still drained by
   * polling uart_poll_in() from scpi_thread() below.
   */
  uart_irq_rx_enable(scpi_uart_dev);

  k_thread_create(&scpi_thread_data, scpi_stack, K_THREAD_STACK_SIZEOF(scpi_stack), scpi_thread, NULL, NULL, NULL,
                  SCPI_PRIORITY, 0, K_NO_WAIT);
  k_thread_name_set(&scpi_thread_data, "scpi");
  LOG_INF("SCPI thread created");

  return 0;
}
