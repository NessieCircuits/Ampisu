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
#include "cal.h"
#include "pon.h"
#include "prereg.h"

LOG_MODULE_REGISTER(scpi, CONFIG_APP_LOG_LEVEL);

#define SCPI_STACK_SIZE 2048
#define SCPI_PRIORITY 6
#define SCPI_LINE_MAX 128

/* Raw ADC samples averaged per CALibration<n>:ADC query */
#define CAL_ADC_SAMPLES 16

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
    channel_manager_set_cal_mode(false);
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

/* Map a channel manager setter's error to an SCPI error */
static void report_setter_error(int ret) {
  if (ret == -EBUSY) {
    scpi_set_error(-221, "Settings conflict: calibration mode");
  } else if (ret != 0) {
    scpi_set_error(-200, "Execution error");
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
    report_setter_error(set_channel_voltage(channel, value));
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
    report_setter_error(set_channel_current(channel, value));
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

  report_setter_error(enable ? enable_channel(channel) : disable_channel(channel));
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
    scpi_format(out, "%.4f\n", (double)current);
  } else {
    scpi_set_error(-113, "Undefined header");
  }
}

static bool parse_floats(const char* arg, float* values, int n);

/*
 * SYSTem:PON?    "<on>,<v1>,<i1>,<on1>,<v2>,<i2>,<on2>,<aux>"
 * SYSTem:PON <on>,<v1>,<i1>,<on1>,<v2>,<i2>,<on2>,<aux>    Store the power-on state
 */
static void handle_power_on(const char* rest, bool is_query, const char* arg, struct scpi_out* out) {
  struct pon_state state;

  if (*rest != '\0') {
    scpi_set_error(-113, "Undefined header");
  } else if (is_query) {
    pon_get(&state);
    scpi_format(out, "%d,%.3f,%.3f,%d,%.3f,%.3f,%d,%d\n", state.enabled ? 1 : 0,
                (double)state.channel[CHANNEL_A].voltage, (double)state.channel[CHANNEL_A].current,
                state.channel[CHANNEL_A].enabled ? 1 : 0, (double)state.channel[CHANNEL_B].voltage,
                (double)state.channel[CHANNEL_B].current, state.channel[CHANNEL_B].enabled ? 1 : 0,
                state.aux_enabled ? 1 : 0);
  } else {
    float v[8];
    static const int flags[] = {0, 3, 6, 7}; /* on, on1, on2, aux: must be 0 or 1 */

    if (!parse_floats(arg, v, ARRAY_SIZE(v))) {
      scpi_set_error(-109, "Missing parameter");
      return;
    }
    for (int i = 0; i < ARRAY_SIZE(flags); i++) {
      if (v[flags[i]] != 0.0f && v[flags[i]] != 1.0f) {
        scpi_set_error(-222, "Data out of range");
        return;
      }
    }
    state = (struct pon_state){
        .enabled = v[0] != 0.0f,
        .channel = {{.voltage = v[1], .current = v[2], .enabled = v[3] != 0.0f},
                    {.voltage = v[4], .current = v[5], .enabled = v[6] != 0.0f}},
        .aux_enabled = v[7] != 0.0f,
    };
    int ret = pon_set(&state);
    if (ret == -EINVAL) {
      scpi_set_error(-222, "Data out of range");
    } else if (ret != 0) {
      scpi_set_error(-200, "Execution error");
    }
  }
}

static void handle_system(const char* seg2, bool is_query, const char* arg, struct scpi_out* out) {
  const char* ignored;
  const char* rest;
  if (match_keyword(seg2, "PON", "PON", &rest)) {
    handle_power_on(rest, is_query, arg, out);
    return;
  }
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

/* Whole-token keyword match (unlike match_keyword, nothing may follow) */
static bool keyword_is(const char* token, const char* short_form, const char* long_form) {
  const char* rest;
  return token != NULL && match_keyword(token, short_form, long_form, &rest) && *rest == '\0';
}

/* Parse exactly n comma-separated floats */
static bool parse_floats(const char* arg, float* values, int n) {
  const char* p = arg;
  for (int i = 0; i < n; i++) {
    char* end;
    values[i] = strtof(p, &end);
    if (end == p) {
      return false;
    }
    while (*end == ' ') {
      end++;
    }
    if (i < n - 1) {
      if (*end != ',') {
        return false;
      }
      end++;
    } else if (*end != '\0') {
      return false;
    }
    p = end;
  }
  return true;
}

static bool require_cal_mode(void) {
  if (!channel_manager_cal_mode()) {
    scpi_set_error(-221, "Settings conflict: CAL:STAT OFF");
    return false;
  }
  return true;
}

/*
 * CALibration:STATe ON|OFF / CALibration:STATe?
 * CALibration:SAVE <unix time>     (persist active calibration)
 * CALibration:DEFault              (active calibration := nominal)
 * CALibration:DATE?                (stored calibration time, 0 if none)
 */
static void handle_calibration_global(const char* seg2, bool is_query, const char* arg, struct scpi_out* out) {
  if (keyword_is(seg2, "STAT", "STATE")) {
    if (is_query) {
      scpi_format(out, "%d\n", channel_manager_cal_mode() ? 1 : 0);
      return;
    }
    bool enable;
    if (!parse_bool_arg(arg, &enable)) {
      scpi_set_error(-109, "Missing or invalid parameter");
      return;
    }
    if (channel_manager_set_cal_mode(enable) != 0) {
      scpi_set_error(-200, "Execution error");
    }
  } else if (keyword_is(seg2, "DATE", "DATE") && is_query) {
    scpi_format(out, "%u\n", cal_timestamp());
  } else if (keyword_is(seg2, "SAVE", "SAVE") && !is_query) {
    char* end;
    unsigned long timestamp = strtoul(arg, &end, 10);
    if (end == arg || *end != '\0') {
      scpi_set_error(-109, "Missing or invalid parameter");
      return;
    }
    if (require_cal_mode() && cal_save((uint32_t)timestamp) != 0) {
      scpi_set_error(-200, "Execution error");
    }
  } else if (keyword_is(seg2, "DEF", "DEFAULT") && !is_query) {
    if (require_cal_mode()) {
      cal_reset();
    }
  } else {
    scpi_set_error(-113, "Undefined header");
  }
}

/*
 * CALibration<n>:VSET|ISET|VSENse <gain>,<offset>     (and ? queries)
 * CALibration<n>:ISENse <gain>,<offset>,<A per V prereg>
 * CALibration<n>:PREReg <volts>                       (and ? query)
 * CALibration<n>:DAC:VOLTage|CURRent <code>
 * CALibration<n>:ADC:VOLTage?|CURRent?                (averaged raw code)
 *
 * Writes require calibration mode; coefficient and PREReg queries don't.
 */
static void handle_calibration_channel(channel_t channel, char* seg2, bool is_query, const char* arg,
                                       struct scpi_out* out) {
  char* seg3 = strchr(seg2, ':');
  if (seg3 != NULL) {
    *seg3++ = '\0';
  }

  if (keyword_is(seg2, "DAC", "DAC") || keyword_is(seg2, "ADC", "ADC")) {
    bool is_dac = keyword_is(seg2, "DAC", "DAC");
    bool current;
    if (keyword_is(seg3, "VOLT", "VOLTAGE")) {
      current = false;
    } else if (keyword_is(seg3, "CURR", "CURRENT")) {
      current = true;
    } else {
      scpi_set_error(-113, "Undefined header");
      return;
    }
    if (is_dac == is_query) {
      /* DAC is write-only, ADC is query-only */
      scpi_set_error(-113, "Undefined header");
      return;
    }
    if (!require_cal_mode()) {
      return;
    }
    if (is_dac) {
      char* end;
      unsigned long code = strtoul(arg, &end, 10);
      if (end == arg || *end != '\0' || code > 4095) {
        scpi_set_error(-222, "Data out of range");
        return;
      }
      if (channel_cal_write_dac(channel, current, (uint32_t)code) != 0) {
        scpi_set_error(-200, "Execution error");
      }
    } else {
      float average;
      if (channel_cal_read_adc(channel, current, CAL_ADC_SAMPLES, &average) != 0) {
        scpi_set_error(-200, "Execution error");
        return;
      }
      scpi_format(out, "%.2f\n", (double)average);
    }
    return;
  }

  if (seg3 != NULL) {
    scpi_set_error(-113, "Undefined header");
    return;
  }

  if (keyword_is(seg2, "PRER", "PREREG")) {
    if (is_query) {
      scpi_format(out, "%.3f\n", (double)prereg_get_voltage(channel));
      return;
    }
    char* end;
    float voltage = strtof(arg, &end);
    if (end == arg || *end != '\0') {
      scpi_set_error(-109, "Missing or invalid parameter");
      return;
    }
    if (!require_cal_mode()) {
      return;
    }
    int ret = channel_cal_set_prereg(channel, voltage);
    if (ret == -EINVAL) {
      scpi_set_error(-222, "Data out of range");
    } else if (ret != 0) {
      scpi_set_error(-200, "Execution error");
    }
    return;
  }

  struct cal_channel cal = *cal_get(channel);
  struct cal_line* line;
  bool with_prereg = false;
  if (keyword_is(seg2, "VSET", "VSET")) {
    line = &cal.vset;
  } else if (keyword_is(seg2, "ISET", "ISET")) {
    line = &cal.iset;
  } else if (keyword_is(seg2, "VSEN", "VSENSE")) {
    line = &cal.vsense;
  } else if (keyword_is(seg2, "ISEN", "ISENSE")) {
    line = &cal.isense;
    with_prereg = true;
  } else {
    scpi_set_error(-113, "Undefined header");
    return;
  }

  if (is_query) {
    if (with_prereg) {
      scpi_format(out, "%.7g,%.7g,%.7g\n", (double)line->gain, (double)line->offset, (double)cal.isense_prereg);
    } else {
      scpi_format(out, "%.7g,%.7g\n", (double)line->gain, (double)line->offset);
    }
    return;
  }

  float values[3];
  if (!parse_floats(arg, values, with_prereg ? 3 : 2)) {
    scpi_set_error(-109, "Missing or invalid parameter");
    return;
  }
  if (!require_cal_mode()) {
    return;
  }
  line->gain = values[0];
  line->offset = values[1];
  if (with_prereg) {
    cal.isense_prereg = values[2];
  }
  if (cal_set(channel, &cal) != 0) {
    scpi_set_error(-222, "Data out of range");
  }
}

static void handle_calibration(const char* index_suffix, char* seg2, bool is_query, const char* arg,
                               struct scpi_out* out) {
  if (*index_suffix == '\0') {
    handle_calibration_global(seg2, is_query, arg, out);
    return;
  }

  channel_t channel;
  if (!parse_channel_index(index_suffix, &channel)) {
    scpi_set_error(-109, "Missing or invalid channel index");
    return;
  }
  handle_calibration_channel(channel, seg2, is_query, arg, out);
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
  } else if (match_keyword(seg1, "CAL", "CALIBRATION", &rest)) {
    if (seg2 == NULL) {
      scpi_set_error(-113, "Undefined header");
    } else {
      handle_calibration(rest, seg2, is_query, arg, &out);
    }
  } else if (match_keyword(seg1, "SYST", "SYSTEM", &rest)) {
    ARG_UNUSED(rest);
    if (seg2 == NULL) {
      scpi_set_error(-113, "Undefined header");
    } else {
      handle_system(seg2, is_query, arg, &out);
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
