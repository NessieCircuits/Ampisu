/*
 * Simplified Command Parser Implementation
 * Supports commands:
 *   CH<n>:V=<voltage>  - Set voltage
 *   CH<n>:I=<current>  - Set current limit
 *   CH<n>:V?           - Read voltage
 *   CH<n>:I?           - Read current
 *   AUX:EN=<ON|OFF>    - Control aux switch
 */

#include "command_parser.h"
#include "ldo_control.h"
#include "measurement.h"

/* External function to control aux switch (defined in main.c) */
extern int aux_switch_set(bool enable);
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <strings.h>
#include <math.h>

LOG_MODULE_REGISTER(command_parser, CONFIG_APP_LOG_LEVEL);

#define CMD_BUFFER_SIZE 128
#define MAX_CHANNELS 2

/* --- Helper: trim whitespace --- */
static char *trim_whitespace(char *str) {
  char *end;

  while (isspace((unsigned char)*str))
    str++;
  if (*str == 0)
    return str;

  end = str + strlen(str) - 1;
  while (end > str && isspace((unsigned char)*end))
    end--;
  end[1] = '\0';
  return str;
}

/* --- Core parsing function (new interface) --- */
int command_parser_parse(const char *cmd_str, command_t *cmd) {
  char cmd_copy[CMD_BUFFER_SIZE];
  strncpy(cmd_copy, cmd_str, sizeof(cmd_copy) - 1);
  cmd_copy[sizeof(cmd_copy) - 1] = '\0';

  char *cmd_trimmed = trim_whitespace(cmd_copy);

  /* Initialize command structure */
  cmd->id = CMD_ID_NONE;
  cmd->channel = 0xFF;  /* Invalid channel by default */
  cmd->value1 = 0.0f;
  cmd->value2 = 0.0f;

  if (*cmd_trimmed == '\0') {
    return CMD_ERROR_INVALID;
  }

  LOG_DBG("Parsing command: '%s'", cmd_trimmed);

  /* Check for STATUS command: "STATUS?" */
  if (strncasecmp(cmd_trimmed, "STATUS?", 7) == 0) {
    cmd->id = CMD_ID_GET_STATUS;
    return CMD_SUCCESS;
  }

  /* Check for AUX command: "AUX:EN=<ON|OFF>" */
  if (strncasecmp(cmd_trimmed, "AUX", 3) == 0) {
    char *p = cmd_trimmed + 3;
    if (*p != ':') {
      LOG_ERR("Missing ':' after AUX");
      return CMD_ERROR_INVALID;
    }
    p++;  /* skip ':' */

    /* Expect "EN=" */
    if (strncasecmp(p, "EN=", 3) != 0) {
      LOG_ERR("AUX command requires EN parameter");
      return CMD_ERROR_INVALID;
    }
    p += 3;  /* skip "EN=" */

    /* Parse ON or OFF */
    bool enable;
    if (strncasecmp(p, "ON", 2) == 0 || strncmp(p, "1", 1) == 0) {
      enable = true;
    } else if (strncasecmp(p, "OFF", 3) == 0 || strncmp(p, "0", 1) == 0) {
      enable = false;
    } else {
      LOG_ERR("AUX:EN value must be ON or OFF");
      return CMD_ERROR_INVALID;
    }

    cmd->id = CMD_ID_AUX_ENABLE;
    cmd->value1 = enable ? 1.0f : 0.0f;
    return CMD_SUCCESS;
  }

  /* Expect "CH<n>:<param>=<value>" or "CH<n>:<param>?" */
  if (strncasecmp(cmd_trimmed, "CH", 2) != 0) {
    LOG_ERR("Command must start with CH or AUX");
    return CMD_ERROR_INVALID;
  }

  /* Parse channel number */
  char *p = cmd_trimmed + 2;
  char *endptr;
  long ch = strtol(p, &endptr, 10);
  if (endptr == p || ch < 0 || ch >= MAX_CHANNELS) {
    LOG_ERR("Invalid channel");
    return CMD_ERROR_INVALID;
  }

  if (*endptr != ':') {
    LOG_ERR("Missing ':' after channel");
    return CMD_ERROR_INVALID;
  }
  endptr++;  /* skip ':' */

  /* Parse parameter name (e.g., "V", "I", or "EN") */
  char param = toupper((unsigned char)*endptr);
  if (param != 'V' && param != 'I' && param != 'E') {
    LOG_ERR("Unknown parameter (use V, I, or EN)");
    return CMD_ERROR_INVALID;
  }

  endptr++;

  /* Check for enable command: CH<n>:EN=<ON|OFF> */
  if (param == 'E' && toupper((unsigned char)*endptr) == 'N') {
    endptr++;  /* skip 'N' */
    if (*endptr != '=') {
      LOG_ERR("Missing '=' after EN");
      return CMD_ERROR_INVALID;
    }
    endptr++;  /* skip '=' */

    /* Parse ON or OFF */
    bool enable;
    if (strncasecmp(endptr, "ON", 2) == 0 || strncmp(endptr, "1", 1) == 0) {
      enable = true;
    } else if (strncasecmp(endptr, "OFF", 3) == 0 || strncmp(endptr, "0", 1) == 0) {
      enable = false;
    } else {
      LOG_ERR("EN value must be ON or OFF");
      return CMD_ERROR_INVALID;
    }

    cmd->channel = (uint8_t)ch;
    cmd->value1 = enable ? 1.0f : 0.0f;
    cmd->id = enable ? CMD_ID_ENABLE_CHANNEL : CMD_ID_DISABLE_CHANNEL;
    return CMD_SUCCESS;
  }

  /* Check if this is a query (?) or set (=) command */
  if (*endptr == '?') {
    /* Query command: CH<n>:V? or CH<n>:I? */
    cmd->channel = (uint8_t)ch;
    if (param == 'V') {
      cmd->id = CMD_ID_GET_VOLTAGE;
    } else if (param == 'I') {
      cmd->id = CMD_ID_GET_CURRENT;
    }
    return CMD_SUCCESS;
  } else if (*endptr == '=') {
    /* Set command: CH<n>:V=<value> or CH<n>:I=<value> */
    endptr++;  /* skip '=' */
    float value = strtof(endptr, &p);
    if (p == endptr) {
      LOG_ERR("Invalid numeric value");
      return CMD_ERROR_INVALID;
    }

    cmd->channel = (uint8_t)ch;
    cmd->value1 = value;
    if (param == 'V') {
      cmd->id = CMD_ID_SET_VOLTAGE;
    } else if (param == 'I') {
      cmd->id = CMD_ID_SET_CURRENT;
    }
    return CMD_SUCCESS;
  } else {
    LOG_ERR("Missing '=' or '?' after parameter");
    return CMD_ERROR_INVALID;
  }
}

/* --- Core parsing and execution (legacy interface) --- */
int command_parser_execute(const char *cmd_str, uint8_t *response_buf, size_t *response_len) {
  char cmd_copy[CMD_BUFFER_SIZE];
  strncpy(cmd_copy, cmd_str, sizeof(cmd_copy) - 1);
  cmd_copy[sizeof(cmd_copy) - 1] = '\0';

  char *cmd = trim_whitespace(cmd_copy);
  if (*cmd == '\0') {
    // Empty command - return error response
    response_buf[0] = 0xFF;
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }

  LOG_DBG("Parsing command: '%s'", cmd);

  // Check for AUX command: "AUX:EN=<ON|OFF>"
  if (strncasecmp(cmd, "AUX", 3) == 0) {
    char *p = cmd + 3;
    if (*p != ':') {
      LOG_ERR("Missing ':' after AUX");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_INVALID;
    }
    p++;  // skip ':'

    // Expect "EN="
    if (strncasecmp(p, "EN=", 3) != 0) {
      LOG_ERR("AUX command requires EN parameter");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_INVALID;
    }
    p += 3;  // skip "EN="

    // Parse ON or OFF
    bool enable;
    if (strncasecmp(p, "ON", 2) == 0 || strncmp(p, "1", 1) == 0) {
      enable = true;
    } else if (strncasecmp(p, "OFF", 3) == 0 || strncmp(p, "0", 1) == 0) {
      enable = false;
    } else {
      LOG_ERR("AUX:EN value must be ON or OFF");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_INVALID;
    }

    // Execute command
    int ret = aux_switch_set(enable);
    if (ret != 0) {
      LOG_ERR("Failed to set aux switch");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_EXECUTE;
    }

    response_buf[0] = 0x00;  // OK
    *response_len = 1;
    return CMD_SUCCESS;
  }

  // Expect "CH<n>:<param>=<value>"
  if (strncasecmp(cmd, "CH", 2) != 0) {
    LOG_ERR("Command must start with CH or AUX");
    response_buf[0] = 0xFF;  // ERR
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }

  // Parse channel number
  char *p = cmd + 2;
  char *endptr;
  long ch = strtol(p, &endptr, 10);
  if (endptr == p || ch < 0 || ch >= MAX_CHANNELS) {
    LOG_ERR("Invalid channel");
    response_buf[0] = 0xFF;  // ERR
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }

  if (*endptr != ':') {
    LOG_ERR("Missing ':' after channel");
    response_buf[0] = 0xFF;  // ERR
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }
  endptr++;  // skip ':'

  // Parse parameter name (e.g., "V" or "I")
  char param = toupper((unsigned char)*endptr);
  if (param != 'V' && param != 'I') {
    LOG_ERR("Unknown parameter (use V or I)");
    response_buf[0] = 0xFF;  // ERR
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }

  endptr++;

  // Check if this is a query (?) or set (=) command
  if (*endptr == '?') {
    // Query command: CH<n>:V? or CH<n>:I?
    int ret;
    float value;

    if (param == 'V') {
      ret = measurement_read_voltage(ch, &value);
      if (ret != MEAS_SUCCESS) {
        LOG_ERR("Failed to read voltage");
        value = NAN;  // Return NaN on error
      }
    } else if (param == 'I') {
      ret = measurement_read_current(ch, &value);
      if (ret != MEAS_SUCCESS) {
        LOG_ERR("Failed to read current");
        value = NAN;  // Return NaN on error
      }
    }

    // Copy float to response buffer (little-endian)
    memcpy(response_buf, &value, sizeof(float));
    *response_len = sizeof(float);
    return CMD_SUCCESS;
  } else if (*endptr == '=') {
    // Set command: CH<n>:V=<value> or CH<n>:I=<value>
    endptr++;  // skip '='
    float value = strtof(endptr, &p);
    if (p == endptr) {
      LOG_ERR("Invalid numeric value");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_INVALID;
    }

    // Execute command
    int ret = 0;
    if (param == 'V') {
      ret = ldo_set_voltage(ch, value);
    } else if (param == 'I') {
      ret = ldo_set_ilim(ch, value);
    }

    if (ret != 0) {
      LOG_ERR("Hardware error");
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      return CMD_ERROR_EXECUTE;
    }

    response_buf[0] = 0x00;  // OK
    *response_len = 1;
    return CMD_SUCCESS;
  } else {
    LOG_ERR("Missing '=' or '?' after parameter");
    response_buf[0] = 0xFF;  // ERR
    *response_len = 1;
    return CMD_ERROR_INVALID;
  }
}
