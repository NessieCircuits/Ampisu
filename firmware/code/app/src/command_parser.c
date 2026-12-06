/*
 * Simplified Command Parser Implementation
 * Supports commands (channels are numbered 1 and 2, user-facing):
 *   CH<n>:V=<voltage>  - Set voltage
 *   CH<n>:I=<current>  - Set current limit
 *   CH<n>:V?           - Read voltage
 *   CH<n>:I?           - Read current
 *   AUX:EN=<ON|OFF>    - Control aux switch
 */

#include "command_parser.h"

#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <strings.h>

#include "channel.h"

LOG_MODULE_REGISTER(command_parser, CONFIG_APP_LOG_LEVEL);

#define CMD_BUFFER_SIZE 128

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

  /* Parse channel number (user-facing: 1 or 2) */
  char *p = cmd_trimmed + 2;
  char *endptr;
  long ch_number = strtol(p, &endptr, 10);
  channel_t ch;
  if (endptr == p || !channel_from_number(ch_number, &ch)) {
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
