/*
 * Command Parser Module
 *
 * Parses commands from USB serial console to control LDO channels
 * Channels are numbered 1 and 2 (user-facing).
 * Command formats:
 *   CH<n>:<param>=<value>
 *   CH<n>:<param>?
 *   AUX:EN=<ON|OFF>
 *   STATUS?
 * Examples:
 *   CH1:V=3.5      - Set channel 1 voltage setpoint to 3.5V
 *   CH2:I=0.02     - Set channel 2 current limit setpoint to 0.02A
 *   CH1:EN=ON      - Enable channel 1 output
 *   CH2:EN=OFF     - Disable channel 2 output
 *   CH1:V?         - Read channel 1 voltage
 *   CH2:I?         - Read channel 2 current
 *   STATUS?        - Get complete device status
 *   AUX:EN=ON      - Enable auxiliary DC/DC converter
 *   AUX:EN=OFF     - Disable auxiliary DC/DC converter
 */

#ifndef COMMAND_PARSER_H
#define COMMAND_PARSER_H

#include <zephyr/kernel.h>
#include <stdbool.h>

/* Command parsing result codes */
#define CMD_SUCCESS 0
#define CMD_ERROR_INVALID -1
#define CMD_ERROR_PARSE -2
#define CMD_ERROR_RANGE -3
#define CMD_ERROR_CHANNEL -4
#define CMD_ERROR_PARAM -5
#define CMD_ERROR_EXECUTE -6

/* Command IDs */
typedef enum {
  CMD_ID_NONE = 0,
  CMD_ID_SET_VOLTAGE,      /* Set channel voltage */
  CMD_ID_SET_CURRENT,      /* Set channel current limit */
  CMD_ID_GET_VOLTAGE,      /* Query channel voltage */
  CMD_ID_GET_CURRENT,      /* Query channel current */
  CMD_ID_ENABLE_CHANNEL,   /* Enable channel output */
  CMD_ID_DISABLE_CHANNEL,  /* Disable channel output */
  CMD_ID_AUX_ENABLE,       /* Control aux switch */
  CMD_ID_GET_STATUS,       /* Get complete device status */
} command_id_t;

/* Command structure */
typedef struct {
  command_id_t id;         /* Command identifier */
  uint8_t channel;         /* Channel number (0 or 1), 0xFF if not applicable */
  float value1;            /* Primary value (voltage, current, or boolean as float) */
  float value2;            /* Secondary value (reserved for future use) */
} command_t;

/**
 * @brief Parse a command string into a command structure
 *
 * Parses the command string and fills in the command structure.
 * Does NOT execute the command.
 *
 * @param cmd_str Command string (null-terminated)
 * @param cmd Pointer to command structure to fill
 * @return CMD_SUCCESS on success, negative error code on failure
 */
int command_parser_parse(const char *cmd_str, command_t *cmd);

#endif /* COMMAND_PARSER_H */
