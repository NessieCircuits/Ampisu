#include "protocol.h"

#include <zephyr/logging/log.h>
#include <string.h>

#include "command_parser.h"
#include "channel_manager.h"
#include "measurement.h"
#include "channel.h"

LOG_MODULE_REGISTER(protocol, CONFIG_APP_LOG_LEVEL);

/* Define NAN if not available */
#ifndef NAN
#define NAN (0.0f / 0.0f)
#endif

/* Status response structure (packed for binary transmission) */
struct __attribute__((packed)) device_status {
  float ch0_voltage;         /* Channel 0 measured voltage (V) */
  float ch0_current;         /* Channel 0 measured current (A) */
  uint8_t ch0_enabled;       /* Channel 0 enabled (1) or disabled (0) */
  uint8_t ch0_current_limit; /* Channel 0 in current limit (1) or CV mode (0) */

  float ch1_voltage;         /* Channel 1 measured voltage (V) */
  float ch1_current;         /* Channel 1 measured current (A) */
  uint8_t ch1_enabled;       /* Channel 1 enabled (1) or disabled (0) */
  uint8_t ch1_current_limit; /* Channel 1 in current limit (1) or CV mode (0) */

  uint8_t aux_enabled; /* Aux channel enabled (1) or disabled (0) */
  uint8_t reserved;    /* Reserved for alignment */
};

static void handle_get_status(uint8_t* response_buf, size_t* response_len) {
  struct device_status status = {0};
  float voltage, current;

  get_channel_measurements(CHANNEL_A, &voltage, &current, NULL);
  status.ch0_voltage = voltage;
  status.ch0_current = current;
  status.ch0_enabled = channel_is_enabled(CHANNEL_A) ? 1 : 0;
  status.ch0_current_limit = channel_in_current_limit(CHANNEL_A) ? 1 : 0;

  get_channel_measurements(CHANNEL_B, &voltage, &current, NULL);
  status.ch1_voltage = voltage;
  status.ch1_current = current;
  status.ch1_enabled = channel_is_enabled(CHANNEL_B) ? 1 : 0;
  status.ch1_current_limit = channel_in_current_limit(CHANNEL_B) ? 1 : 0;

  status.aux_enabled = aux_switch_get() ? 1 : 0;

  memcpy(response_buf, &status, sizeof(status));
  *response_len = sizeof(status);

  LOG_INF("STATUS: CH1=%dV/%.3fA/%s/%s CH2=%.3fV/%.3fA/%s/%s AUX=%s", (int)status.ch0_voltage, status.ch0_current,
          status.ch0_enabled ? "EN" : "DIS", status.ch0_current_limit ? "CC" : "CV", status.ch1_voltage,
          status.ch1_current, status.ch1_enabled ? "EN" : "DIS", status.ch1_current_limit ? "CC" : "CV",
          status.aux_enabled ? "ON" : "OFF");
}

void protocol_handle_command(const char* data, uint8_t* response_buf, size_t* response_len) {
  command_t cmd;
  int ret = command_parser_parse(data, &cmd);

  if (ret != CMD_SUCCESS) {
    /* Parse error - send error response */
    response_buf[0] = 0xFF;
    *response_len = 1;
    return;
  }

  switch (cmd.id) {
    case CMD_ID_SET_VOLTAGE:
      ret = set_channel_voltage(cmd.channel, cmd.value1);
      if (ret == 0) {
        response_buf[0] = 0x00;  // OK
        LOG_INF("CH%d voltage setpoint: %.3fV", channel_to_number(cmd.channel), cmd.value1);
      } else {
        response_buf[0] = 0xFF;  // ERR
        LOG_ERR("Failed to set CH%d voltage", channel_to_number(cmd.channel));
      }
      *response_len = 1;
      break;

    case CMD_ID_SET_CURRENT:
      ret = set_channel_current(cmd.channel, cmd.value1);
      if (ret == 0) {
        response_buf[0] = 0x00;  // OK
        LOG_INF("CH%d current setpoint: %.3fA", channel_to_number(cmd.channel), cmd.value1);
      } else {
        response_buf[0] = 0xFF;  // ERR
        LOG_ERR("Failed to set CH%d current limit", channel_to_number(cmd.channel));
      }
      *response_len = 1;
      break;

    case CMD_ID_ENABLE_CHANNEL:
      ret = enable_channel(cmd.channel);
      if (ret == 0) {
        response_buf[0] = 0x00;  // OK
        LOG_INF("CH%d enabled", channel_to_number(cmd.channel));
      } else {
        response_buf[0] = 0xFF;  // ERR
        LOG_ERR("Failed to enable CH%d", channel_to_number(cmd.channel));
      }
      *response_len = 1;
      break;

    case CMD_ID_DISABLE_CHANNEL:
      ret = disable_channel(cmd.channel);
      if (ret == 0) {
        response_buf[0] = 0x00;  // OK
        LOG_INF("CH%d disabled", channel_to_number(cmd.channel));
      } else {
        response_buf[0] = 0xFF;  // ERR
        LOG_ERR("Failed to disable CH%d", channel_to_number(cmd.channel));
      }
      *response_len = 1;
      break;

    case CMD_ID_GET_VOLTAGE: {
      float voltage;
      ret = measurement_read_voltage(cmd.channel, &voltage);
      if (ret == MEAS_SUCCESS) {
        memcpy(response_buf, &voltage, sizeof(float));
        LOG_INF("CH%d voltage read: %.3fV", channel_to_number(cmd.channel), voltage);
      } else {
        float nan_val = NAN;
        memcpy(response_buf, &nan_val, sizeof(float));
        LOG_ERR("Failed to read CH%d voltage", channel_to_number(cmd.channel));
      }
      *response_len = sizeof(float);
      break;
    }

    case CMD_ID_GET_CURRENT: {
      float current;
      ret = measurement_read_current(cmd.channel, &current);
      if (ret == MEAS_SUCCESS) {
        memcpy(response_buf, &current, sizeof(float));
        LOG_INF("CH%d current read: %.3fA", channel_to_number(cmd.channel), current);
      } else {
        float nan_val = NAN;
        memcpy(response_buf, &nan_val, sizeof(float));
        LOG_ERR("Failed to read CH%d current", channel_to_number(cmd.channel));
      }
      *response_len = sizeof(float);
      break;
    }

    case CMD_ID_AUX_ENABLE:
      ret = aux_switch_set((bool)(cmd.value1 != 0.0f));
      if (ret == 0) {
        response_buf[0] = 0x00;  // OK
        LOG_INF("AUX switch set to %s", (cmd.value1 != 0.0f) ? "ON" : "OFF");
      } else {
        response_buf[0] = 0xFF;  // ERR
        LOG_ERR("Failed to set AUX switch");
      }
      *response_len = 1;
      break;

    case CMD_ID_GET_STATUS:
      handle_get_status(response_buf, response_len);
      break;

    default:
      // Unknown command ID
      response_buf[0] = 0xFF;  // ERR
      *response_len = 1;
      LOG_ERR("Unknown command ID: %d", cmd.id);
      break;
  }
}
