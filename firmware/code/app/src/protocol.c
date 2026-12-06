#include "protocol.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "scpi.h"
#include "sfunc.h"

LOG_MODULE_REGISTER(protocol, CONFIG_APP_LOG_LEVEL);

void protocol_handle_command(const char* data) {
  char response[SCPI_RESPONSE_MAX];
  size_t response_len;

  scpi_execute(data, response, sizeof(response), &response_len);

  if (response_len > 0) {
    sfunc_send((const uint8_t*)response, response_len, K_NO_WAIT);
  }
}
