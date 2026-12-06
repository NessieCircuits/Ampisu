/*
 * Protocol Module
 *
 * Wire protocol dispatch: turns a received command buffer into a parsed
 * command_t (via command_parser), executes it against the channel manager
 * and measurement modules, and produces a binary response.
 */

#ifndef PROTOCOL_H_
#define PROTOCOL_H_

#include <stddef.h>
#include <stdint.h>

/**
 * @brief Handle one received command buffer and produce a response
 *
 * @param data Received, null-terminated command string
 * @param response_buf Buffer to store the binary response (at least
 *                      sizeof(struct device_status) bytes)
 * @param response_len Pointer to store the response length
 */
void protocol_handle_command(const char* data, uint8_t* response_buf, size_t* response_len);

#endif /* PROTOCOL_H_ */
