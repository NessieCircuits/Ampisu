/*
 * Protocol Module
 *
 * WebUSB front-end for the shared SCPI command language (scpi.h): receives
 * one command per bulk transfer, runs it through scpi_execute(), and sends
 * the response back over the bulk IN endpoint - only when there is one, as
 * with any SCPI transport (set/event commands produce no reply).
 */

#ifndef PROTOCOL_H_
#define PROTOCOL_H_

/**
 * @brief Handle one received WebUSB command and send its response, if any
 *
 * @param data Received, null-terminated command string
 */
void protocol_handle_command(const char* data);

#endif /* PROTOCOL_H_ */
