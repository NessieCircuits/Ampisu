/*
 * SCPI Control Interface
 *
 * A minimal SCPI (IEEE 488.2 style) command set, implemented once in
 * scpi_execute() and exposed over two independent transports:
 *   - A dedicated CDC-ACM USB interface (cdc_acm_uart1, this file's own
 *     thread), separate from the console/log UART.
 *   - The WebUSB bulk channel (protocol.c), replacing what used to be a
 *     separate custom binary protocol there.
 *
 * Both transports speak the exact same command language; only the framing
 * differs (a continuous byte stream with line buffering for the UART, one
 * bulk transfer per command/response for WebUSB).
 *
 * Supported commands (channel index 1 or 2, user-facing; channel_t itself
 * is 0-indexed internally - see channel.h):
 *   *IDN?                      Identification query
 *   *RST                       Reset: disable both channels and aux, clear setpoints
 *   *CLS                       Clear the error queue
 *   *OPC?                      Operation complete query (always "1", device is synchronous)
 *   SOURce<n>:VOLTage <v>      Set channel <n> voltage setpoint
 *   SOURce<n>:VOLTage?         Query channel <n> voltage setpoint
 *   SOURce<n>:CURRent <a>      Set channel <n> current limit setpoint
 *   SOURce<n>:CURRent?         Query channel <n> current limit setpoint
 *   OUTPut<n> ON|OFF|1|0       Enable/disable channel <n> output
 *   OUTPut<n>?                 Query channel <n> output state (1/0)
 *   OUTPut<n>:MODE?            Query channel <n> regulation mode ("CV" or "CC")
 *   OUTPut:AUX ON|OFF|1|0      Enable/disable the auxiliary DC/DC output
 *   OUTPut:AUX?                Query the auxiliary output state (1/0)
 *   MEASure<n>:VOLTage?        Query channel <n> measured voltage
 *   MEASure<n>:CURRent?        Query channel <n> measured current
 *   SYSTem:ERRor?              Pop the last error (or "0,\"No error\"")
 *   SYSTem:PON?                Power-on state: "<on>,<v1>,<i1>,<on1>,<v2>,<i2>,<on2>,<aux>"
 *   SYSTem:PON <on>,<v1>,<i1>,<on1>,<v2>,<i2>,<on2>,<aux>
 *                              Store the power-on state; with <on> 1, channel <n>
 *                              powers up at <vn>/<in> and switched on if <onn> 1,
 *                              aux on if <aux> 1
 *
 * Both the long form and the standard SCPI short form (e.g. VOLT for
 * VOLTage) are accepted, case-insensitively.
 *
 * As in real SCPI instruments, only queries (and a couple of common
 * commands like *IDN? and *OPC?) produce a response - set/event commands
 * (*RST, SOURce:VOLTage <v>, OUTPut<n> ON, ...) do not. A caller must not
 * block waiting for a reply after sending one of those.
 */

#ifndef SCPI_H_
#define SCPI_H_

#include <stddef.h>

/* Comfortably covers every response this command set produces (longest
 * today is *IDN?'s reply, ~30 bytes) and matches the WebUSB bulk endpoint's
 * 64-byte per-transfer limit (see sfunc.c). */
#define SCPI_RESPONSE_MAX 64

/**
 * @brief Execute one SCPI command line and produce its response
 *
 * The shared core behind both the SCPI UART interface and the WebUSB bulk
 * interface. Thread-safe: may be called concurrently from both.
 *
 * @param line Command line (NUL-terminated, without a trailing newline)
 * @param response Buffer to receive the ASCII response
 * @param response_cap Size of response buffer (SCPI_RESPONSE_MAX recommended)
 * @param response_len Set to the response length, or 0 if the command
 *                      produces no reply
 */
void scpi_execute(const char* line, char* response, size_t response_cap, size_t* response_len);

/**
 * @brief Initialize the SCPI UART interface and start its thread
 *
 * Must be called after usb_init() and channel_manager_init().
 *
 * @return 0 on success, negative error code on failure
 */
int scpi_init(void);

#endif /* SCPI_H_ */
