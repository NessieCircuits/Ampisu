/*
 * SCPI Control Interface
 *
 * Exposes a minimal SCPI (IEEE 488.2 style) command set on a dedicated
 * CDC-ACM USB interface (cdc_acm_uart1), separate from both the console/log
 * UART and the WebUSB bulk control channel. Runs its own thread that reads
 * line-buffered ASCII commands and dispatches them straight into the
 * channel_manager / measurement modules - the same backend the WebUSB
 * protocol (protocol.c) drives, just with a different front-end syntax.
 *
 * Supported commands (channel index 1 or 2, user-facing - matches the
 * WebUSB CH1/CH2 convention; channel_t itself is 0-indexed internally):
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
 *   OUTPut:AUX ON|OFF|1|0      Enable/disable the auxiliary DC/DC output
 *   OUTPut:AUX?                Query the auxiliary output state (1/0)
 *   MEASure<n>:VOLTage?        Query channel <n> measured voltage
 *   MEASure<n>:CURRent?        Query channel <n> measured current
 *   SYSTem:ERRor?              Pop the last error (or "0,\"No error\"")
 *
 * Both the long form and the standard SCPI short form (e.g. VOLT for
 * VOLTage) are accepted, case-insensitively.
 */

#ifndef SCPI_H_
#define SCPI_H_

/**
 * @brief Initialize the SCPI control interface and start its thread
 *
 * Must be called after usb_init() and channel_manager_init().
 *
 * @return 0 on success, negative error code on failure
 */
int scpi_init(void);

#endif /* SCPI_H_ */
