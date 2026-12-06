/*
 * Common Channel Definitions
 *
 * Shared channel identifier for LDO control and measurement subsystems
 *
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CHANNEL_H_
#define CHANNEL_H_

#include <stdbool.h>

/**
 * @brief Channel identifiers for power supply channels
 *
 * The hardware has two independent power channels (A and B), each with:
 * - LDO control via MCP47CVD22 DAC (voltage and current limit)
 * - Measurement via ADS7142 ADC (voltage and current sensing)
 */
typedef enum {
	CHANNEL_A = 0,  /* Channel A - I2C0 */
	CHANNEL_B = 1,  /* Channel B - I2C1 */
	CHANNEL_MAX = 2
} channel_t;

/*
 * channel_t is 0-indexed internally, but every user-facing interface
 * (WebUSB text protocol, SCPI) numbers channels 1 and 2. These two helpers
 * are the single place that conversion happens.
 */

/**
 * @brief Convert a user-facing channel number (1, 2, ...) to a channel_t
 *
 * @param number User-facing channel number (1-indexed)
 * @param channel_out Pointer to store the resulting channel_t
 * @return true if number is valid, false otherwise
 */
static inline bool channel_from_number(long number, channel_t *channel_out) {
	if (number < 1 || number > CHANNEL_MAX) {
		return false;
	}
	*channel_out = (channel_t)(number - 1);
	return true;
}

/**
 * @brief Convert a channel_t to its user-facing channel number (1, 2, ...)
 */
static inline int channel_to_number(channel_t channel) {
	return (int)channel + 1;
}

#endif /* CHANNEL_H_ */
