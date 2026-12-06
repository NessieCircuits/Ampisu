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

#endif /* CHANNEL_H_ */
