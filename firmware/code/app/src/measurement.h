/*
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MEASUREMENT_H_
#define MEASUREMENT_H_

#include <stdint.h>
#include "channel.h"

/**
 * @brief Return codes for measurement functions
 */
enum {
	MEAS_SUCCESS = 0,
	MEAS_ERROR_INVALID_CHANNEL = -1,
	MEAS_ERROR_ADC_NOT_READY = -2,
	MEAS_ERROR_ADC_READ = -3,
	MEAS_ERROR_ADC_SETUP = -4,
};

/**
 * @brief Initialize the measurement subsystem
 *
 * Must be called before any voltage or current measurements.
 * Initializes both ADCs on I2C0 and I2C1.
 *
 * @return 0 on success, negative error code on failure
 */
int measurement_init(void);

/**
 * @brief Read LDO output voltage
 *
 * Reads the output voltage through the 510k/390k divider and converts it
 * with the channel's vsense calibration (see cal.h).
 *
 * @param channel Channel to read (CHANNEL_A or CHANNEL_B)
 * @param voltage_out Pointer to store the measured voltage in volts
 * @return 0 on success, negative error code on failure
 */
int measurement_read_voltage(channel_t channel, float *voltage_out);

/**
 * @brief Read LDO output current
 *
 * Reads the 1 Ohm high-side shunt through a 78.7k/12.1k difference
 * amplifier and converts it with the channel's isense calibration (see cal.h).
 *
 * @param channel Channel to read (CHANNEL_A or CHANNEL_B)
 * @param current_out Pointer to store the measured current in amperes
 * @return 0 on success, negative error code on failure
 */
int measurement_read_current(channel_t channel, float *current_out);

/**
 * @brief Read raw ADC value (for debugging)
 *
 * @param channel Channel to read (CHANNEL_A or CHANNEL_B)
 * @param adc_channel ADC channel (0 = voltage, 1 = current)
 * @param raw_value Pointer to store the raw 12-bit ADC value
 * @return 0 on success, negative error code on failure
 */
int measurement_read_raw(channel_t channel, uint8_t adc_channel, uint16_t *raw_value);

#endif /* MEASUREMENT_H_ */
