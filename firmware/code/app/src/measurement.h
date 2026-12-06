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
 * Reads the LDO voltage through a 39k/51k resistor divider with 3.3V reference.
 * The voltage divider ratio is: Vout = Vmeasured * (39k + 51k) / 51k = Vmeasured * 1.7647
 *
 * @param channel Channel to read (CHANNEL_A or CHANNEL_B)
 * @param voltage_out Pointer to store the measured voltage in volts
 * @return 0 on success, negative error code on failure
 */
int measurement_read_voltage(channel_t channel, float *voltage_out);

/**
 * @brief Read LDO output current
 *
 * Reads the current through a 1 Ohm shunt resistor with 64.9k/10k amplifier gain.
 * Amplifier gain = (64.9k + 10k) / 10k = 7.49
 * Current = Vmeasured / (Rshunt * Gain) = Vmeasured / (1 Ohm * 7.49)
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
