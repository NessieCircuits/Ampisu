/*
 * Channel Manager Module
 *
 * Owns the power channel and aux channel state machine: enable/disable,
 * voltage/current setpoints, current-limit detection, dynamic preregulator
 * adjustment, and the LED status mapping. Runs a background monitoring
 * thread that polls measurements and drives this state machine.
 */

#ifndef CHANNEL_MANAGER_H_
#define CHANNEL_MANAGER_H_

#include <stdbool.h>
#include <stdint.h>
#include "channel.h"

/**
 * @brief Initialize channel manager state and start the monitoring thread
 *
 * Must be called after ldo_control_init(), prereg_init() and
 * measurement_init().
 *
 * @return 0 on success, negative error code on failure
 */
int channel_manager_init(void);

/**
 * @brief Set the voltage setpoint for a channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param voltage Desired output voltage in volts
 * @return 0 on success, negative error code on failure
 */
int set_channel_voltage(channel_t channel, float voltage);

/**
 * @brief Set the current limit setpoint for a channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param current Desired current limit in amperes
 * @return 0 on success, negative error code on failure
 */
int set_channel_current(channel_t channel, float current);

/**
 * @brief Enable a channel's output
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @return 0 on success, negative error code on failure
 */
int enable_channel(channel_t channel);

/**
 * @brief Disable a channel's output
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @return 0 on success, negative error code on failure
 */
int disable_channel(channel_t channel);

/**
 * @brief Get the latest measurements for a channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param voltage Pointer to store measured voltage (optional)
 * @param current Pointer to store measured current (optional)
 * @param timestamp Pointer to store the measurement timestamp in ms (optional)
 * @return 0 on success, negative error code on failure
 */
int get_channel_measurements(channel_t channel, float* voltage, float* current, uint64_t* timestamp);

/**
 * @brief Get the voltage setpoint for a channel
 */
float get_channel_voltage_setpoint(channel_t channel);

/**
 * @brief Get the current limit setpoint for a channel
 */
float get_channel_current_setpoint(channel_t channel);

/**
 * @brief Check whether a channel is currently enabled
 */
bool channel_is_enabled(channel_t channel);

/**
 * @brief Check whether a channel is currently in current-limit (CC) mode
 */
bool channel_in_current_limit(channel_t channel);

/**
 * @brief Enable or disable the auxiliary DC/DC converter switch
 *
 * @param enable true to enable, false to disable
 * @return 0 on success, negative error code on failure
 */
int aux_switch_set(bool enable);

/**
 * @brief Check whether the auxiliary DC/DC converter is enabled
 */
bool aux_switch_get(void);

/*
 * Calibration mode
 *
 * Entering calibration mode switches both outputs off and hands the DACs,
 * preregulators and ADCs to the raw channel_cal_* functions below. While
 * active, set_channel_voltage/current and enable_channel return -EBUSY.
 * Leaving it zeroes the DACs and restores normal preregulator tracking.
 */
int channel_manager_set_cal_mode(bool enable);

bool channel_manager_cal_mode(void);

/** @brief Write a raw voltage (ilim = false) or current limit DAC code; -EPERM outside calibration mode */
int channel_cal_write_dac(channel_t channel, bool ilim, uint32_t code);

/** @brief Command the preregulator voltage directly; -EPERM outside calibration mode */
int channel_cal_set_prereg(channel_t channel, float voltage);

/** @brief Average raw ADC code of the voltage (current = false) or current input; -EPERM outside calibration mode */
int channel_cal_read_adc(channel_t channel, bool current, unsigned int samples, float* average);

#endif /* CHANNEL_MANAGER_H_ */
