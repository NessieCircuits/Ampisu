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

#endif /* CHANNEL_MANAGER_H_ */
