/*
 * LDO Control Module
 *
 * Controls voltage and current limit for LDOs using MCP47CVD22 DACs
 */

#ifndef LDO_CONTROL_H
#define LDO_CONTROL_H

#include <zephyr/kernel.h>
#include "channel.h"

/* Legacy compatibility aliases - use channel_t directly in new code */
#define ldo_channel_t channel_t
#define LDO_CHANNEL_A CHANNEL_A
#define LDO_CHANNEL_B CHANNEL_B
#define LDO_CHANNEL_MAX CHANNEL_MAX

/**
 * @brief Initialize the LDO control module
 *
 * Must be called before using any other LDO control functions.
 *
 * @return 0 on success, negative error code on failure
 */
int ldo_control_init(void);

/**
 * @brief Set the output voltage for an LDO channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param voltage Voltage in volts (0.0 to 7.5V)
 * @return 0 on success, negative error code on failure
 */
int ldo_set_voltage(channel_t channel, float voltage);

/**
 * @brief Set the current limit for an LDO channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param ilim Current limit in amperes (0.0 to 0.5A)
 * @return 0 on success, negative error code on failure
 */
int ldo_set_ilim(channel_t channel, float ilim);

/**
 * @brief Write a raw DAC code, bypassing calibration (calibration only)
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param ilim true for the current limit DAC, false for the voltage DAC
 * @param code DAC code (0 to 4095)
 * @return 0 on success, negative error code on failure
 */
int ldo_set_raw(channel_t channel, bool ilim, uint32_t code);

#endif /* LDO_CONTROL_H */
