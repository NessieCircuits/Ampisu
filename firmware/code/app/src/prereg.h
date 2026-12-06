/*
 * Preregulator Control Module
 *
 * Controls the preregulator voltage using DAC43701 DACs
 */

#ifndef PREREG_H
#define PREREG_H

#include <zephyr/kernel.h>
#include "channel.h"

/**
 * @brief Initialize the preregulator control module
 *
 * Must be called before using any other preregulator control functions.
 *
 * @return 0 on success, negative error code on failure
 */
int prereg_init(void);

/**
 * @brief Set the preregulator output voltage for a channel
 *
 * @param channel Channel (CHANNEL_A or CHANNEL_B)
 * @param voltage Desired output voltage in volts
 * @return 0 on success, negative error code on failure
 */
int prereg_set_voltage(channel_t channel, float voltage);

#endif /* PREREG_H */
