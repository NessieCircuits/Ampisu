/*
 * Preregulator Control Module
 *
 * Controls the preregulator voltage using DAC43701 DACs
 */

#ifndef PREREG_H
#define PREREG_H

#include <zephyr/kernel.h>
#include "channel.h"

/* Lowest preregulator voltage; also the safe value set at init */
#define PREREG_MIN_V 3.8f

/**
 * @brief Initialize the preregulator control module
 *
 * Must be called before using any other preregulator control functions.
 * Sets both preregulators to PREREG_MIN_V; this first write is also what
 * switches the DAC outputs on (see the DAC43701 driver).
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
