/*
 * Preregulator Control Module
 *
 * Controls the preregulator voltage using DAC43701 DACs
 */

#ifndef PREREG_H
#define PREREG_H

#include <zephyr/kernel.h>
#include "channel.h"

/*
 * Lowest preregulator voltage; also the safe value set at init. Below ~4.1 V
 * the isolated rail sags under load (2 V setpoint into 15 ohm gave 1.04 V at
 * 3.8 V commanded), so keep some margin.
 */
#define PREREG_MIN_V 4.2f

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

/**
 * @brief Last preregulator voltage written for a channel
 *
 * This is the commanded (nominal) voltage, used e.g. to correct the current
 * reading for common-mode error. 0 if never set.
 */
float prereg_get_voltage(channel_t channel);

#endif /* PREREG_H */
