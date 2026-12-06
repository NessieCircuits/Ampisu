/*
 * Copyright 2024
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_DAC_DAC43701_H_
#define ZEPHYR_DRIVERS_DAC_DAC43701_H_

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Power mode settings for DAC43701
 */
enum dac43701_power_mode {
	DAC43701_POWER_NORMAL = 0x00,  /* Normal operation */
	DAC43701_POWER_1K = 0x01,      /* Power down with 1kOhm to GND */
	DAC43701_POWER_HIZ = 0x02,     /* Power down with Hi-Z output */
};

/**
 * @brief Set the power mode of the DAC43701
 *
 * @param dev Pointer to the device structure
 * @param mode Power mode (see dac43701_power_mode enum)
 * @return 0 on success, negative errno code on failure
 */
int dac43701_set_power_mode(const struct device *dev, uint8_t mode);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_DAC_DAC43701_H_ */
