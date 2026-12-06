/*
 * ADC Module
 *
 * Reads voltage from ADC0 and ADC1 and selects the valid reading
 * based on voltage threshold criteria.
 */

#ifndef ADC_H
#define ADC_H

#include <zephyr/kernel.h>

/* ADC reading error codes */
#define ADC_SUCCESS 0
#define ADC_ERROR_INIT -1
#define ADC_ERROR_READ -2
#define ADC_ERROR_NO_VALID -3  /* No valid reading (threshold not met) */
#define ADC_ERROR_BOTH_HIGH -4 /* Both channels > 0.2V (invalid state) */

/**
 * @brief Initialize the ADC module
 *
 * Must be called before using any other ADC functions.
 *
 * @return 0 on success, negative error code on failure
 */
int rp_adc_init(void);

/**
 * @brief Read voltage from both ADC channels and return the valid one
 *
 * This function reads both ADC0 and ADC1 and applies the following logic:
 * - If ADC0 < 0.2V and ADC1 > 0.2V: return ADC1 value
 * - If ADC1 < 0.2V and ADC0 > 0.2V: return ADC0 value
 * - If both < 0.2V or both > 0.2V: return error
 *
 * @param voltage_out Pointer to store the valid voltage reading (in volts)
 * @return 0 on success, negative error code on failure
 */
int rp_adc_read_voltage(float *voltage_out);

/**
 * @brief Read raw ADC values from both channels (for diagnostics)
 *
 * @param adc0_mv Pointer to store ADC0 reading in millivolts
 * @param adc1_mv Pointer to store ADC1 reading in millivolts
 * @return 0 on success, negative error code on failure
 */
int rp_adc_read_raw(uint16_t *adc0_mv, uint16_t *adc1_mv);

#endif /* ADC_H */
