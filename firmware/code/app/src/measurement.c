/*
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>

#include "measurement.h"
#include "cal.h"
#include "prereg.h"

LOG_MODULE_REGISTER(measurement, CONFIG_APP_LOG_LEVEL);

/* Conversion from ADC codes to volts/amps lives in cal.c */
#define ADC_RESOLUTION 12 /* 12-bit ADC */

/* ADC channel definitions */
#define ADC_CHANNEL_VOLTAGE 0
#define ADC_CHANNEL_CURRENT 1

/* Device handles */
static const struct device* adc_devices[2] = {
    DEVICE_DT_GET(DT_NODELABEL(ads7142_a)), /* Channel 0 - I2C0 */
    DEVICE_DT_GET(DT_NODELABEL(ads7142_b)), /* Channel 1 - I2C1 */
};

/**
 * @brief Read raw ADC value from specified device and channel
 */
static int read_adc_raw(const struct device* adc_dev, uint8_t adc_channel, uint16_t* raw_value) {
  int ret;
  int16_t sample_buffer;
  struct adc_channel_cfg channel_cfg = {
      .gain = ADC_GAIN_1,
      .reference = ADC_REF_INTERNAL,
      .acquisition_time = ADC_ACQ_TIME_DEFAULT,
      .channel_id = adc_channel, /* Set to the actual ADC channel being read */
  };

  struct adc_sequence sequence = {
      .channels = BIT(adc_channel),
      .buffer = &sample_buffer,
      .buffer_size = sizeof(sample_buffer),
      .resolution = ADC_RESOLUTION,
  };

  /* Configure the ADC channel */
  ret = adc_channel_setup(adc_dev, &channel_cfg);
  if (ret) {
    LOG_ERR("Failed to setup ADC channel %d (err %d)", adc_channel, ret);
    return MEAS_ERROR_ADC_SETUP;
  }

  /* Read the sample */
  ret = adc_read(adc_dev, &sequence);
  if (ret) {
    LOG_ERR("Failed to read from ADC channel %d (err %d)", adc_channel, ret);
    return MEAS_ERROR_ADC_READ;
  }

  /* ADS7142 returns 12-bit data in upper bits, shift to get actual value */
  *raw_value = (uint16_t)(sample_buffer >> 4) & 0x0FFF;

  return MEAS_SUCCESS;
}

int measurement_init(void) {
  int ret;
  /* Check if both ADC devices are ready */
  for (int i = 0; i < 2; i++) {
    /* Initialize the device (deferred init) */
    ret = device_init(adc_devices[i]);
    if (ret) {
      LOG_ERR("Failed to initialize ADC (err %d)", ret);
      return ret;
    }

    if (!device_is_ready(adc_devices[i])) {
      LOG_ERR("ADC device %d not ready", i);
      return MEAS_ERROR_ADC_NOT_READY;
    }
  }

  LOG_INF("Measurement subsystem initialized\n");

  return MEAS_SUCCESS;
}

int measurement_read_voltage(channel_t channel, float* voltage_out) {
  int ret;
  uint16_t raw_value;

  if (channel >= CHANNEL_MAX) {
    return MEAS_ERROR_INVALID_CHANNEL;
  }

  if (voltage_out == NULL) {
    return MEAS_ERROR_ADC_READ;
  }

  /* Read raw ADC value from voltage channel */
  ret = read_adc_raw(adc_devices[channel], ADC_CHANNEL_VOLTAGE, &raw_value);

  if (ret != MEAS_SUCCESS) {
    return ret;
  }

  *voltage_out = cal_apply(&cal_get(channel)->vsense, (float)raw_value);

  LOG_DBG("CH%d voltage: raw=%d, %.3fV", channel, raw_value, (double)*voltage_out);

  return MEAS_SUCCESS;
}

int measurement_read_current(channel_t channel, float* current_out) {
  int ret;
  uint16_t raw_value;

  if (channel >= CHANNEL_MAX) {
    return MEAS_ERROR_INVALID_CHANNEL;
  }

  if (current_out == NULL) {
    return MEAS_ERROR_ADC_READ;
  }

  /* Read raw ADC value from current channel */
  ret = read_adc_raw(adc_devices[channel], ADC_CHANNEL_CURRENT, &raw_value);

  if (ret != MEAS_SUCCESS) {
    return ret;
  }

  *current_out = cal_current(cal_get(channel), (float)raw_value, prereg_get_voltage(channel));

  LOG_DBG("CH%d current: raw=%d, %.4fA", channel, raw_value, (double)*current_out);

  return MEAS_SUCCESS;
}

int measurement_read_raw(channel_t channel, uint8_t adc_channel, uint16_t* raw_value) {
  int ret;

  if (channel >= CHANNEL_MAX) {
    return MEAS_ERROR_INVALID_CHANNEL;
  }

  if (adc_channel > 1) {
    return MEAS_ERROR_INVALID_CHANNEL;
  }

  if (raw_value == NULL) {
    return MEAS_ERROR_ADC_READ;
  }

  ret = read_adc_raw(adc_devices[channel], adc_channel, raw_value);

  return ret;
}
