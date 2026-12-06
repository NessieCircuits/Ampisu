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

LOG_MODULE_REGISTER(measurement, CONFIG_APP_LOG_LEVEL);

/* Hardware calibration constants */
#define VOLTAGE_DIVIDER_R1 51000.0f /* 51k ohm - top resistor */
#define VOLTAGE_DIVIDER_R2 39000.0f /* 39k ohm - bottom resistor */
#define CURRENT_SHUNT_R 1.0f        /* 1 ohm shunt resistor */
#define CURRENT_AMP_R1 64900.0f     /* 64.9k ohm - amplifier feedback */
#define CURRENT_AMP_R2 10000.0f     /* 10k ohm - amplifier input */
#define ADC_RESOLUTION 12           /* 12-bit ADC */
#define ADC_MAX_VALUE 4096.0f       /* 2^12 */

/* Derived constants */
#define VOLTAGE_SCALE_FACTOR ((VOLTAGE_DIVIDER_R1 + VOLTAGE_DIVIDER_R2) / VOLTAGE_DIVIDER_R2)
#define CURRENT_AMP_GAIN (CURRENT_AMP_R1 / CURRENT_AMP_R2)

/* ADC channel definitions */
#define ADC_CHANNEL_VOLTAGE 0
#define ADC_CHANNEL_CURRENT 1

/* Device handles */
static const struct device* adc_devices[2] = {
    DEVICE_DT_GET(DT_NODELABEL(ads7142_a)), /* Channel 0 - I2C0 */
    DEVICE_DT_GET(DT_NODELABEL(ads7142_b)), /* Channel 1 - I2C1 */
};

/* ADC reference voltages in mV (read from device tree at init) */
static uint16_t adc_vref_mv[2];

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

/**
 * @brief Convert raw ADC value to voltage
 */
static inline float adc_raw_to_voltage(channel_t channel, uint16_t raw_value) {
  return ((float)raw_value / ADC_MAX_VALUE) * (adc_vref_mv[channel] / 1000.0f);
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

    /* Read reference voltage from ADC driver */
    adc_vref_mv[i] = adc_ref_internal(adc_devices[i]);
    if (adc_vref_mv[i] == 0) {
      LOG_ERR("Failed to read ADC %d reference voltage", i);
      return MEAS_ERROR_ADC_NOT_READY;
    }
    LOG_DBG("ADC %d Vref: %d mV", i, adc_vref_mv[i]);
  }

  LOG_DBG("Voltage divider: %.1fk by %.1fk (scale: %.4f)\n", VOLTAGE_DIVIDER_R1 / 1000.0f, VOLTAGE_DIVIDER_R2 / 1000.0f,
          VOLTAGE_SCALE_FACTOR);
  LOG_DBG("Current sense: %.0f Ohm shunt, %.2fx amp gain\n", CURRENT_SHUNT_R, CURRENT_AMP_GAIN);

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

  /* Convert to actual voltage:
   * 1. Convert raw ADC to measured voltage at divider output
   * 2. Scale by divider ratio to get actual LDO voltage
   */
  float measured_voltage = adc_raw_to_voltage(channel, raw_value);
  *voltage_out = measured_voltage * VOLTAGE_SCALE_FACTOR;

  LOG_DBG("CH%d voltage: raw=%d, meas=%.3fV, scaled=%.3fV", channel, raw_value, measured_voltage, *voltage_out);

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

  /* Convert to actual current:
   * 1. Convert raw ADC to measured voltage at amplifier output
   * 2. Divide by amplifier gain to get voltage across shunt
   * 3. Divide by shunt resistance to get current (Ohm's law)
   */
  float measured_voltage = adc_raw_to_voltage(channel, raw_value);
  float shunt_voltage = measured_voltage / CURRENT_AMP_GAIN;
  *current_out = shunt_voltage / CURRENT_SHUNT_R;

  LOG_DBG("CH%d current: raw=%d, meas=%.3fV, shunt=%.3fV, current=%.3fA", channel, raw_value, measured_voltage,
          shunt_voltage, *current_out);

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
