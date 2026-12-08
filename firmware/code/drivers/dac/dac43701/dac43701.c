/*
 * Copyright 2024
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ti_dac43701

#include <zephyr/kernel.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include "dac43701.h"

LOG_MODULE_REGISTER(dac_dac43701, CONFIG_DAC_LOG_LEVEL);

/* Device characteristics */
#define DAC43701_MAX_CHANNEL 1U
#define DAC43701_RESOLUTION 8U
#define DAC43701_DAC_MAX_VAL ((1U << DAC43701_RESOLUTION) - 1U)

/* Register addresses */
#define DAC43701_REG_GENERAL_CONFIG 0xD1
#define DAC43701_REG_DAC_DATA 0x21

/* GENERAL_CONFIG register bits */
#define DAC43701_DAC_PDN_SHIFT 3U
#define DAC43701_DAC_PDN_MASK 0x03
#define DAC43701_DAC_PDN_NORMAL 0x00
#define DAC43701_DAC_PDN_1K 0x01
#define DAC43701_DAC_PDN_HIZ 0x02

/* DAC_DATA register bits - 8-bit data in bits [11:4] */
#define DAC43701_DAC_DATA_SHIFT 4U
#define DAC43701_DAC_DATA_MASK 0xFF

struct dac43701_config {
  struct i2c_dt_spec bus;
};

struct dac43701_data {
  bool output_enabled;
};

static int dac43701_reg_write(const struct device* dev, uint8_t reg, uint16_t value) {
  const struct dac43701_config* config = dev->config;
  uint8_t tx_data[3];
  int ret;

  /* DAC43701 uses 3-byte writes: register address + 16-bit data (MSB first) */
  tx_data[0] = reg;
  tx_data[1] = (value >> 8) & 0xFF;
  tx_data[2] = value & 0xFF;

  ret = i2c_write_dt(&config->bus, tx_data, sizeof(tx_data));
  if (ret != 0) {
    LOG_ERR("Failed to write register 0x%02x: %d", reg, ret);
  }

  return ret;
}

static int dac43701_reg_read(const struct device* dev, uint8_t reg, uint16_t* value) {
  const struct dac43701_config* config = dev->config;
  uint8_t rx_data[2];
  int ret;

  ret = i2c_write_read_dt(&config->bus, &reg, 1, rx_data, sizeof(rx_data));
  if (ret != 0) {
    LOG_ERR("Failed to read register 0x%02x: %d", reg, ret);
    return ret;
  }

  *value = ((uint16_t)rx_data[0] << 8) | rx_data[1];
  return 0;
}

int dac43701_set_power_mode(const struct device* dev, uint8_t mode) {
  uint16_t config_val;
  int ret;

  /* Read current configuration */
  ret = dac43701_reg_read(dev, DAC43701_REG_GENERAL_CONFIG, &config_val);
  if (ret != 0) {
    return ret;
  }

  /* Clear DAC_PDN bits and set new mode */
  config_val &= ~(DAC43701_DAC_PDN_MASK << DAC43701_DAC_PDN_SHIFT);
  config_val |= (mode & DAC43701_DAC_PDN_MASK) << DAC43701_DAC_PDN_SHIFT;

  /* Write back the configuration */
  ret = dac43701_reg_write(dev, DAC43701_REG_GENERAL_CONFIG, config_val);
  if (ret != 0) {
    return ret;
  }

  struct dac43701_data* data = dev->data;
  data->output_enabled = (mode == DAC43701_DAC_PDN_NORMAL);

  LOG_DBG("Power mode set to 0x%02x", mode);
  return 0;
}

static int dac43701_channel_setup(const struct device* dev, const struct dac_channel_cfg* channel_cfg) {
  if (channel_cfg->channel_id >= DAC43701_MAX_CHANNEL) {
    return -ENOTSUP;
  }

  if (channel_cfg->resolution != DAC43701_RESOLUTION) {
    return -ENOTSUP;
  }

  if (channel_cfg->internal) {
    return -ENOTSUP;
  }

  return 0;
}

static int dac43701_write_value(const struct device* dev, uint8_t channel, uint32_t value) {
  uint16_t dac_data;
  int ret;

  if (channel >= DAC43701_MAX_CHANNEL) {
    return -ENOTSUP;
  }

  if (value > DAC43701_DAC_MAX_VAL) {
    return -EINVAL;
  }

  /* DAC_DATA field is bits [11:4], so shift the 8-bit value left by 4 */
  dac_data = (value & DAC43701_DAC_DATA_MASK) << DAC43701_DAC_DATA_SHIFT;

  ret = dac43701_reg_write(dev, DAC43701_REG_DAC_DATA, dac_data);
  if (ret != 0) {
    return ret;
  }

  /*
   * The output is switched on only after the first value has been written,
   * so it never drives the register's power-on default (code 0), which can
   * be an unsafe level for the circuit it controls.
   */
  struct dac43701_data* data = dev->data;
  if (!data->output_enabled) {
    ret = dac43701_set_power_mode(dev, DAC43701_DAC_PDN_NORMAL);
    if (ret != 0) {
      LOG_ERR("Failed to power on DAC: %d", ret);
      return ret;
    }
    LOG_INF("DAC43701 output enabled");
  }

  LOG_DBG("DAC value set to %u (raw: 0x%04x)", value, dac_data);
  return 0;
}

static int dac_dac43701_init(const struct device* dev) {
  const struct dac43701_config* config = dev->config;

  if (!device_is_ready(config->bus.bus)) {
    LOG_ERR("%s device not found", config->bus.bus->name);
    return -ENODEV;
  }

  /*
   * Leave the output in its power-up state: switching it on here would
   * drive the data register's power-on default. The first write_value()
   * loads a value and then enables the output.
   */
  LOG_INF("DAC43701 initialized (output enabled on first write)");
  return 0;
}

static DEVICE_API(dac, dac43701_driver_api) = {
    .channel_setup = dac43701_channel_setup,
    .write_value = dac43701_write_value,
};

#define INST_DT_DAC43701(index)                                                                      \
  static const struct dac43701_config dac43701_config_##index = {                                    \
      .bus = I2C_DT_SPEC_INST_GET(index),                                                            \
  };                                                                                                 \
  static struct dac43701_data dac43701_data_##index;                                                 \
                                                                                                     \
  DEVICE_DT_INST_DEFINE(index, dac_dac43701_init, NULL, &dac43701_data_##index, &dac43701_config_##index, \
                        POST_KERNEL, CONFIG_DAC_DAC43701_INIT_PRIORITY, &dac43701_driver_api);

DT_INST_FOREACH_STATUS_OKAY(INST_DT_DAC43701);
