/*
 * LDO Control Module
 *
 * Controls voltage and current limit for LDOs using MCP47CVD22 DACs
 */

#include "ldo_control.h"
#include "cal.h"
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ldo_control, CONFIG_LOG_DEFAULT_LEVEL);

/* DAC resolution */
#define DAC_RESOLUTION 12
#define DAC_MAX_VALUE ((1U << DAC_RESOLUTION) - 1U)

/* DAC channels for voltage and current limit */
#define DAC_CHANNEL_ILIM 0
#define DAC_CHANNEL_VOLTAGE 1

/* Scaling factors */
#define VOLTAGE_MAX_V 7.5f
#define ILIM_MAX_A 0.5f

/* DAC device handles */
static const struct device* dac_a;
static const struct device* dac_b;

/* Round a calibrated DAC value and clamp it to the DAC range */
static uint32_t to_dac_code(float value) {
  if (!(value > 0.0f)) {
    return 0;
  }
  if (value >= (float)DAC_MAX_VALUE) {
    return DAC_MAX_VALUE;
  }
  return (uint32_t)(value + 0.5f);
}

/* Initialized flag */
static bool initialized = false;

/**
 * @brief Initialize a DAC device
 */
static int init_dac(const struct device* dac, const char* name) {
  int ret;
  struct dac_channel_cfg ch0_cfg;
  struct dac_channel_cfg ch1_cfg;

  /* Initialize the device (deferred init) */
  ret = device_init(dac);
  if (ret) {
    LOG_ERR("Failed to initialize DAC %s (err %d)", name, ret);
    return ret;
  }

  if (!device_is_ready(dac)) {
    LOG_ERR("DAC %s not ready", name);
    return -ENODEV;
  }

  /* Setup channel 0 (current limit) */
  ch0_cfg.channel_id = DAC_CHANNEL_ILIM;
  ch0_cfg.resolution = DAC_RESOLUTION;
  ch0_cfg.buffered = false;
  ch0_cfg.internal = false;
  ret = dac_channel_setup(dac, &ch0_cfg);
  if (ret) {
    LOG_ERR("Failed to setup DAC %s channel 0 (err %d)", name, ret);
    return ret;
  }

  /* Setup channel 1 (voltage) */
  ch1_cfg.channel_id = DAC_CHANNEL_VOLTAGE;
  ch1_cfg.resolution = DAC_RESOLUTION;
  ch1_cfg.buffered = false;
  ch1_cfg.internal = false;
  ret = dac_channel_setup(dac, &ch1_cfg);
  if (ret) {
    LOG_ERR("Failed to setup DAC %s channel 1 (err %d)", name, ret);
    return ret;
  }

  LOG_INF("DAC %s initialized successfully", name);
  return 0;
}

int ldo_control_init(void) {
  int ret;

  if (initialized) {
    LOG_WRN("LDO control already initialized");
    return 0;
  }

  /* Get device handles */
  dac_a = DEVICE_DT_GET(DT_NODELABEL(mcp47cvd22_a));
  dac_b = DEVICE_DT_GET(DT_NODELABEL(mcp47cvd22_b));

  /* Initialize DAC A */
  ret = init_dac(dac_a, "A");
  if (ret) {
    return ret;
  }

  /* Initialize DAC B */
  ret = init_dac(dac_b, "B");
  if (ret) {
    return ret;
  }

  initialized = true;
  LOG_INF("LDO control module initialized");
  return 0;
}

int ldo_set_voltage(channel_t channel, float voltage) {
  const struct device* dac;
  int ret;
  uint32_t dac_value;

  if (!initialized) {
    LOG_ERR("LDO control not initialized");
    return -EINVAL;
  }

  if (channel >= CHANNEL_MAX) {
    LOG_ERR("Invalid channel: %d", channel);
    return -EINVAL;
  }

  if (voltage < 0.0f || voltage > VOLTAGE_MAX_V) {
    LOG_ERR("Voltage out of range: %.3fV (max: %.1fV)", (double)voltage, (double)VOLTAGE_MAX_V);
    return -EINVAL;
  }

  /* Select DAC */
  dac = (channel == CHANNEL_A) ? dac_a : dac_b;

  /* Voltage DAC code via the channel's calibration (see cal.h) */
  dac_value = to_dac_code(cal_apply(&cal_get(channel)->vset, voltage));

  /* Write to DAC channel 1 (voltage) */
  ret = dac_write_value(dac, DAC_CHANNEL_VOLTAGE, dac_value);
  if (ret) {
    LOG_ERR("Failed to write voltage to channel %d (err %d)", channel, ret);
    return ret;
  }

  LOG_DBG("Channel %d voltage set to %.3fV (DAC value: %u)", channel, (double)voltage, dac_value);
  return 0;
}

int ldo_set_ilim(channel_t channel, float ilim) {
  const struct device* dac;
  int ret;
  uint32_t dac_value;

  if (!initialized) {
    LOG_ERR("LDO control not initialized");
    return -EINVAL;
  }

  if (channel >= CHANNEL_MAX) {
    LOG_ERR("Invalid channel: %d", channel);
    return -EINVAL;
  }

  if (ilim < 0.0f || ilim > ILIM_MAX_A) {
    LOG_ERR("Current limit out of range: %.3fA (max: %.1fA)", (double)ilim, (double)ILIM_MAX_A);
    return -EINVAL;
  }

  /* Select DAC */
  dac = (channel == CHANNEL_A) ? dac_a : dac_b;

  /* Current limit DAC code via the channel's calibration (see cal.h) */
  dac_value = to_dac_code(cal_apply(&cal_get(channel)->iset, ilim));

  /* Write to DAC channel 0 (current limit) */
  ret = dac_write_value(dac, DAC_CHANNEL_ILIM, dac_value);
  if (ret) {
    LOG_ERR("Failed to write current limit to channel %d (err %d)", channel, ret);
    return ret;
  }

  LOG_DBG("Channel %d current limit set to %.3fA (DAC value: %u)", channel, (double)ilim, dac_value);
  return 0;
}

int ldo_set_raw(channel_t channel, bool ilim, uint32_t code) {
  if (!initialized || channel >= CHANNEL_MAX || code > DAC_MAX_VALUE) {
    return -EINVAL;
  }

  const struct device* dac = (channel == CHANNEL_A) ? dac_a : dac_b;
  return dac_write_value(dac, ilim ? DAC_CHANNEL_ILIM : DAC_CHANNEL_VOLTAGE, code);
}
