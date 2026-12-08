/*
 * Preregulator Control Module
 *
 * Controls the preregulator voltage using DAC43701 DACs
 */

#include "prereg.h"
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(prereg, LOG_LEVEL_DBG);

/* DAC resolution */
#define DAC_RESOLUTION 8
#define DAC_MAX_VALUE ((1U << DAC_RESOLUTION) - 1U)

/* DAC reference voltage - DAC43701 uses its supply voltage as reference */
#define DAC_VREF_V 3.3f

/* Preregulator circuit constants */
#define R1_OHM 91000.0f
#define R2_OHM 12100.0f
#define R3_OHM 24000.0f
#define VD_V 0.4f
#define VREF_V 1.21f

/* DAC device handles */
static const struct device* dac43701_a;
static const struct device* dac43701_b;

/* Last commanded voltage per channel */
static float commanded_voltage[CHANNEL_MAX];

/* Initialized flag */
static bool initialized = false;

/**
 * @brief Convert output voltage to DAC value
 *
 * Reverse calculation of: Vout = R1/R2 * Vref + R1/R3 * (Vref - Vdac) - Vd
 * Solving for Vdac:
 *   Vout = R1/R2 * Vref + R1/R3 * Vref - R1/R3 * Vdac - Vd
 *   Vout + Vd = R1/R2 * Vref + R1/R3 * Vref - R1/R3 * Vdac
 *   R1/R3 * Vdac = R1/R2 * Vref + R1/R3 * Vref - (Vout + Vd)
 *   Vdac = Vref + R3/R2 * Vref - R3/R1 * (Vout + Vd)
 *
 * @param vout Desired output voltage
 * @return DAC voltage in volts
 */
static float vout_to_vdac(float vout) {
  float vdac;

  /* Vdac = Vref + (R3/R2) * Vref - (R3/R1) * (Vout + Vd) */
  // vdac = VREF_V + (R3_OHM / R2_OHM) * VREF_V - (R3_OHM / R1_OHM) * (vout + VD_V);
  vdac = VREF_V - (R3_OHM / R1_OHM) * (vout - (R1_OHM / R2_OHM) * VREF_V + VD_V);

  return vdac;
}

/**
 * @brief Convert DAC voltage to DAC digital value
 *
 * @param vdac DAC voltage in volts
 * @return DAC digital value (0-255)
 */
static uint32_t vdac_to_dac_value(float vdac) {
  uint32_t dac_value;

  /* Clamp to valid range */
  if (vdac < 0.0f) {
    vdac = 0.0f;
  } else if (vdac > DAC_VREF_V) {
    vdac = DAC_VREF_V;
  }

  /* Convert to DAC value: dac_value = Vdac / Vref * DAC_MAX */
  dac_value = (uint32_t)((vdac / DAC_VREF_V) * DAC_MAX_VALUE + 0.5f);

  /* Clamp to DAC range */
  if (dac_value > DAC_MAX_VALUE) {
    dac_value = DAC_MAX_VALUE;
  }

  return dac_value;
}

int prereg_init(void) {
  int ret;

  if (initialized) {
    LOG_WRN("Preregulator control already initialized");
    return 0;
  }

  /* Get device handles */
  dac43701_a = DEVICE_DT_GET(DT_NODELABEL(dac43701_a));
  dac43701_b = DEVICE_DT_GET(DT_NODELABEL(dac43701_b));

  /* Initialize devices (deferred init) */
  ret = device_init(dac43701_a);
  if (ret) {
    LOG_ERR("Failed to initialize DAC43701 A (err %d)", ret);
    return ret;
  }

  ret = device_init(dac43701_b);
  if (ret) {
    LOG_ERR("Failed to initialize DAC43701 B (err %d)", ret);
    return ret;
  }

  /* Check if devices are ready */
  if (!device_is_ready(dac43701_a)) {
    LOG_ERR("DAC43701 A not ready");
    return -ENODEV;
  }
  if (!device_is_ready(dac43701_b)) {
    LOG_ERR("DAC43701 B not ready");
    return -ENODEV;
  }

  /* Setup DAC channels (8-bit resolution) */
  struct dac_channel_cfg dac_cfg = {
      .channel_id = 0,
      .resolution = DAC_RESOLUTION,
      .buffered = false,
      .internal = false,
  };

  ret = dac_channel_setup(dac43701_a, &dac_cfg);
  if (ret) {
    LOG_ERR("Failed to setup DAC43701 A (err %d)", ret);
    return ret;
  }

  ret = dac_channel_setup(dac43701_b, &dac_cfg);
  if (ret) {
    LOG_ERR("Failed to setup DAC43701 B (err %d)", ret);
    return ret;
  }
  initialized = true;

  /*
   * Load a safe preregulator voltage before anything else. The DAC outputs
   * stay off until this first write; enabling them with the power-on
   * default (code 0) would command ~13 V, which the 10 V clamp on the
   * isolated rail turns into an overcurrent that browns out USB.
   */
  for (int ch = 0; ch < CHANNEL_MAX; ch++) {
    ret = prereg_set_voltage(ch, PREREG_MIN_V);
    if (ret) {
      LOG_ERR("Failed to set preregulator %d to its minimum (err %d)", ch, ret);
      initialized = false;
      return ret;
    }
  }
  LOG_INF("Preregulator control module initialized");
  return 0;
}

int prereg_set_voltage(channel_t channel, float voltage) {
  const struct device* dac;
  int ret;
  float vdac;
  uint32_t dac_value;

  if (!initialized) {
    LOG_ERR("Preregulator control not initialized");
    return -EINVAL;
  }

  if (channel >= CHANNEL_MAX) {
    LOG_ERR("Invalid channel: %d", channel);
    return -EINVAL;
  }

  /* Select DAC */
  dac = (channel == CHANNEL_A) ? dac43701_a : dac43701_b;

  /* Convert output voltage to DAC voltage */
  vdac = vout_to_vdac(voltage);

  /* Convert DAC voltage to digital value */
  dac_value = vdac_to_dac_value(vdac);

  /* Write to DAC */
  ret = dac_write_value(dac, 0, dac_value);
  if (ret) {
    LOG_ERR("Failed to write to DAC channel %d (err %d)", channel, ret);
    return ret;
  }

  commanded_voltage[channel] = voltage;
  LOG_DBG("CH%d: Vout=%.3fV -> Vdac=%.3fV -> DAC=%u", channel, (double)voltage, (double)vdac, dac_value);

  return 0;
}

float prereg_get_voltage(channel_t channel) {
  return (channel < CHANNEL_MAX) ? commanded_voltage[channel] : 0.0f;
}
