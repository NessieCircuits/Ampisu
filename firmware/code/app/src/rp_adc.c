/*
 * ADC Module Implementation
 */

#include "rp_adc.h"
#include <zephyr/drivers/adc.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(adc_module, CONFIG_APP_LOG_LEVEL);

#define ADC_NODE DT_NODELABEL(adc)
#define ADC_RESOLUTION 12
#define ADC_GAIN ADC_GAIN_1
#define ADC_REFERENCE ADC_REF_INTERNAL
#define ADC_ACQUISITION_TIME ADC_ACQ_TIME_DEFAULT

/* RP2040 ADC reference voltage is 3.3V */
#define ADC_VREF_MV 3300

/* Threshold voltage in millivolts */
#define THRESHOLD_MV 200 /* 0.2V */

static const struct device *adc_dev;
static struct adc_channel_cfg adc_ch0_cfg;
static struct adc_channel_cfg adc_ch1_cfg;

static int16_t adc0_buffer;
static int16_t adc1_buffer;

static struct adc_sequence adc0_sequence = {
    .buffer = &adc0_buffer,
    .buffer_size = sizeof(adc0_buffer),
};

static struct adc_sequence adc1_sequence = {
    .buffer = &adc1_buffer,
    .buffer_size = sizeof(adc1_buffer),
};

int rp_adc_init(void) {
  int ret;

  adc_dev = DEVICE_DT_GET(ADC_NODE);
  if (!device_is_ready(adc_dev)) {
    LOG_ERR("ADC device not ready");
    return ADC_ERROR_INIT;
  }

  /* Configure ADC channel 0 */
  adc_ch0_cfg.gain = ADC_GAIN;
  adc_ch0_cfg.reference = ADC_REFERENCE;
  adc_ch0_cfg.acquisition_time = ADC_ACQUISITION_TIME;
  adc_ch0_cfg.channel_id = 0;
  adc_ch0_cfg.differential = 0;

  ret = adc_channel_setup(adc_dev, &adc_ch0_cfg);
  if (ret) {
    LOG_ERR("Failed to setup ADC channel 0 (err %d)", ret);
    return ADC_ERROR_INIT;
  }

  /* Configure ADC channel 1 */
  adc_ch1_cfg.gain = ADC_GAIN;
  adc_ch1_cfg.reference = ADC_REFERENCE;
  adc_ch1_cfg.acquisition_time = ADC_ACQUISITION_TIME;
  adc_ch1_cfg.channel_id = 1;
  adc_ch1_cfg.differential = 0;

  ret = adc_channel_setup(adc_dev, &adc_ch1_cfg);
  if (ret) {
    LOG_ERR("Failed to setup ADC channel 1 (err %d)", ret);
    return ADC_ERROR_INIT;
  }

  /* Setup ADC sequences */
  adc0_sequence.channels = BIT(0);
  adc0_sequence.resolution = ADC_RESOLUTION;

  adc1_sequence.channels = BIT(1);
  adc1_sequence.resolution = ADC_RESOLUTION;

  LOG_INF("ADC initialized successfully");
  return ADC_SUCCESS;
}

int rp_adc_read_raw(uint16_t *adc0_mv, uint16_t *adc1_mv) {
  int ret;
  int32_t adc0_val, adc1_val;

  if (!adc0_mv || !adc1_mv) {
    return ADC_ERROR_READ;
  }

  /* Read ADC channel 0 */
  ret = adc_read(adc_dev, &adc0_sequence);
  if (ret) {
    LOG_ERR("Failed to read ADC channel 0 (err %d)", ret);
    return ADC_ERROR_READ;
  }

  adc0_val = adc0_buffer;

  /* Read ADC channel 1 */
  ret = adc_read(adc_dev, &adc1_sequence);
  if (ret) {
    LOG_ERR("Failed to read ADC channel 1 (err %d)", ret);
    return ADC_ERROR_READ;
  }

  adc1_val = adc1_buffer;

  /* Convert to millivolts */
  ret = adc_raw_to_millivolts(ADC_VREF_MV, ADC_GAIN, ADC_RESOLUTION, &adc0_val);
  if (ret) {
    LOG_ERR("Failed to convert ADC0 to millivolts (err %d)", ret);
    return ADC_ERROR_READ;
  }

  ret = adc_raw_to_millivolts(ADC_VREF_MV, ADC_GAIN, ADC_RESOLUTION, &adc1_val);
  if (ret) {
    LOG_ERR("Failed to convert ADC1 to millivolts (err %d)", ret);
    return ADC_ERROR_READ;
  }

  *adc0_mv = (uint16_t)adc0_val;
  *adc1_mv = (uint16_t)adc1_val;

  LOG_DBG("ADC0: %d mV, ADC1: %d mV", *adc0_mv, *adc1_mv);

  return ADC_SUCCESS;
}

int rp_adc_read_voltage(float *voltage_out) {
  int ret;
  uint16_t adc0_mv, adc1_mv;
  bool adc0_high, adc1_high;

  if (!voltage_out) {
    return ADC_ERROR_READ;
  }

  /* Read both channels */
  ret = rp_adc_read_raw(&adc0_mv, &adc1_mv);
  if (ret) {
    return ret;
  }

  /* Check thresholds */
  adc0_high = (adc0_mv > THRESHOLD_MV);
  adc1_high = (adc1_mv > THRESHOLD_MV);

  /* Apply logic:
   * - One must be < 0.2V and the other > 0.2V
   * - Return the one that is > 0.2V
   */
  if (adc0_high && adc1_high) {
    LOG_ERR("Both ADC channels > 0.2V (ADC0: %d mV, ADC1: %d mV)", adc0_mv, adc1_mv);
    return ADC_ERROR_BOTH_HIGH;
  }

  if (!adc0_high && !adc1_high) {
    LOG_ERR("Both ADC channels < 0.2V (ADC0: %d mV, ADC1: %d mV)", adc0_mv, adc1_mv);
    return ADC_ERROR_NO_VALID;
  }

  /* Exactly one is high - return that value */
  if (adc0_high) {
    *voltage_out = adc0_mv / 1000.0f;
    LOG_DBG("Valid reading from ADC0: %.3f V", (double)*voltage_out);
  } else {
    *voltage_out = adc1_mv / 1000.0f;
    LOG_DBG("Valid reading from ADC1: %.3f V", (double)*voltage_out);
  }

  return ADC_SUCCESS;
}
