/*
 * Copyright (c) 2019 Vestas Wind Systems A/S
 * Copyright (c) 2020 Innoseis BV
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#define ADC_CONTEXT_USES_KERNEL_TIMER 1
#include "adc_context.h"

#define DT_DRV_COMPAT ti_ads7142

LOG_MODULE_REGISTER(ADS7142, CONFIG_ADC_LOG_LEVEL);

/* ADS7142 Register addresses */
#define ADS7142_REG_WKEY 0x17
#define ADS7142_REG_DEVICE_RESET 0x14
#define ADS7142_REG_OPMODE_SEL 0x1C
#define ADS7142_REG_AUTO_SEQ_CHEN 0x20
#define ADS7142_REG_START_SEQUENCE 0x1E
#define ADS7142_REG_ABORT_SEQUENCE 0x1F
#define ADS7142_REG_CHANNEL_SEL 0x12
#define ADS7142_REG_DATA_BUFFER 0x00

/* ADS7142 Reset values */
#define ADS7142_WKEY_VALUE 0x0C  /* Write key value (1010b) */
#define ADS7142_RESET_VALUE 0x01 /* Reset bit */

/* ADS7142 Commands */
#define ADS7142_CMD_SINGLE_REGISTER 0x08
#define ADS7142_CMD_READ_SINGLE_REGISTER 0x10
#define ADS7142_CMD_SET_BIT 0x18
#define ADS7142_CMD_CLEAR_BIT 0x20

/* Operating modes */
#define ADS7142_OPMODE_MANUAL_AUTO_SEQ 0x04 /* Manual Mode with AUTO Sequencing */

/* Channel selection */
#define ADS7142_CHANNEL_AINP0 0x00
#define ADS7142_CHANNEL_AINP1 0x01

#define ADS7142_REG_CHANNEL_INPUT_CFG 0x24

#define ADS7142_RESOLUTION 12

enum ads7142_channel {
  ADS7142_CHANNEL_0 = 0,
  ADS7142_CHANNEL_1 = 1,
};

struct ads7142_config {
  const struct i2c_dt_spec bus;
  uint16_t vref_mv; /* Reference voltage in millivolts from device tree */
#if CONFIG_ADC_ASYNC
  k_thread_stack_t* stack;
#endif
};

struct ads7142_data {
  struct adc_context ctx;
  k_timeout_t ready_time;
  struct k_sem acq_sem;
  int16_t* buffer;
  int16_t* buffer_ptr;
#if CONFIG_ADC_ASYNC
  struct k_thread thread;
#endif
  uint8_t channel;
};

static int ads7142_write_reg(const struct device* dev, uint8_t reg_addr, uint8_t reg_val) {
  const struct ads7142_config* config = dev->config;
  uint8_t tx_buf[3];

  tx_buf[0] = ADS7142_CMD_SINGLE_REGISTER;
  tx_buf[1] = reg_addr;
  tx_buf[2] = reg_val;

  return i2c_write_dt(&config->bus, tx_buf, sizeof(tx_buf));
}

static int ads7142_set_opmode(const struct device* dev, uint8_t mode) {
  return ads7142_write_reg(dev, ADS7142_REG_OPMODE_SEL, mode);
}

static int ads7142_read_reg(const struct device* dev, uint8_t* dst, uint8_t reg_addr) {
  int res;
  const struct ads7142_config* config = dev->config;

  uint8_t tx_buf[2];
  tx_buf[0] = ADS7142_CMD_READ_SINGLE_REGISTER;
  tx_buf[1] = reg_addr;
  res = i2c_write_dt(&config->bus, tx_buf, sizeof(tx_buf));
  if (res) {
    return res;
  }

  return i2c_read_dt(&config->bus, dst, 1);
}
static int ads7142_read_sample(const struct device* dev, uint16_t* buff) {
  int res;
  uint8_t rx_bytes[2]; /* Read 2 bytes for single channel */
  const struct ads7142_config* config = dev->config;
  uint8_t start_seq_cmd[3];

  uint8_t tmp;
  ads7142_read_reg(dev, &tmp, ADS7142_REG_CHANNEL_INPUT_CFG);

  /* Write to START_SEQUENCE register to start conversion */
  start_seq_cmd[0] = ADS7142_CMD_SINGLE_REGISTER;
  start_seq_cmd[1] = ADS7142_REG_START_SEQUENCE;
  start_seq_cmd[2] = 0x01; /* Set SEQ_START bit */

  res = i2c_write_dt(&config->bus, start_seq_cmd, sizeof(start_seq_cmd));
  if (res) {
    return res;
  }

  /* Now perform I2C read to get 2 bytes (single channel) */
  res = i2c_read_dt(&config->bus, rx_bytes, sizeof(rx_bytes));
  if (res) {
    return res;
  }

  /* Write to ABORT_SEQUENCE register to abort the sequence after reading */
  uint8_t abort_seq_cmd[3];
  abort_seq_cmd[0] = ADS7142_CMD_SINGLE_REGISTER;
  abort_seq_cmd[1] = ADS7142_REG_ABORT_SEQUENCE;
  abort_seq_cmd[2] = 0x01; /* Set SEQ_ABORT bit */

  res = i2c_write_dt(&config->bus, abort_seq_cmd, sizeof(abort_seq_cmd));
  if (res) {
    return res;
  }

  /* ADS7142 returns 12-bit data in upper bits of 16-bit value */
  *buff = sys_get_be16(rx_bytes);

  return 0;
}

static int ads7142_channel_setup(const struct device* dev, const struct adc_channel_cfg* channel_cfg) {
  struct ads7142_data* data = dev->data;
  int rc;
  uint8_t auto_seq_chen_val;

  /* ADS7142 has 2 single-ended channels (0 and 1) */
  if (channel_cfg->channel_id > 1) {
    return -EINVAL;
  }

  if (channel_cfg->differential) {
    LOG_ERR("ADS7142 does not support differential mode");
    return -EINVAL;
  }

  /* ADS7142 only supports internal reference */
  if (channel_cfg->reference != ADC_REF_INTERNAL) {
    return -EINVAL;
  }

  /* ADS7142 has fixed gain of 1 */
  if (channel_cfg->gain != ADC_GAIN_1) {
    return -EINVAL;
  }

  /* Store the channel for later use */
  data->channel = channel_cfg->channel_id;

  /* Configure AUTO_SEQ_CHEN based on requested channel */
  /* Bit 0 = AUTO_SEQ_CH0, Bit 1 = AUTO_SEQ_CH1 */
  if (channel_cfg->channel_id == 0) {
    auto_seq_chen_val = 0x01; /* Enable CH0 only */
  } else {
    auto_seq_chen_val = 0x02; /* Enable CH1 only */
  }

  rc = ads7142_write_reg(dev, ADS7142_REG_AUTO_SEQ_CHEN, auto_seq_chen_val);

  if (rc) {
    LOG_ERR("Could not configure auto-sequencing for channel %d", channel_cfg->channel_id);
    return rc;
  }

  /* Set conversion time to approximately 1ms for manual single-shot mode */
  data->ready_time = K_MSEC(2);

  return 0;
}

static int ads7142_validate_buffer_size(const struct adc_sequence* sequence) {
  /* We read a single channel (1 x 16-bit value) */
  size_t needed = sizeof(int16_t);

  if (sequence->options) {
    needed *= (1 + sequence->options->extra_samplings);
  }

  if (sequence->buffer_size < needed) {
    return -ENOMEM;
  }

  return 0;
}

static int ads7142_validate_sequence(const struct device* dev, const struct adc_sequence* sequence) {
  /* ADS7142 is 12-bit */
  if (sequence->resolution != ADS7142_RESOLUTION) {
    return -EINVAL;
  }

  /* Only support single channel at a time (channel 0 or 1) */
  if (sequence->channels != BIT(0) && sequence->channels != BIT(1)) {
    return -EINVAL;
  }

  if (sequence->oversampling) {
    return -EINVAL;
  }

  return ads7142_validate_buffer_size(sequence);
}

static void adc_context_update_buffer_pointer(struct adc_context* ctx, bool repeat_sampling) {
  struct ads7142_data* data = CONTAINER_OF(ctx, struct ads7142_data, ctx);

  if (repeat_sampling) {
    data->buffer = data->buffer_ptr;
  }
}

static void adc_context_start_sampling(struct adc_context* ctx) {
  struct ads7142_data* data = CONTAINER_OF(ctx, struct ads7142_data, ctx);

  data->buffer_ptr = data->buffer;
  k_sem_give(&data->acq_sem);
}

static int ads7142_adc_start_read(const struct device* dev, const struct adc_sequence* sequence, bool wait) {
  int rc;
  struct ads7142_data* data = dev->data;

  rc = ads7142_validate_sequence(dev, sequence);
  if (rc != 0) {
    return rc;
  }

  data->buffer = sequence->buffer;

  adc_context_start_read(&data->ctx, sequence);

  if (wait) {
    rc = adc_context_wait_for_completion(&data->ctx);
  }
  return rc;
}

static int ads7142_adc_perform_read(const struct device* dev) {
  int rc;
  struct ads7142_data* data = dev->data;

  k_sem_take(&data->acq_sem, K_FOREVER);

  /* In auto-sequencing mode, read the configured channel */
  /* The read_sample function handles SEQ_START and reading 2 bytes */
  rc = ads7142_read_sample(dev, (uint16_t*)data->buffer);
  if (rc != 0) {
    adc_context_complete(&data->ctx, rc);
    return rc;
  }

  /* Move buffer pointer by 1 sample */
  data->buffer++;

  adc_context_on_sampling_done(&data->ctx, dev);

  return rc;
}

static int ads7142_read(const struct device* dev, const struct adc_sequence* sequence) {
  int rc;
  struct ads7142_data* data = dev->data;

  adc_context_lock(&data->ctx, false, NULL);
  rc = ads7142_adc_start_read(dev, sequence, false);

  while (rc == 0 && k_sem_take(&data->ctx.sync, K_NO_WAIT) != 0) {
    rc = ads7142_adc_perform_read(dev);
  }

  adc_context_release(&data->ctx, rc);
  return rc;
}

static int ads7142_init(const struct device* dev) {
  int rc;
  const struct ads7142_config* config = dev->config;
  struct ads7142_data* data = dev->data;

  adc_context_init(&data->ctx);

  k_sem_init(&data->acq_sem, 0, 1);

  if (!device_is_ready(config->bus.bus)) {
    return -ENODEV;
  }

  /* Reset the device */
  /* First write WKEY value (0101b = 0x05) to WKEY register (0x17) */
  rc = ads7142_write_reg(dev, ADS7142_REG_WKEY, ADS7142_WKEY_VALUE);
  if (rc) {
    LOG_ERR("Could not write WKEY for %s", dev->name);
    return rc;
  }

  /* Then write 1 to DEVICE_RESET register (0x14) */
  rc = ads7142_write_reg(dev, ADS7142_REG_DEVICE_RESET, ADS7142_RESET_VALUE);
  if (rc) {
    LOG_ERR("Could not reset %s", dev->name);
    return rc;
  }

  /* Wait a bit for reset to complete */
  k_msleep(10);

  /* Lock WKEY register by writing 0x00 to prevent erroneous reset */
  rc = ads7142_write_reg(dev, ADS7142_REG_WKEY, 0x00);
  if (rc) {
    LOG_ERR("Could not lock WKEY for %s", dev->name);
    return rc;
  }

  /* Initialize to manual mode with auto-sequencing */
  /* Channel selection in AUTO_SEQ_CHEN is done in channel_setup */
  // rc = ads7142_set_opmode(dev, 0x0);
  rc = ads7142_set_opmode(dev, ADS7142_OPMODE_MANUAL_AUTO_SEQ);
  if (rc) {
    LOG_ERR("Could not initialize %s", dev->name);
    return rc;
  }

#if CONFIG_ADC_ASYNC
  k_tid_t tid = k_thread_create(&data->thread, config->stack, CONFIG_ADC_ADS7142_ACQUISITION_THREAD_STACK_SIZE,
                                ads7142_acquisition_thread, (void*)dev, NULL, NULL,
                                CONFIG_ADC_ADS7142_ASYNC_THREAD_INIT_PRIO, 0, K_NO_WAIT);
  k_thread_name_set(tid, "adc_ads7142");
#endif
  adc_context_unlock_unconditionally(&data->ctx);

  return 0;
}

/* Forward declaration needed for ref_internal initialization */
#define ADC_ADS7142_REF_INTERNAL(n) DT_INST_PROP(n, vref_millivolts)

#define ADC_ADS7142_INST_DEFINE(n)                                                                                \
  IF_ENABLED(CONFIG_ADC_ASYNC,                                                                                    \
             (static K_KERNEL_STACK_DEFINE(thread_stack_##n, CONFIG_ADC_ADS7142_ACQUISITION_THREAD_STACK_SIZE);)) \
  static const struct adc_driver_api ads7142_api_##n = {                                                          \
      .channel_setup = ads7142_channel_setup,                                                                     \
      .read = ads7142_read,                                                                                       \
      .ref_internal = DT_INST_PROP(n, vref_millivolts),                                                           \
      IF_ENABLED(CONFIG_ADC_ASYNC, (.read_async = ads7142_adc_read_async, ))};                                    \
  static const struct ads7142_config config_##n = {.bus = I2C_DT_SPEC_GET(DT_DRV_INST(n)),                        \
                                                   .vref_mv = DT_INST_PROP(n, vref_millivolts),                   \
                                                   IF_ENABLED(CONFIG_ADC_ASYNC, (.stack = thread_stack_##n))};    \
  static struct ads7142_data data_##n;                                                                            \
  DEVICE_DT_INST_DEFINE(n, ads7142_init, NULL, &data_##n, &config_##n, POST_KERNEL, CONFIG_ADC_INIT_PRIORITY,     \
                        &ads7142_api_##n);

DT_INST_FOREACH_STATUS_OKAY(ADC_ADS7142_INST_DEFINE);
