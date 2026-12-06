/*
 * Copyright 2021 Grinn
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT microchip_mcp47cvd22

#include <zephyr/kernel.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(dac_mcp47cvd22, CONFIG_DAC_LOG_LEVEL);

/* Device characteristics */
#define MCP47CVD22_MAX_CHANNEL 2U
#define MCP47CVD22_RESOLUTION  0xC
#define MCP47CVD22_DAC_MAX_VAL ((1U << MCP47CVD22_RESOLUTION) - 1U)

/* Command format - register address must be shifted 3 bits left */
#define MCP47CVD22_CMD_SHIFT 3U

/* Volatile register addresses (unshifted) */
#define MCP47CVD22_REG_VOL_DAC_WIPER_0 0x0
#define MCP47CVD22_REG_VOL_DAC_WIPER_1 0x1
#define MCP47CVD22_REG_VOL_VREF        0x08
#define MCP47CVD22_REG_VOL_PWR_DOWN    0x09
#define MCP47CVD22_REG_VOL_GAIN_STAT   0x0A

/* Voltage reference settings */
#define MCP47CVD22_VREF_VDD       0x00
#define MCP47CVD22_VREF_INT       0x01
#define MCP47CVD22_VREF_EXT_UNBUF 0x02
#define MCP47CVD22_VREF_EXT_BUF   0x03
#define MCP47CVD22_VREF_OFFSET_0  0UL
#define MCP47CVD22_VREF_OFFSET_1  2UL
#define MCP47CVD22_VREF_MASK      0x03

/* Power-down mode settings */
#define MCP47CVD22_PWR_DOWN_NORMAL   0x00
#define MCP47CVD22_PWR_DOWN_1K       0x01
#define MCP47CVD22_PWR_DOWN_100K     0x02
#define MCP47CVD22_PWR_DOWN_OPEN     0x03
#define MCP47CVD22_PWR_DOWN_OFFSET_0 0UL
#define MCP47CVD22_PWR_DOWN_OFFSET_1 2UL
#define MCP47CVD22_PWR_DOWN_MASK     0x03

/* Gain settings */
#define MCP47CVD22_GAIN_1X       0x00
#define MCP47CVD22_GAIN_2X       0x01
#define MCP47CVD22_GAIN_OFFSET_0 8UL
#define MCP47CVD22_GAIN_OFFSET_1 9UL
#define MCP47CVD22_GAIN_MASK     0x01

struct mcp47cvd22_config {
	struct i2c_dt_spec bus;
	uint8_t power_down[MCP47CVD22_MAX_CHANNEL];
	uint8_t voltage_reference[MCP47CVD22_MAX_CHANNEL];
	uint8_t gain[MCP47CVD22_MAX_CHANNEL];
};

static int mcp47cvd22_channel_setup(const struct device *dev,
				    const struct dac_channel_cfg *channel_cfg)
{
	if (channel_cfg->channel_id >= MCP47CVD22_MAX_CHANNEL) {
		return -ENOTSUP;
	}

	if (channel_cfg->resolution != MCP47CVD22_RESOLUTION) {
		return -ENOTSUP;
	}

	if (channel_cfg->internal) {
		return -ENOTSUP;
	}

	return 0;
}

static int mcp47cvd22_write_value(const struct device *dev, uint8_t channel, uint32_t value)
{
	const struct mcp47cvd22_config *config = (struct mcp47cvd22_config *)dev->config;
	uint8_t reg_addr;
	uint8_t tx_data[3];
	int ret;

	if (channel >= MCP47CVD22_MAX_CHANNEL) {
		return -ENOTSUP;
	}

	if (value > MCP47CVD22_DAC_MAX_VAL) {
		return -ENOTSUP;
	}

	/* Select the appropriate wiper register based on channel */
	reg_addr = (channel == 0) ? MCP47CVD22_REG_VOL_DAC_WIPER_0 : MCP47CVD22_REG_VOL_DAC_WIPER_1;

	/* Write 12-bit value to volatile DAC wiper register (16-bit register) */
	/* Format: register address (shifted 3 bits left) + 2 data bytes (high byte, low byte) */
	/* High byte contains upper 8 bits, low byte contains lower 4 bits in upper nibble */
	tx_data[0] = reg_addr << MCP47CVD22_CMD_SHIFT;
	tx_data[1] = (value >> 8) & 0x0F;
	tx_data[2] = (value) & 0xFF;

	ret = i2c_write_dt(&config->bus, tx_data, sizeof(tx_data));

	return ret;
}

static int dac_mcp47cvd22_init(const struct device *dev)
{
	const struct mcp47cvd22_config *config = dev->config;
	int ret;
	uint8_t vref_val = 0;
	uint8_t pwr_down_val = 0;
	uint16_t gain_val = 0;

	if (!device_is_ready(config->bus.bus)) {
		LOG_ERR("%s device not found", config->bus.bus->name);
		return -ENODEV;
	}

	/* Configure voltage reference for both channels (16-bit register) */
	/* Bits [1:0] = channel 0 vref, bits [3:2] = channel 1 vref */
	vref_val =
		((config->voltage_reference[0] & MCP47CVD22_VREF_MASK)
		 << MCP47CVD22_VREF_OFFSET_0) |
		((config->voltage_reference[1] & MCP47CVD22_VREF_MASK) << MCP47CVD22_VREF_OFFSET_1);

	uint8_t vref_data[3] = {MCP47CVD22_REG_VOL_VREF << MCP47CVD22_CMD_SHIFT, 0x00, vref_val};
	ret = i2c_write_dt(&config->bus, vref_data, sizeof(vref_data));
	if (ret != 0) {
		LOG_ERR("Failed to write VREF register: %d", ret);
		return ret;
	}

	/* Configure power-down mode for both channels (16-bit register) */
	/* Bits [1:0] = channel 0 pd, bits [3:2] = channel 1 pd */
	pwr_down_val = ((config->power_down[0] & MCP47CVD22_PWR_DOWN_MASK)
			<< MCP47CVD22_PWR_DOWN_OFFSET_0) |
		       ((config->power_down[1] & MCP47CVD22_PWR_DOWN_MASK)
			<< MCP47CVD22_PWR_DOWN_OFFSET_1);

	uint8_t pwr_down_data[3] = {MCP47CVD22_REG_VOL_PWR_DOWN << MCP47CVD22_CMD_SHIFT, 0x00,
				    pwr_down_val};
	ret = i2c_write_dt(&config->bus, pwr_down_data, sizeof(pwr_down_data));
	if (ret != 0) {
		LOG_ERR("Failed to write power-down register: %d", ret);
		return ret;
	}

	/* Configure gain for both channels (16-bit register) */
	/* Bit 8 = channel 0 gain, bit 9 = channel 1 gain */
	gain_val = ((config->gain[0] & MCP47CVD22_GAIN_MASK) << MCP47CVD22_GAIN_OFFSET_0) |
		   ((config->gain[1] & MCP47CVD22_GAIN_MASK) << MCP47CVD22_GAIN_OFFSET_1);
#if 1
	/* Write gain register (16-bit register) */
	uint8_t gain_data[3] = {MCP47CVD22_REG_VOL_GAIN_STAT << MCP47CVD22_CMD_SHIFT,
				(gain_val >> 8) & 0xFF, gain_val & 0xFF};
	ret = i2c_write_dt(&config->bus, gain_data, sizeof(gain_data));
	if (ret != 0) {
		LOG_ERR("Failed to write gain register: %d", ret);
		return ret;
	}
#endif
	LOG_INF("MCP47CVD22 initialized: VREF=0x%02x, PWR_DOWN=0x%02x, GAIN=0x%04x", vref_val,
		pwr_down_val, gain_val);

	return 0;
}

static DEVICE_API(dac, mcp47cvd22_driver_api) = {
	.channel_setup = mcp47cvd22_channel_setup,
	.write_value = mcp47cvd22_write_value,
};

#define INST_DT_MCP47CVD22(index)                                                                  \
	static const struct mcp47cvd22_config mcp47cvd22_config_##index = {                        \
		.bus = I2C_DT_SPEC_INST_GET(index),                                                \
		.power_down = DT_INST_PROP(index, power_down_mode),                                \
		.voltage_reference = DT_INST_PROP(index, voltage_reference),                       \
		.gain = DT_INST_PROP_OR(index, gain, {0}),                                         \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(index, dac_mcp47cvd22_init, NULL, NULL, &mcp47cvd22_config_##index,  \
			      POST_KERNEL, CONFIG_DAC_MCP47CVD22_INIT_PRIORITY,                    \
			      &mcp47cvd22_driver_api);

DT_INST_FOREACH_STATUS_OKAY(INST_DT_MCP47CVD22);
