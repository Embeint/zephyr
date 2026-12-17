/*
 * Copyright (c) 2026 Embeint Holdings Pty Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Microchip MCP45XX/MCP46XX I2C digital potentiometers and rheostats.
 *
 * Register information from the MCP453X/455X/463X/465X (DS22096B) and
 * MCP454X/456X/464X/466X (DS22107B) datasheets.
 *
 * Each resistor network is a DAC channel at the device resolution (7 or 8
 * bits). The output value is the volatile wiper position, from 0 (wiper at
 * terminal B) to 2^N (wiper at terminal A). The full-scale value is accepted
 * in addition to the range of the resolution, as the network has 2^N + 1 taps.
 * The wiper is not modified at boot. The nonvolatile wipers are accessed
 * through the reset value API. High Voltage commands (WiperLock and EEPROM
 * write protection configuration) are not supported.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/dac.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(dac_mcp45xx, CONFIG_DAC_LOG_LEVEL);

/* Memory map */
#define MCP45XX_REG_VOLATILE_WIPER(n) (0x00U + (n))
#define MCP45XX_REG_NV_WIPER(n)       (0x02U + (n))
#define MCP45XX_REG_STATUS            0x05U

/* Command byte: AD3:AD0 | C1:C0 | D9:D8 */
#define MCP45XX_CMD_ADDR_SHIFT 4U
#define MCP45XX_CMD_WRITE      (0x0U << 2U)
#define MCP45XX_CMD_READ       (0x3U << 2U)
#define MCP45XX_DATA_MASK      BIT_MASK(9)

/* Status register, only meaningful on devices with nonvolatile memory */
#define MCP45XX_STATUS_RESERVED (BIT_MASK(5) << 4U)
#define MCP45XX_STATUS_EEWA     BIT(3)
#define MCP45XX_STATUS_WL(n)    BIT(1U + (n))
#define MCP45XX_STATUS_WP       BIT(0)

/* EEPROM write cycle time is 10 ms maximum */
#define MCP45XX_EEPROM_TIMEOUT K_MSEC(20)
#define MCP45XX_EEPROM_POLL    K_MSEC(1)

struct mcp45xx_config {
	struct i2c_dt_spec bus;
	/* Resolution of the resistor network (7 or 8 bits) */
	uint8_t resolution;
	/* Number of resistor networks (1 or 2) */
	uint8_t channel_count;
	/* Device has nonvolatile wiper memory */
	bool nonvolatile;
};

struct mcp45xx_data {
#ifdef CONFIG_DAC_RESET_VALUE
	/* Serialises EEPROM writes and the following busy poll */
	struct k_mutex lock;
#endif
	/* Channels with WiperLock enabled, only modifiable through High Voltage commands */
	uint8_t wiper_locked;
};

/* The resistor network has 2^N + 1 taps, full-scale connects the wiper to terminal A */
static inline uint32_t mcp45xx_full_scale(const struct mcp45xx_config *config)
{
	return BIT(config->resolution);
}

static int mcp45xx_reg_read(const struct device *dev, uint8_t reg, uint16_t *value)
{
	const struct mcp45xx_config *config = dev->config;
	uint8_t cmd = (reg << MCP45XX_CMD_ADDR_SHIFT) | MCP45XX_CMD_READ;
	uint8_t rx[2];
	int rc;

	rc = i2c_write_read_dt(&config->bus, &cmd, 1, rx, sizeof(rx));
	if (rc < 0) {
		return rc;
	}
	*value = ((rx[0] << 8U) | rx[1]) & MCP45XX_DATA_MASK;
	return 0;
}

static int mcp45xx_reg_write(const struct device *dev, uint8_t reg, uint16_t value)
{
	const struct mcp45xx_config *config = dev->config;
	uint8_t tx[2] = {
		(reg << MCP45XX_CMD_ADDR_SHIFT) | MCP45XX_CMD_WRITE | ((value >> 8U) & 0x01U),
		value & 0xFFU,
	};

	return i2c_write_dt(&config->bus, tx, sizeof(tx));
}

static int mcp45xx_channel_setup(const struct device *dev,
				 const struct dac_channel_cfg *channel_cfg)
{
	const struct mcp45xx_config *config = dev->config;

	if (channel_cfg->channel_id >= config->channel_count) {
		return -EINVAL;
	}
	if ((channel_cfg->resolution != config->resolution) || channel_cfg->buffered ||
	    channel_cfg->internal) {
		return -ENOTSUP;
	}
	return 0;
}

static int mcp45xx_write_value(const struct device *dev, uint8_t channel, uint32_t value)
{
	const struct mcp45xx_config *config = dev->config;
	struct mcp45xx_data *data = dev->data;

	if ((channel >= config->channel_count) || (value > mcp45xx_full_scale(config))) {
		return -EINVAL;
	}
	if ((data->wiper_locked & BIT(channel)) != 0U) {
		return -EACCES;
	}
	return mcp45xx_reg_write(dev, MCP45XX_REG_VOLATILE_WIPER(channel), value);
}

static int mcp45xx_read_value(const struct device *dev, uint8_t channel, uint32_t *value)
{
	const struct mcp45xx_config *config = dev->config;
	uint16_t wiper;
	int rc;

	if (channel >= config->channel_count) {
		return -EINVAL;
	}
	rc = mcp45xx_reg_read(dev, MCP45XX_REG_VOLATILE_WIPER(channel), &wiper);
	if (rc == 0) {
		*value = wiper;
	}
	return rc;
}

#ifdef CONFIG_DAC_RESET_VALUE
static int mcp45xx_reset_value_set(const struct device *dev, uint8_t channel, uint32_t value)
{
	const struct mcp45xx_config *config = dev->config;
	struct mcp45xx_data *data = dev->data;
	k_timepoint_t timeout;
	uint16_t status;
	int rc;

	if (!config->nonvolatile) {
		return -ENOSYS;
	}
	if ((channel >= config->channel_count) || (value > mcp45xx_full_scale(config))) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	rc = mcp45xx_reg_read(dev, MCP45XX_REG_STATUS, &status);
	if (rc < 0) {
		goto end;
	}
	if ((status & (MCP45XX_STATUS_WP | MCP45XX_STATUS_WL(channel))) != 0U) {
		LOG_WRN("%s: EEPROM locked (%03x)", dev->name, status);
		rc = -EACCES;
		goto end;
	}
	rc = mcp45xx_reg_write(dev, MCP45XX_REG_NV_WIPER(channel), value);
	if (rc < 0) {
		goto end;
	}

	/* Wait for the EEPROM write cycle to complete */
	timeout = sys_timepoint_calc(MCP45XX_EEPROM_TIMEOUT);
	do {
		k_sleep(MCP45XX_EEPROM_POLL);
		rc = mcp45xx_reg_read(dev, MCP45XX_REG_STATUS, &status);
		if (rc < 0) {
			goto end;
		}
		if ((status & MCP45XX_STATUS_EEWA) == 0U) {
			goto end;
		}
	} while (!sys_timepoint_expired(timeout));
	rc = -ETIMEDOUT;
end:
	k_mutex_unlock(&data->lock);
	return rc;
}

static int mcp45xx_reset_value_get(const struct device *dev, uint8_t channel, uint32_t *value)
{
	const struct mcp45xx_config *config = dev->config;
	struct mcp45xx_data *data = dev->data;
	uint16_t wiper;
	int rc;

	if (!config->nonvolatile) {
		return -ENOSYS;
	}
	if (channel >= config->channel_count) {
		return -EINVAL;
	}

	/* Nonvolatile memory is not accessible during an EEPROM write cycle */
	k_mutex_lock(&data->lock, K_FOREVER);
	rc = mcp45xx_reg_read(dev, MCP45XX_REG_NV_WIPER(channel), &wiper);
	k_mutex_unlock(&data->lock);
	if (rc == 0) {
		*value = wiper;
	}
	return rc;
}
#endif /* CONFIG_DAC_RESET_VALUE */

static int mcp45xx_init(const struct device *dev)
{
	const struct mcp45xx_config *config = dev->config;
	struct mcp45xx_data *data = dev->data;
	uint16_t status;
	int rc;

#ifdef CONFIG_DAC_RESET_VALUE
	k_mutex_init(&data->lock);
#endif

	if (!i2c_is_ready_dt(&config->bus)) {
		return -ENODEV;
	}

	/* Validate communications, the reserved bits read as 1 on all devices */
	rc = mcp45xx_reg_read(dev, MCP45XX_REG_STATUS, &status);
	if (rc < 0) {
		LOG_ERR("%s: Failed to read status (%d)", dev->name, rc);
		return rc;
	}
	if ((status & MCP45XX_STATUS_RESERVED) != MCP45XX_STATUS_RESERVED) {
		LOG_ERR("%s: Unexpected status %03x", dev->name, status);
		return -EIO;
	}

	/* Volatile devices have no status bits, the register reads a fixed value */
	if (config->nonvolatile) {
		for (uint8_t i = 0U; i < config->channel_count; i++) {
			if ((status & MCP45XX_STATUS_WL(i)) != 0U) {
				data->wiper_locked |= BIT(i);
				LOG_WRN("%s: WiperLock enabled on channel %d", dev->name, i);
			}
		}
	}
	return 0;
}

static DEVICE_API(dac, mcp45xx_api) = {
	.channel_setup = mcp45xx_channel_setup,
	.write_value = mcp45xx_write_value,
	.read_value = mcp45xx_read_value,
#ifdef CONFIG_DAC_RESET_VALUE
	.reset_value_set = mcp45xx_reset_value_set,
	.reset_value_get = mcp45xx_reset_value_get,
#endif
};

#define MCP45XX_INST_DEFINE(inst, name, res, channels, nv)                                         \
	static struct mcp45xx_data data_##name##_##inst;                                           \
	static const struct mcp45xx_config config_##name##_##inst = {                              \
		.bus = I2C_DT_SPEC_INST_GET(inst),                                                 \
		.resolution = res,                                                                 \
		.channel_count = channels,                                                         \
		.nonvolatile = nv,                                                                 \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(inst, mcp45xx_init, NULL, &data_##name##_##inst,                     \
			      &config_##name##_##inst, POST_KERNEL,                                \
			      CONFIG_DAC_MCP45XX_INIT_PRIORITY, &mcp45xx_api);

/* Volatile devices */

#define DT_DRV_COMPAT microchip_mcp4531
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 1, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4532
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 1, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4551
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 1, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4552
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 1, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4631
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 2, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4632
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 2, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4651
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 2, false)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4652
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 2, false)
#undef DT_DRV_COMPAT

/* Nonvolatile devices */

#define DT_DRV_COMPAT microchip_mcp4541
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 1, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4542
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 1, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4561
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 1, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4562
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 1, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4641
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 2, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4642
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 7, 2, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4661
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 2, true)
#undef DT_DRV_COMPAT

#define DT_DRV_COMPAT microchip_mcp4662
DT_INST_FOREACH_STATUS_OKAY_VARGS(MCP45XX_INST_DEFINE, DT_DRV_COMPAT, 8, 2, true)
#undef DT_DRV_COMPAT
