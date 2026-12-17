/*
 * Copyright (c) 2026 Embeint Pty Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT pwm_h_bridge_buzzer

#include <zephyr/drivers/buzzer.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>

LOG_MODULE_REGISTER(buzzer_pwm_h_bridge, CONFIG_BUZZER_LOG_LEVEL);

#define ANY_ENABLE_GPIO DT_ANY_INST_HAS_PROP_STATUS_OKAY(enable_gpios)

struct buzzer_h_bridge_config {
	struct pwm_dt_spec in1;
	struct pwm_dt_spec in2;
	struct gpio_dt_spec enable;
	uint32_t startup_delay_us;
};

struct buzzer_h_bridge_data {
	const struct device *dev;
	struct k_work_delayable stop_work;
	struct k_mutex lock;
	uint8_t volume_percent;
};

#define DEFAULT_VOLUME_PERCENT 50U

static int buzzer_h_bridge_configure_enable(const struct device *dev, gpio_flags_t flags)
{
#if ANY_ENABLE_GPIO
	const struct buzzer_h_bridge_config *cfg = dev->config;

	if (cfg->enable.port == NULL) {
		return 0;
	}

	return gpio_pin_configure_dt(&cfg->enable, flags);
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(flags);

	return 0;
#endif
}

static int buzzer_h_bridge_set_enable(const struct device *dev, bool enable)
{
#if ANY_ENABLE_GPIO
	const struct buzzer_h_bridge_config *cfg = dev->config;
	int ret;

	if (cfg->enable.port == NULL) {
		return 0;
	}

	ret = gpio_pin_set_dt(&cfg->enable, enable ? 1 : 0);
	if ((ret == 0) && enable && (cfg->startup_delay_us > 0U)) {
		k_busy_wait(cfg->startup_delay_us);
	}

	return ret;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(enable);

	return 0;
#endif
}

static int buzzer_h_bridge_silence(const struct device *dev)
{
	const struct buzzer_h_bridge_config *cfg = dev->config;
	int ret;

	/* Both inputs low: outputs high impedance (coast) */
	ret = pwm_set_pulse_dt(&cfg->in1, 0U);
	if (ret < 0) {
		return ret;
	}

	ret = pwm_set_pulse_dt(&cfg->in2, 0U);
	if (ret < 0) {
		return ret;
	}

	return buzzer_h_bridge_set_enable(dev, false);
}

static int buzzer_h_bridge_drive(const struct device *dev, uint32_t period_ns, uint32_t pulse_ns)
{
	const struct buzzer_h_bridge_config *cfg = dev->config;
	int ret;

	/*
	 * Release both channels before changing the period, as controllers with a period shared
	 * between channels refuse a new period while another channel is generating a waveform.
	 */
	ret = pwm_set_pulse_dt(&cfg->in1, 0U);
	if (ret < 0) {
		return ret;
	}

	ret = pwm_set_pulse_dt(&cfg->in2, 0U);
	if (ret < 0) {
		return ret;
	}

	ret = buzzer_h_bridge_set_enable(dev, true);
	if (ret < 0) {
		return ret;
	}

	ret = pwm_set(cfg->in1.dev, cfg->in1.channel, period_ns, pulse_ns, cfg->in1.flags);
	if (ret < 0) {
		return ret;
	}

	/* IN2 is the complement of IN1, so the buzzer sees the full +/- supply swing */
	return pwm_set(cfg->in2.dev, cfg->in2.channel, period_ns, pulse_ns,
		       cfg->in2.flags ^ PWM_POLARITY_INVERTED);
}

static void buzzer_h_bridge_stop_work(struct k_work *work)
{
	struct k_work_delayable *dw = k_work_delayable_from_work(work);
	struct buzzer_h_bridge_data *data =
		CONTAINER_OF(dw, struct buzzer_h_bridge_data, stop_work);
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = buzzer_h_bridge_silence(data->dev);
	k_mutex_unlock(&data->lock);

	if (ret < 0) {
		LOG_ERR("Failed to silence buzzer (%d)", ret);
	}
}

static void buzzer_h_bridge_cancel_stop(struct buzzer_h_bridge_data *data)
{
	struct k_work_sync sync;

	(void)k_work_cancel_delayable_sync(&data->stop_work, &sync);
}

static int buzzer_h_bridge_tone(const struct device *dev, uint32_t freq_hz, uint32_t duration_ms)
{
	struct buzzer_h_bridge_data *data = dev->data;
	uint32_t period_ns;
	uint32_t pulse_ns;
	bool active;
	int ret;

	/* Cancel outside the lock, the stop work takes it */
	buzzer_h_bridge_cancel_stop(data);

	k_mutex_lock(&data->lock, K_FOREVER);
	active = (freq_hz != BUZZER_FREQ_REST) && (data->volume_percent != 0U);

	if (active) {
		period_ns = NSEC_PER_SEC / freq_hz;
		/*
		 * The differential output is +V for the pulse and -V for the rest of the period,
		 * so the fundamental peaks at 50% duty. Map the linear volume percentage onto
		 * 0-50% duty.
		 */
		pulse_ns = (uint32_t)((uint64_t)period_ns * data->volume_percent /
				      (2U * BUZZER_VOLUME_MAX));
		ret = buzzer_h_bridge_drive(dev, period_ns, pulse_ns);
	} else {
		ret = buzzer_h_bridge_silence(dev);
	}

	if ((ret == 0) && active && (duration_ms != BUZZER_DURATION_FOREVER)) {
		ret = k_work_schedule(&data->stop_work, K_MSEC(duration_ms));
		ret = (ret < 0) ? ret : 0;
	}

	if ((ret < 0) && active) {
		(void)buzzer_h_bridge_silence(dev);
	}

	k_mutex_unlock(&data->lock);

	return ret;
}

static int buzzer_h_bridge_stop(const struct device *dev)
{
	struct buzzer_h_bridge_data *data = dev->data;
	int ret;

	buzzer_h_bridge_cancel_stop(data);

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = buzzer_h_bridge_silence(dev);
	k_mutex_unlock(&data->lock);

	return ret;
}

static int buzzer_h_bridge_set_volume(const struct device *dev, uint8_t percent)
{
	struct buzzer_h_bridge_data *data = dev->data;

	if (percent > BUZZER_VOLUME_MAX) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->volume_percent = percent;
	k_mutex_unlock(&data->lock);

	if (percent == 0U) {
		return buzzer_h_bridge_stop(dev);
	}

	return 0;
}

static int buzzer_h_bridge_beep(const struct device *dev, uint32_t duration_ms)
{
	const struct buzzer_h_bridge_config *cfg = dev->config;

	if (cfg->in1.period == 0U) {
		return -ENOTSUP;
	}

	return buzzer_h_bridge_tone(dev, (uint32_t)(NSEC_PER_SEC / cfg->in1.period), duration_ms);
}

static int buzzer_h_bridge_pm_action(const struct device *dev, enum pm_device_action action)
{
	int ret;

	switch (action) {
	case PM_DEVICE_ACTION_TURN_ON:
		ret = buzzer_h_bridge_configure_enable(dev, GPIO_OUTPUT_INACTIVE);
		if (ret < 0) {
			return ret;
		}

		return buzzer_h_bridge_silence(dev);
	case PM_DEVICE_ACTION_RESUME:
		return 0;
	case PM_DEVICE_ACTION_SUSPEND:
		return buzzer_h_bridge_stop(dev);
	case PM_DEVICE_ACTION_TURN_OFF:
		/* Supply is about to be removed, avoid back-powering the bridge */
		ret = buzzer_h_bridge_configure_enable(dev, GPIO_DISCONNECTED);

		return (ret == -ENOTSUP) ? 0 : ret;
	default:
		return -ENOTSUP;
	}
}

static int buzzer_h_bridge_init(const struct device *dev)
{
	const struct buzzer_h_bridge_config *cfg = dev->config;
	struct buzzer_h_bridge_data *data = dev->data;

	if (!pwm_is_ready_dt(&cfg->in1)) {
		LOG_ERR_DEVICE_NOT_READY(cfg->in1.dev);
		return -ENODEV;
	}

	if (!pwm_is_ready_dt(&cfg->in2)) {
		LOG_ERR_DEVICE_NOT_READY(cfg->in2.dev);
		return -ENODEV;
	}

#if ANY_ENABLE_GPIO
	if ((cfg->enable.port != NULL) && !gpio_is_ready_dt(&cfg->enable)) {
		LOG_ERR_DEVICE_NOT_READY(cfg->enable.port);
		return -ENODEV;
	}
#endif

	data->dev = dev;
	data->volume_percent = DEFAULT_VOLUME_PERCENT;
	k_mutex_init(&data->lock);
	k_work_init_delayable(&data->stop_work, buzzer_h_bridge_stop_work);

	return pm_device_driver_init(dev, buzzer_h_bridge_pm_action);
}

static DEVICE_API(buzzer, buzzer_h_bridge_api) = {
	.tone = buzzer_h_bridge_tone,
	.set_volume = buzzer_h_bridge_set_volume,
	.beep = buzzer_h_bridge_beep,
	.stop = buzzer_h_bridge_stop,
};

#define BUZZER_H_BRIDGE_INIT(inst)                                                                 \
	BUILD_ASSERT(DT_INST_PROP_LEN(inst, pwms) == 2, "pwms must specify IN1 and IN2");          \
                                                                                                   \
	static const struct buzzer_h_bridge_config buzzer_h_bridge_cfg_##inst = {                  \
		.in1 = PWM_DT_SPEC_INST_GET_BY_IDX(inst, 0),                                       \
		.in2 = PWM_DT_SPEC_INST_GET_BY_IDX(inst, 1),                                       \
		.enable = GPIO_DT_SPEC_INST_GET_OR(inst, enable_gpios, {}),                        \
		.startup_delay_us = DT_INST_PROP(inst, startup_delay_us),                          \
	};                                                                                         \
                                                                                                   \
	static struct buzzer_h_bridge_data buzzer_h_bridge_data_##inst;                            \
                                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(inst, buzzer_h_bridge_pm_action);                                 \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, buzzer_h_bridge_init, PM_DEVICE_DT_INST_GET(inst),             \
			      &buzzer_h_bridge_data_##inst, &buzzer_h_bridge_cfg_##inst,           \
			      POST_KERNEL, CONFIG_BUZZER_INIT_PRIORITY, &buzzer_h_bridge_api);

DT_INST_FOREACH_STATUS_OKAY(BUZZER_H_BRIDGE_INIT)
