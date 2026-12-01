/*
 * Copyright (c) 2022, Commonwealth Scientific and Industrial Research
 * Organisation (CSIRO) ABN 41 687 119 230.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>

static int dev_pm_control_resume_ret;
static int dev_pm_control_turn_on_ret;

static int dev_init(const struct device *dev)
{
	if (!pm_device_is_powered(dev)) {
		pm_device_init_off(dev);
	}
	return 0;
}

int dev_pm_control(const struct device *dev, enum pm_device_action action)
{
	ARG_UNUSED(dev);

	int ret = 0;

	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		break;
	case PM_DEVICE_ACTION_RESUME:
		ret = dev_pm_control_resume_ret;
		break;
	case PM_DEVICE_ACTION_TURN_ON:
		ret = dev_pm_control_turn_on_ret;
		break;
	case PM_DEVICE_ACTION_TURN_OFF:
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

PM_DEVICE_DT_DEFINE(DT_NODELABEL(test_dev), dev_pm_control);
DEVICE_DT_DEFINE(DT_NODELABEL(test_dev), dev_init, PM_DEVICE_DT_GET(DT_NODELABEL(test_dev)),
		 NULL, NULL, POST_KERNEL, 80, NULL);

ZTEST(device_power_domain, test_device_power_domain)
{
	const struct device *const reg_0 = DEVICE_DT_GET(DT_NODELABEL(test_reg_0));
	const struct device *const reg_1 = DEVICE_DT_GET(DT_NODELABEL(test_reg_1));
	const struct device *const reg_chained = DEVICE_DT_GET(DT_NODELABEL(test_reg_chained));
	const struct device *const dev = DEVICE_DT_GET(DT_NODELABEL(test_dev));
	enum pm_device_state state;

	/* Initial power state */
	zassert_true(pm_device_is_powered(reg_0), "");
	zassert_true(pm_device_is_powered(reg_1), "");
	zassert_true(pm_device_is_powered(reg_chained), "");
	zassert_true(pm_device_is_powered(dev), "");

	TC_PRINT("Enabling runtime power management on regulators\n");

	pm_device_runtime_enable(dev);
	pm_device_runtime_enable(reg_chained);
	pm_device_runtime_enable(reg_1);
	pm_device_runtime_enable(reg_0);

	/* Power domains should now be suspended */
	zassert_true(pm_device_is_powered(reg_0), "");
	zassert_true(pm_device_is_powered(reg_1), "");
	zassert_false(pm_device_is_powered(reg_chained), "");
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");

	TC_PRINT("Cycling: %s\n", reg_0->name);

	/* reg_chained is powered off reg_0, so it's power state should change */
	pm_device_runtime_get(reg_0);
	zassert_true(pm_device_is_powered(reg_chained), "");
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_runtime_put(reg_0);
	zassert_false(pm_device_is_powered(reg_chained), "");

	TC_PRINT("Cycling: %s\n", reg_1->name);

	pm_device_runtime_get(reg_1);
	zassert_false(pm_device_is_powered(reg_chained), "");
	zassert_true(pm_device_is_powered(dev), "");
	/* dev is on reg_1, should have automatically moved to suspended */
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_SUSPENDED, state, "");
	pm_device_runtime_put(reg_1);
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");

	TC_PRINT("Cycling: %s\n", reg_chained->name);

	/* reg_chained should be powered after being requested */
	pm_device_runtime_get(reg_chained);
	zassert_true(pm_device_is_powered(reg_chained), "");
	zassert_false(pm_device_is_powered(dev), "");
	/* dev is not on reg_chained but does reference it, should still be in OFF */
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	pm_device_runtime_put(reg_chained);

	TC_PRINT("Requesting dev: %s\n", dev->name);

	/* Directly request the supported device */
	pm_device_runtime_get(dev);
	zassert_true(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_ACTIVE, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_ACTIVE, state, "");
	pm_device_state_get(reg_chained, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	/* Directly release the supported device */
	pm_device_runtime_put(dev);
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_SUSPENDED, state, "");
	pm_device_state_get(reg_chained, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");

	/* Directly request the supported device multiple times */
	pm_device_runtime_get(dev);
	pm_device_runtime_get(dev);
	pm_device_runtime_get(dev);
	/* Directly release the supported device the first time, check all still powered */
	pm_device_runtime_put(dev);
	zassert_true(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_ACTIVE, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_ACTIVE, state, "");
	/* Release the supported device the twice using async */
	zassert_ok(pm_device_runtime_put_async(dev, K_SECONDS(1)));
	zassert_ok(pm_device_runtime_put_async(dev, K_SECONDS(1)));
	k_sleep(K_SECONDS(2));
	/* Check all off */
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_SUSPENDED, state, "");

	/* Directly request the supported device but turn on fails */
	dev_pm_control_turn_on_ret = -EBUSY;
	pm_device_runtime_get(dev);
	dev_pm_control_turn_on_ret = 0;
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_SUSPENDED, state, "");
	pm_device_state_get(reg_chained, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");

	/* Directly request the supported device but resume fails */
	dev_pm_control_resume_ret = -EBUSY;
	pm_device_runtime_get(dev);
	dev_pm_control_resume_ret = 0;
	zassert_false(pm_device_is_powered(dev), "");
	pm_device_state_get(dev, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");
	pm_device_state_get(reg_1, &state);
	zassert_equal(PM_DEVICE_STATE_SUSPENDED, state, "");
	pm_device_state_get(reg_chained, &state);
	zassert_equal(PM_DEVICE_STATE_OFF, state, "");

	TC_PRINT("DONE\n");
}

#define TEST_REG_DELAY_STARTUP_US DT_PROP(DT_NODELABEL(test_reg_delay), startup_delay_us)
#define TEST_DEV_DELAY_COUNT      4

struct turn_on_record {
	const struct device *dev;
	int64_t ticks;
};

static struct turn_on_record turn_on_log[TEST_DEV_DELAY_COUNT];
static size_t turn_on_count;

static int delay_dev_pm_control(const struct device *dev, enum pm_device_action action)
{
	if (action == PM_DEVICE_ACTION_TURN_ON) {
		zassert_true(turn_on_count < ARRAY_SIZE(turn_on_log));
		turn_on_log[turn_on_count].dev = dev;
		turn_on_log[turn_on_count].ticks = k_uptime_ticks();
		turn_on_count++;
	}
	return 0;
}

#define TEST_DEV_DELAY_DEFINE(node_id)                                                             \
	PM_DEVICE_DT_DEFINE(node_id, delay_dev_pm_control);                                        \
	DEVICE_DT_DEFINE(node_id, dev_init, PM_DEVICE_DT_GET(node_id), NULL, NULL, POST_KERNEL,    \
			 80, NULL);

TEST_DEV_DELAY_DEFINE(DT_NODELABEL(test_dev_delay_a))
TEST_DEV_DELAY_DEFINE(DT_NODELABEL(test_dev_delay_b))
TEST_DEV_DELAY_DEFINE(DT_NODELABEL(test_dev_delay_c))
TEST_DEV_DELAY_DEFINE(DT_NODELABEL(test_dev_delay_d))

ZTEST(device_power_domain, test_device_power_domain_startup_delay)
{
	const struct device *const reg = DEVICE_DT_GET(DT_NODELABEL(test_reg_delay));
	/* Expected TURN_ON order, ascending by zephyr,startup-delay-expected-us */
	const struct device *const devs[TEST_DEV_DELAY_COUNT] = {
		DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_c)),
		DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_b)),
		DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_d)),
		DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_a)),
	};
	const uint32_t delays_us[TEST_DEV_DELAY_COUNT] = {0U, 10000U, 20000U, 30000U};
	enum pm_device_state state;
	int64_t start;

	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		zassert_ok(pm_device_runtime_enable(devs[i]));
	}
	zassert_ok(pm_device_runtime_enable(reg));
	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		zassert_false(pm_device_is_powered(devs[i]));
	}

	turn_on_count = 0;
	start = k_uptime_ticks();
	zassert_ok(pm_device_runtime_get(reg));
	zassert_equal(turn_on_count, TEST_DEV_DELAY_COUNT);

	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		/* Delays are measured from when the domain is up, not cumulative */
		uint64_t min_us = TEST_REG_DELAY_STARTUP_US + delays_us[i];
		uint64_t elapsed_us = k_ticks_to_us_floor64(turn_on_log[i].ticks - start);

		TC_PRINT("%s turned on after %llu us\n", turn_on_log[i].dev->name, elapsed_us);
		zassert_equal(turn_on_log[i].dev, devs[i], "TURN_ON %zu ran on %s", i,
			      turn_on_log[i].dev->name);
		zassert_true(elapsed_us >= min_us, "%s turned on after %llu us, expected >= %llu",
			     devs[i]->name, elapsed_us, min_us);
		zassert_true(elapsed_us < (min_us + 1000U),
			     "%s turned on after %llu us, expected < %llu", devs[i]->name,
			     elapsed_us, min_us + 1000U);
		pm_device_state_get(devs[i], &state);
		zassert_equal(state, PM_DEVICE_STATE_SUSPENDED);
	}

	zassert_ok(pm_device_runtime_put(reg));
	for (size_t i = 0; i < ARRAY_SIZE(devs); i++) {
		zassert_false(pm_device_is_powered(devs[i]));
	}
}

ZTEST(device_power_domain, test_device_power_domain_startup_delay_variation)
{
	const struct device *const dev_b = DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_b));
	const struct device *const dev_c = DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_c));
	const struct device *const dev_d = DEVICE_DT_GET(DT_NODELABEL(test_dev_delay_d));

	/* Expected 20 ms, maximum 50 ms */
	zassert_equal(pm_device_startup_delay_variation_us(dev_d), 30000U);
	/* No maximum */
	zassert_equal(pm_device_startup_delay_variation_us(dev_b), 0U);
	/* No power timing */
	zassert_equal(pm_device_startup_delay_variation_us(dev_c), 0U);
}

ZTEST_SUITE(device_power_domain, NULL, NULL, NULL, NULL, NULL);
