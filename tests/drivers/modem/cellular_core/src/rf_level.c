/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_SPLIT switches the cellular radio to the highest RF level requested, running the
 * vendor script of that level, FULL standing in for a level the modem has no script for.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <modem_cellular_test.h>
#include <zephyr/ztest.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_MODEM_CELLULAR_SPLIT));

/* Without a periodic script, so only the commands under test */
static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));
/* Without a script for RX_ONLY */
static const struct device *const modem_no_rx = DEVICE_DT_GET(DT_NODELABEL(modem_no_rf_rx));

K_MSGQ_DEFINE(rf_levels, sizeof(enum cellular_rf_level), 8, 4);
K_MSGQ_DEFINE(rf_failures, sizeof(struct cellular_evt_rf_failed), 4, 4);

static void rf_handler(const struct device *dev, enum cellular_event event, const void *payload,
		       void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	if (event == CELLULAR_EVENT_RF_LEVEL_CHANGED) {
		const struct cellular_evt_rf_level *evt = payload;

		(void)k_msgq_put(&rf_levels, &evt->level, K_NO_WAIT);
	} else {
		(void)k_msgq_put(&rf_failures, payload, K_NO_WAIT);
	}
}

static void boot_to_ready(const struct device *dev)
{
	k_msgq_purge(&rf_levels);
	k_msgq_purge(&rf_failures);
	zassert_ok(cellular_set_callback(
		dev, CELLULAR_EVENT_RF_LEVEL_CHANGED | CELLULAR_EVENT_RF_FAILED, rf_handler, NULL));
	modem_restart(dev);
	advance_to(dev, BOOT_AT_READY);
}

/* Answer @p cmd with OK, or ERROR unless @p success, and check the driver read it */
static void answer(const char *cmd, bool success)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, cmd);
	if (success) {
		ok(TEST_BACKEND_PIPE_DLCI1);
	} else {
		respond_error(TEST_BACKEND_PIPE_DLCI1);
	}
	expect_read(TEST_BACKEND_PIPE_DLCI1);
}

/* Check @p dev reported and reads @p level as the RF level it switched to */
static void expect_level(const struct device *dev, enum cellular_rf_level level)
{
	enum cellular_rf_level reported;

	zassert_ok(k_msgq_get(&rf_levels, &reported, K_SECONDS(1)), "no RF level change");
	zassert_equal(level, reported);
	zassert_equal(level, modem_cellular_rf_level(dev));
}

static void expect_failure(enum cellular_rf_level level, enum cellular_rf_failure cause)
{
	struct cellular_evt_rf_failed failure;

	zassert_ok(k_msgq_get(&rf_failures, &failure, K_SECONDS(1)), "no RF failure");
	zassert_equal(level, failure.level);
	zassert_equal(cause, failure.cause);
}

ZTEST(modem_cellular_core_rf_level, test_invalid_level)
{
	boot_to_ready(modem);

	zassert_equal(-EINVAL, modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_OFF));
	zassert_equal(-EINVAL, modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_COUNT));
	zassert_equal(-EINVAL, modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_OFF));
	zassert_equal(-EALREADY, modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	expect_no_line(K_MSEC(100));
}

/* RX_ONLY needs no APN, and is switched off again before power down */
ZTEST(modem_cellular_core_rf_level, test_rx_only)
{
	boot_to_ready(modem);

	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);
	expect_no_line(K_MSEC(100));

	suspend_with_rf_and_shutdown(modem);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_RX_ONLY));
}

/* A FULL request without the data context needs no APN */
ZTEST(modem_cellular_core_rf_level, test_full_without_data_context)
{
	boot_to_ready(modem);

	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_FULL));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_FULL);
	zassert_equal(-ENODATA, modem_cellular_data_request(modem));

	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_FULL));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_no_line(K_MSEC(100));
}

/*
 * The highest level requested is run: a data request over RX_ONLY goes through OFF to configure
 * the data context, and its release returns to RX_ONLY.
 */
ZTEST(modem_cellular_core_rf_level, test_highest_level)
{
	set_test_apn();
	boot_to_ready(modem);

	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);

	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_FULL);
	expect_no_line(K_MSEC(100));

	zassert_ok(modem_cellular_data_release(modem));
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);

	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_no_line(K_MSEC(100));
}

/* The data context is configured with the RF off, so FULL reached without it is cycled */
ZTEST(modem_cellular_core_rf_level, test_data_context_after_full)
{
	set_test_apn();
	boot_to_ready(modem);

	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_FULL));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_FULL);
	expect_no_line(K_MSEC(100));

	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_FULL);
	expect_no_line(K_MSEC(100));

	/* Still requested, so FULL is kept once the data context is released */
	zassert_ok(modem_cellular_data_release(modem));
	expect_no_line(K_MSEC(100));
	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_FULL));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
}

/* FULL failing to switch on falls back to RX_ONLY, and is tried again on a new request */
ZTEST(modem_cellular_core_rf_level, test_full_failure_falls_back)
{
	set_test_apn();
	boot_to_ready(modem);

	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);

	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_apn_configured();
	for (int i = 0; i <= CONFIG_MODEM_CELLULAR_RF_MAX_RETRIES; i++) {
		answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, false);
	}
	expect_failure(CELLULAR_RF_LEVEL_FULL, CELLULAR_RF_FAILURE_SCRIPT);
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_RF_RETRY_MS * 2));

	/* Another data request tries again, while the first is still held */
	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_FULL);

	zassert_ok(modem_cellular_data_release(modem));
	zassert_ok(modem_cellular_data_release(modem));
	answer(MODEM_CELLULAR_TEST_RF_RX_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_RX_ONLY);
	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem, CELLULAR_RF_LEVEL_OFF);
}

/* Without a script for RX_ONLY, a request for it switches to FULL, without the data context */
ZTEST(modem_cellular_core_rf_level, test_rx_only_without_script)
{
	boot_to_ready(modem_no_rx);

	zassert_ok(modem_cellular_rf_request(modem_no_rx, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_level(modem_no_rx, CELLULAR_RF_LEVEL_FULL);
	expect_no_line(K_MSEC(100));

	zassert_ok(modem_cellular_rf_release(modem_no_rx, CELLULAR_RF_LEVEL_RX_ONLY));
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_level(modem_no_rx, CELLULAR_RF_LEVEL_OFF);
	expect_no_line(K_MSEC(100));
}

static void rf_level_after(void *fixture)
{
	(void)cellular_set_callback(modem, 0, NULL, NULL);
	(void)cellular_set_callback(modem_no_rx, 0, NULL, NULL);
	modem_test_after(fixture);
}

ZTEST_SUITE(modem_cellular_core_rf_level, NULL, modem_test_setup, modem_test_before,
	    rf_level_after, NULL);
