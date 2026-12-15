/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_V2 leaves the LTE RF disabled once ready, as the init script does, and
 * enables it while at least one request for it is held.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <modem_cellular_test.h>
#include <zephyr/ztest.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_MODEM_CELLULAR_V2));

/* Without a periodic script, so that only the commands under test are sent */
static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));

K_MSGQ_DEFINE(enable_failures, sizeof(enum cellular_lte_rf_enable_failure), 4, 4);

static void enable_failed_handler(const struct device *dev, enum cellular_event event,
				  const void *payload, void *user_data)
{
	const struct cellular_evt_lte_rf_enable_failed *failure = payload;

	ARG_UNUSED(dev);
	ARG_UNUSED(event);
	ARG_UNUSED(user_data);

	(void)k_msgq_put(&enable_failures, &failure->cause, K_NO_WAIT);
}

static void watch_enable_failures(void)
{
	k_msgq_purge(&enable_failures);
	zassert_ok(cellular_set_callback(modem, CELLULAR_EVENT_LTE_RF_ENABLE_FAILED,
					 enable_failed_handler, NULL));
}

static void expect_enable_failure(enum cellular_lte_rf_enable_failure expected, k_timeout_t wait)
{
	enum cellular_lte_rf_enable_failure cause;

	zassert_ok(k_msgq_get(&enable_failures, &cause, wait), "no LTE RF enable failure");
	zassert_equal(expected, cause);
}

static void boot_to_ready(void)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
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

static void enable_rf(void)
{
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
}

ZTEST(modem_cellular_v2_lte_rf, test_off_until_requested)
{
	boot_to_ready();
	expect_no_line(K_MSEC(100));

	enable_rf();
	expect_no_line(K_MSEC(100));
}

K_MSGQ_DEFINE(callback_request_results, sizeof(int), 1, 4);

static void request_rf_on_suspend(const struct device *dev, enum cellular_event event,
				  const void *payload, void *user_data)
{
	int ret;

	ARG_UNUSED(event);
	ARG_UNUSED(payload);
	ARG_UNUSED(user_data);

	ret = modem_cellular_lte_rf_request(dev);
	(void)k_msgq_put(&callback_request_results, &ret, K_NO_WAIT);
}

ZTEST(modem_cellular_v2_lte_rf, test_request_rejected_from_suspend_callback)
{
	int ret;

	boot_to_ready();
	k_msgq_purge(&callback_request_results);
	zassert_ok(cellular_set_callback(modem, CELLULAR_EVENT_MODEM_SUSPENDED,
					 request_rf_on_suspend, NULL));

	suspend_and_shutdown(modem);
	zassert_ok(k_msgq_get(&callback_request_results, &ret, K_SECONDS(1)));
	zassert_equal(-EDEADLK, ret);
	zassert_equal(-EALREADY, modem_cellular_lte_rf_release(modem));
}

/* The LTE RF stays enabled until the last request is released */
ZTEST(modem_cellular_v2_lte_rf, test_requests_counted)
{
	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_no_line(K_MSEC(100));

	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_no_line(K_MSEC(100));
	zassert_ok(modem_cellular_lte_rf_release(modem));
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, true);

	zassert_equal(-EALREADY, modem_cellular_lte_rf_release(modem));
	expect_no_line(K_MSEC(100));
}

/* A request held while the modem boots is acted on once it is ready */
ZTEST(modem_cellular_v2_lte_rf, test_requested_before_ready)
{
	modem_restart(modem);
	zassert_ok(modem_cellular_lte_rf_request(modem));

	advance_to(modem, BOOT_AT_READY);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
}

/* Requests outlive the modem being powered down, and are applied again once ready */
ZTEST(modem_cellular_v2_lte_rf, test_reapplied_after_power_cycle)
{
	boot_to_ready();
	enable_rf();
	suspend_with_lte_rf_and_shutdown(modem);
	expect_no_line(K_MSEC(100));

	zassert_ok(modem_cellular_pm_action(modem, PM_DEVICE_ACTION_RESUME), "resume failed");
	advance_to(modem, BOOT_AT_READY);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
}

ZTEST(modem_cellular_v2_lte_rf, test_enable_retried)
{
	int64_t start;

	boot_to_ready();
	watch_enable_failures();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_apn_configured();
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD);

	start = k_uptime_get();
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS / 2));
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
	zassert_true(k_uptime_delta(&start) >= CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS,
		     "retried before the LTE RF retry interval");
	flush_driver_events();
	zassert_equal(0, k_msgq_num_used_get(&enable_failures));
}

ZTEST(modem_cellular_v2_lte_rf, test_apn_failure_reported_immediately)
{
	boot_to_ready();
	watch_enable_failures();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	answer(TEST_APN_CMD, false);

	expect_enable_failure(CELLULAR_LTE_RF_ENABLE_FAILURE_APN,
			      K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS / 2));
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS * 2));
	zassert_equal(0, k_msgq_num_used_get(&enable_failures));

	/* The failed request is still held. A fresh request can try a new APN. */
	zassert_equal(-EBUSY, cellular_set_apn(modem, "other"));
	zassert_ok(modem_cellular_lte_rf_release(modem));
	zassert_ok(cellular_set_apn(modem, "other"));
	zassert_ok(modem_cellular_lte_rf_request(modem));
	answer("AT+CGDCONT=1,\"IP\",\"other\"", true);
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
}

ZTEST(modem_cellular_v2_lte_rf, test_enable_failure_reported_after_retries)
{
	boot_to_ready();
	watch_enable_failures();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_apn_configured();

	for (int i = 0; i < CONFIG_MODEM_CELLULAR_LTE_RF_ENABLE_MAX_RETRIES; i++) {
		answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, false);
		flush_driver_events();
		zassert_equal(0, k_msgq_num_used_get(&enable_failures));
	}
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, false);
	expect_enable_failure(CELLULAR_LTE_RF_ENABLE_FAILURE_SCRIPT, K_SECONDS(1));
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS * 2));
	zassert_equal(0, k_msgq_num_used_get(&enable_failures));

	zassert_ok(modem_cellular_lte_rf_release(modem));
	enable_rf();
}

/*
 * After a failure, any new request tries again, even while another request is still held, as
 * the PPP device's request is while its interface is up.
 */
ZTEST(modem_cellular_v2_lte_rf, test_new_request_after_failure_retries)
{
	boot_to_ready();
	watch_enable_failures();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	answer(TEST_APN_CMD, false);
	expect_enable_failure(CELLULAR_LTE_RF_ENABLE_FAILURE_APN, K_SECONDS(1));

	zassert_ok(modem_cellular_lte_rf_request(modem));
	answer(TEST_APN_CMD, true);
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);

	/* A request joining an attempt in progress does not start another */
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_no_line(K_MSEC(100));

	for (int i = 0; i < 3; i++) {
		zassert_ok(modem_cellular_lte_rf_release(modem));
	}
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, true);
	zassert_equal(0, k_msgq_num_used_get(&enable_failures));
}

/* A failed enable is not retried once the request is released, the LTE RF being off */
ZTEST(modem_cellular_v2_lte_rf, test_enable_failure_released)
{
	boot_to_ready();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, false);

	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS * 2));
}

ZTEST(modem_cellular_v2_lte_rf, test_disable_retried)
{
	int64_t start;

	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD);

	start = k_uptime_get();
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS / 2));
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, true);
	zassert_true(k_uptime_delta(&start) >= CONFIG_MODEM_CELLULAR_LTE_RF_RETRY_MS,
		     "retried before the LTE RF retry interval");
}

/* Releasing while the enable script runs disables the LTE RF again once it completes */
ZTEST(modem_cellular_v2_lte_rf, test_released_during_enable)
{
	boot_to_ready();
	zassert_ok(modem_cellular_lte_rf_request(modem));
	expect_apn_configured();
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD);

	zassert_ok(modem_cellular_lte_rf_release(modem));
	ok(TEST_BACKEND_PIPE_DLCI1);
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, true);
	expect_no_line(K_MSEC(100));
}

/* Requesting while the disable script runs enables the LTE RF again once it completes */
ZTEST(modem_cellular_v2_lte_rf, test_requested_during_disable)
{
	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD);

	zassert_ok(modem_cellular_lte_rf_request(modem));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_apn_configured();
	answer(MODEM_CELLULAR_TEST_LTE_RF_ENABLE_CMD, true);
	expect_no_line(K_MSEC(100));
}

/* A suspend waits for the LTE RF disable, so that the modem detaches before powering down */
ZTEST(modem_cellular_v2_lte_rf, test_suspend_waits_for_disable)
{
	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD);

	start_suspend(modem);
	expect_no_line(K_MSEC(100));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	finish_suspend(modem);
}

/* Losing the AT command channel while a suspend waits for the LTE RF disable powers it down */
ZTEST(modem_cellular_v2_lte_rf, test_suspend_during_disable_channel_lost)
{
	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_release(modem));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD);

	start_suspend(modem);
	expect_no_line(K_MSEC(100));
	test_backend_pipe_disconnect(TEST_BACKEND_PIPE_DLCI1);
	finish_suspend(modem);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_RECOVERY_BACKOFF_MS * 2));
}

/* A suspend while waiting to retry a failed LTE RF disable tries it once more first */
ZTEST(modem_cellular_v2_lte_rf, test_suspend_during_disable_retry)
{
	boot_to_ready();
	enable_rf();
	zassert_ok(modem_cellular_lte_rf_release(modem));
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, false);
	flush_driver_events();

	/* The disable is tried once more, and the modem powered down whatever it answers */
	start_suspend(modem);
	answer(MODEM_CELLULAR_TEST_LTE_RF_DISABLE_CMD, false);
	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	finish_suspend(modem);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_PERIODIC_SCRIPT_MS * 2));
}

/*
 * Requests and releases faster than the driver handles them are signalled rather than
 * queued, so a burst of them cannot crowd out a suspend that follows.
 */
ZTEST(modem_cellular_v2_lte_rf, test_request_burst_then_suspend)
{
	boot_to_ready();

	for (int i = 0; i < 32; i++) {
		zassert_ok(modem_cellular_lte_rf_request(modem));
		zassert_ok(modem_cellular_lte_rf_release(modem));
	}
	suspend_and_shutdown(modem);
}

static void lte_rf_after(void *fixture)
{
	(void)cellular_set_callback(modem, 0, NULL, NULL);
	modem_test_after(fixture);
}

ZTEST_SUITE(modem_cellular_v2_lte_rf, NULL, modem_test_setup, modem_test_before_with_apn,
	    lte_rf_after, NULL);
