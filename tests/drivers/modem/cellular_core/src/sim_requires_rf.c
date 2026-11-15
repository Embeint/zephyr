/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_QUIRK_SIM_REQUIRES_RF switches the RF on while the SIM is queried during boot,
 * and configures the data context once the RF is at FULL and the SIM is ready again.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/cellular.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <modem_cellular_test.h>
#include <zephyr/ztest.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_MODEM_CELLULAR_SPLIT));

static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_sim_requires_rf));

static K_SEM_DEFINE(modem_ready, 0, K_SEM_MAX_LIMIT);

static void modem_ready_handler(const struct device *dev, enum cellular_event event,
				const void *payload, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(event);
	ARG_UNUSED(payload);
	ARG_UNUSED(user_data);

	k_sem_give(&modem_ready);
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

/* Boot through the DLCI setup, up to the RF being switched on for the SIM */
static void boot_to_sim_rf_on(void)
{
	advance_to(modem, BOOT_DLCI1_SETUP);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_FULL_CMD);
}

/* With the RF on, the reports are enabled and the SIM queried, up to the RF switched off */
static void query_sim(void)
{
	answer_reports();
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	respond_cpin("READY");
	answer(MODEM_CELLULAR_TEST_SIM_READY_CMD, true);
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_OFF_CMD);
}

static void boot_to_ready(void)
{
	modem_restart(modem);
	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	query_sim();
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(100));
}

/* The RF is on from before the reports are enabled until the SIM is done with */
ZTEST(modem_cellular_sim_requires_rf, test_boot)
{
	k_sem_reset(&modem_ready);
	zassert_ok(cellular_set_callback(modem, CELLULAR_EVENT_MODEM_READY, modem_ready_handler,
					 NULL));

	modem_restart(modem);
	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	query_sim();
	flush_driver_events();
	zassert_equal(0, k_sem_count_get(&modem_ready), "ready reported with the RF on");

	ok(TEST_BACKEND_PIPE_DLCI1);
	zassert_ok(k_sem_take(&modem_ready, K_SECONDS(1)), "ready not reported");
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(100));

	zassert_ok(cellular_set_callback(modem, 0, NULL, NULL));
}

/* A failure to switch the RF on leaves the SIM status to report the outcome */
ZTEST(modem_cellular_sim_requires_rf, test_rf_on_failure)
{
	modem_restart(modem);
	boot_to_sim_rf_on();
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	query_sim();
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(100));
}

/* A modem left with the RF on is recovered */
ZTEST(modem_cellular_sim_requires_rf, test_rf_off_failure_recovers)
{
	modem_restart(modem);
	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	query_sim();
	respond_error(TEST_BACKEND_PIPE_DLCI1);

	boot_to_sim_rf_on();
	zassert_equal(1, test_backend_cmux_disconnects());
	ok(TEST_BACKEND_PIPE_DLCI1);
	query_sim();
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
}

#define CME_SIM_NOT_INSERTED "+CME ERROR: 10\r"

/* The SIM is ready again once the RF is back at FULL */
static void sim_ready_again(void)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	respond_cpin("READY");
	expect_read(TEST_BACKEND_PIPE_DLCI1);
}

/* The data context is configured with the RF at FULL and the SIM ready, before each enable */
ZTEST(modem_cellular_sim_requires_rf, test_apn_at_full)
{
	boot_to_ready();
	zassert_ok(cellular_set_apn(modem, TEST_APN));

	for (int i = 0; i < 2; i++) {
		zassert_ok(modem_cellular_data_request(modem));
		answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
		sim_ready_again();
		answer(TEST_APN_CMD, true);
		expect_no_line(K_MSEC(100));

		zassert_ok(modem_cellular_data_release(modem));
		answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
		expect_no_line(K_MSEC(100));
	}
}

/* A SIM not inserted while it starts up is queried again, at boot and before the APN */
ZTEST(modem_cellular_sim_requires_rf, test_sim_starting)
{
	modem_restart(modem);
	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	answer_reports();
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, CME_SIM_NOT_INSERTED);
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	respond_cpin("READY");
	answer(MODEM_CELLULAR_TEST_SIM_READY_CMD, true);
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_no_line(K_MSEC(100));

	zassert_ok(cellular_set_apn(modem, TEST_APN));
	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, CME_SIM_NOT_INSERTED);
	sim_ready_again();
	answer(TEST_APN_CMD, true);
	expect_no_line(K_MSEC(100));
}

static K_SEM_DEFINE(sim_status_sem, 0, K_SEM_MAX_LIMIT);
static enum cellular_sim_status sim_status_reported;

static void sim_status_handler(const struct device *dev, enum cellular_event event,
			       const void *payload, void *user_data)
{
	const struct cellular_evt_sim_status *evt = payload;

	ARG_UNUSED(dev);
	ARG_UNUSED(event);
	ARG_UNUSED(user_data);

	sim_status_reported = evt->status;
	k_sem_give(&sim_status_sem);
}

/* A SIM still not inserted after the SIM timeout is reported as such */
ZTEST(modem_cellular_sim_requires_rf, test_sim_not_inserted)
{
	int64_t start;

	k_sem_reset(&sim_status_sem);
	zassert_ok(cellular_set_callback(modem, CELLULAR_EVENT_SIM_STATUS_CHANGED,
					 sim_status_handler, NULL));

	modem_restart(modem);
	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	answer_reports();
	start = k_uptime_get();
	do {
		expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
		test_backend_respond(TEST_BACKEND_PIPE_DLCI1, CME_SIM_NOT_INSERTED);
		expect_read(TEST_BACKEND_PIPE_DLCI1);
		zassert_true(k_uptime_get() - start < 2 * CONFIG_MODEM_CELLULAR_SIM_TIMEOUT_MS,
			     "SIM queried past the SIM timeout");
	} while (k_sem_take(&sim_status_sem, K_MSEC(400)) != 0);

	zassert_true(k_uptime_get() - start >= CONFIG_MODEM_CELLULAR_SIM_TIMEOUT_MS,
		     "SIM status reported before the SIM timeout");
	zassert_equal(CELLULAR_SIM_STATUS_NOT_INSERTED, sim_status_reported);
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	zassert_ok(cellular_set_callback(modem, 0, NULL, NULL));
}

/* A failed configuration is retried while the SIM finishes starting up */
ZTEST(modem_cellular_sim_requires_rf, test_apn_retried)
{
	boot_to_ready();
	zassert_ok(cellular_set_apn(modem, TEST_APN));
	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	sim_ready_again();
	answer(TEST_APN_CMD, false);
	answer(TEST_APN_CMD, true);
	expect_no_line(K_MSEC(100));
}

/* Configuration failing past the SIM timeout gives up on FULL */
ZTEST(modem_cellular_sim_requires_rf, test_apn_fails)
{
	boot_to_ready();
	zassert_ok(cellular_set_apn(modem, TEST_APN));
	zassert_ok(modem_cellular_data_request(modem));
	answer(MODEM_CELLULAR_TEST_RF_FULL_CMD, true);
	sim_ready_again();
	for (int i = 0; i < (CONFIG_MODEM_CELLULAR_SIM_TIMEOUT_MS / 250) + 1; i++) {
		answer(TEST_APN_CMD, false);
	}
	answer(MODEM_CELLULAR_TEST_RF_OFF_CMD, true);
	expect_no_line(K_MSEC(100));
}

/* With FULL requested by the time the SIM is done with, the RF is left on */
ZTEST(modem_cellular_sim_requires_rf, test_full_requested_at_boot)
{
	set_test_apn();
	modem_restart(modem);
	zassert_ok(modem_cellular_data_request(modem));

	boot_to_sim_rf_on();
	ok(TEST_BACKEND_PIPE_DLCI1);
	answer_reports();
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_CPIN_CMD);
	respond_cpin("READY");
	answer(MODEM_CELLULAR_TEST_SIM_READY_CMD, true);
	sim_ready_again();
	answer(TEST_APN_CMD, true);
	expect_no_line(K_MSEC(100));
}

ZTEST(modem_cellular_sim_requires_rf, test_suspend)
{
	modem_restart(modem);
	boot_to_sim_rf_on();
	suspend_and_shutdown(modem);
}

ZTEST_SUITE(modem_cellular_sim_requires_rf, NULL, modem_test_setup, modem_test_before,
	    modem_test_after, NULL);
