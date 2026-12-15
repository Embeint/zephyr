/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/cellular.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <modem_cellular_test.h>
#include <zephyr/modem/chat.h>
#include <zephyr/ztest.h>

#define BOARD_INIT_CMD_1 "AT+BOARDINIT=1"
#define BOARD_INIT_CMD_2 "AT+BOARDINIT=2"
#define BOARD_INIT_DELAY_MS 200

static const struct device *const modem_board_init =
	DEVICE_DT_GET(DT_NODELABEL(modem_board_init));

MODEM_CHAT_MATCH_DEFINE(board_init_ok_match, "OK", "", NULL);
MODEM_CHAT_MATCHES_DEFINE(board_init_abort_matches, MODEM_CHAT_MATCH("ERROR", "", NULL));
MODEM_CHAT_SCRIPT_CMDS_DEFINE(board_init_cmds,
			      MODEM_CHAT_SCRIPT_CMD_RESP(BOARD_INIT_CMD_1, board_init_ok_match),
			      MODEM_CHAT_SCRIPT_CMD_RESP(BOARD_INIT_CMD_2, board_init_ok_match));
/* The driver replaces the callback with its own */
MODEM_CHAT_SCRIPT_DEFINE(board_init_script, board_init_cmds, board_init_abort_matches, NULL, 1);

MODEM_CELLULAR_BOARD_INIT_DEFINE(DT_NODELABEL(modem_board_init), &board_init_script);

/* Boot until the board init script is about to start, after the DLCI setup and SIM check */
static void boot_to_board_init(void)
{
	modem_restart(modem_board_init);
	advance_to(modem_board_init, BOOT_AT_READY);
}

/* Answer the whole board init script */
static void run_board_init(void)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_2);
	ok(TEST_BACKEND_PIPE_DLCI1);
}

/* With the script done, the driver moves on to the APN */
static void expect_apn(void)
{
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(100));
	zassert_ok(cellular_set_apn(modem_board_init, TEST_APN));
	zassert_ok(modem_cellular_lte_rf_request(modem_board_init));
	expect_line(TEST_BACKEND_PIPE_DLCI1, TEST_APN_CMD);
}

/* The script runs on DLCI1 once the SIM is checked, before the APN is configured */
ZTEST(modem_cellular_board_init, test_runs_before_apn)
{
	boot_to_board_init();
	run_board_init();
	expect_apn();
}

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

/* The modem is only reported ready once the script has run */
ZTEST(modem_cellular_board_init, test_ready_after_script)
{
	k_sem_reset(&modem_ready);
	zassert_ok(cellular_set_callback(modem_board_init, CELLULAR_EVENT_MODEM_READY,
					 modem_ready_handler, NULL));

	boot_to_board_init();
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_2);
	zassert_equal(0, k_sem_count_get(&modem_ready), "ready reported during the script");

	ok(TEST_BACKEND_PIPE_DLCI1);
	zassert_ok(k_sem_take(&modem_ready, K_SECONDS(1)), "ready not reported");

	zassert_ok(cellular_set_callback(modem_board_init, 0, NULL, NULL));
}

/* A failed script is run again from the start after the board-init delay. */
ZTEST(modem_cellular_board_init, test_retried)
{
	int64_t start;
	int64_t elapsed;

	boot_to_board_init();
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_2);

	start = k_uptime_get();
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_no_line(K_MSEC(BOARD_INIT_DELAY_MS / 2));
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	elapsed = k_uptime_delta(&start);
	zassert_true(elapsed >= BOARD_INIT_DELAY_MS, "retried before the board-init delay");
	zassert_true(elapsed < CONFIG_MODEM_CELLULAR_PERIODIC_SCRIPT_MS,
		     "retry waited for the periodic interval");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_2);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_apn();
}

static atomic_t modem_failed;

static void modem_failed_handler(const struct device *dev, enum cellular_event event,
				 const void *payload, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(event);
	ARG_UNUSED(payload);
	ARG_UNUSED(user_data);

	atomic_inc(&modem_failed);
}

static void fail_board_init(void)
{
	for (int i = 0; i < MAX(1, CONFIG_MODEM_CELLULAR_MAX_SCRIPT_FAILURES); i++) {
		expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
		respond_error(TEST_BACKEND_PIPE_DLCI1);
	}
}

ZTEST(modem_cellular_board_init, test_failures_recover)
{
	boot_to_board_init();
	fail_board_init();

	advance_to(modem_board_init, BOOT_AT_READY);
	zassert_equal(1, test_backend_cmux_disconnects());
	run_board_init();
	expect_apn();
}

/* A persistent board-init failure uses the full recovery budget before shutting down. */
ZTEST(modem_cellular_board_init, test_failures_shut_down)
{
	boot_to_board_init();
	atomic_clear(&modem_failed);
	zassert_ok(cellular_set_callback(modem_board_init, CELLULAR_EVENT_MODEM_FAILED,
					 modem_failed_handler, NULL));

	for (int i = 0; i < CONFIG_MODEM_CELLULAR_MAX_RECOVERIES; i++) {
		fail_board_init();
		advance_to(modem_board_init, BOOT_AT_READY);
		zassert_equal(0, atomic_get(&modem_failed), "failure reported during recovery");
	}
	fail_board_init();

	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	expect_state(modem_board_init, TEST_BACKEND_STATE_OFF);
	expect_no_line(K_MSEC(CONFIG_MODEM_CELLULAR_PERIODIC_SCRIPT_MS * 2));
	zassert_equal(CONFIG_MODEM_CELLULAR_MAX_RECOVERIES + 1, test_backend_cmux_disconnects());
	zassert_equal(1, atomic_get(&modem_failed), "modem failure not reported");
	zassert_ok(cellular_set_callback(modem_board_init, 0, NULL, NULL));
}

/* Failures before a suspend do not count against the script after the resume */
ZTEST(modem_cellular_board_init, test_failures_forgotten_on_resume)
{
	boot_to_board_init();
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	suspend_and_shutdown(modem_board_init);

	zassert_ok(modem_cellular_pm_action(modem_board_init, PM_DEVICE_ACTION_RESUME));
	advance_to(modem_board_init, BOOT_AT_READY);
	for (int i = 0; i < CONFIG_MODEM_CELLULAR_MAX_SCRIPT_FAILURES - 1; i++) {
		expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
		respond_error(TEST_BACKEND_PIPE_DLCI1);
	}
	run_board_init();
	expect_apn();
}

ZTEST(modem_cellular_board_init, test_suspend)
{
	boot_to_board_init();
	expect_line(TEST_BACKEND_PIPE_DLCI1, BOARD_INIT_CMD_1);
	suspend_and_shutdown(modem_board_init);
}

ZTEST_SUITE(modem_cellular_board_init, NULL, modem_test_setup, modem_test_before,
	    modem_test_after, NULL);
