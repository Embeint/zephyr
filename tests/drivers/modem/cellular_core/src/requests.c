/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_SPLIT runs the scripts feature devices submit as requests on its AT command
 * channel, one at a time once ready and after its own scripts, and cancels them when it stops
 * being ready.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/cellular.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/drivers/modem/modem_cellular_feature.h>
#include <modem_cellular_test.h>
#include <zephyr/ztest.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_MODEM_CELLULAR_SPLIT));

/* Without a periodic script, so that only the commands under test are sent */
static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));

#define FEATURE_CMD   "AT%FEATURE"
#define FEATURE_2_CMD "AT%FEATURE2"

struct completion {
	struct modem_cellular_request *req;
	int result;
};

K_MSGQ_DEFINE(completions, sizeof(struct completion), 8, 4);

static uint32_t feature_data;
static void *feature_user_data;
static char feature_arg[8];

static void on_feature(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	ARG_UNUSED(chat);

	feature_user_data = user_data;
	if (argc > 1) {
		strncpy(feature_arg, argv[1], sizeof(feature_arg) - 1);
	}
}

MODEM_CHAT_MATCH_DEFINE(feature_ok_match, "OK", "", NULL);
/* The report is followed by OK */
MODEM_CHAT_MATCHES_DEFINE(feature_resp_matches,
			  MODEM_CHAT_MATCH_INITIALIZER("%FEATURE: ", ",", on_feature, false, true),
			  MODEM_CHAT_MATCH("OK", "", NULL));
MODEM_CHAT_MATCHES_DEFINE(feature_abort_matches, MODEM_CHAT_MATCH("ERROR", "", NULL));

MODEM_CHAT_SCRIPT_CMDS_DEFINE(feature_chats,
			      MODEM_CHAT_SCRIPT_CMD_RESP_MULT(FEATURE_CMD, feature_resp_matches));
MODEM_CHAT_SCRIPT_CMDS_DEFINE(feature_2_chats,
			      MODEM_CHAT_SCRIPT_CMD_RESP(FEATURE_2_CMD, feature_ok_match));

/* The script's callback is replaced by the core's */
static void unused_callback(struct modem_chat *chat, enum modem_chat_script_result result,
			    const struct modem_chat_script_completion_info *info, void *user_data)
{
	ARG_UNUSED(chat);
	ARG_UNUSED(result);
	ARG_UNUSED(info);
	ARG_UNUSED(user_data);

	ztest_test_fail();
}

MODEM_CHAT_SCRIPT_DEFINE(feature_script, feature_chats, feature_abort_matches, unused_callback, 1);
MODEM_CHAT_SCRIPT_DEFINE(feature_2_script, feature_2_chats, feature_abort_matches, NULL, 1);

static void on_done(const struct device *dev, struct modem_cellular_request *req, int result)
{
	const struct completion done = {
		.req = req,
		.result = result,
	};

	zassert_equal_ptr(modem, dev);
	zassert_ok(k_msgq_put(&completions, &done, K_NO_WAIT));
}

static struct modem_cellular_request req = {
	.script = &feature_script,
	.user_data = &feature_data,
	.done = on_done,
};

static struct modem_cellular_request req_2 = {
	.script = &feature_2_script,
	.done = on_done,
};

static void expect_done(struct modem_cellular_request *expected, int result)
{
	struct completion done;

	zassert_ok(k_msgq_get(&completions, &done, K_SECONDS(2)), "request not completed");
	zassert_equal_ptr(expected, done.req);
	zassert_equal(result, done.result);
}

static void expect_not_done(void)
{
	flush_driver_events();
	zassert_equal(0, k_msgq_num_used_get(&completions), "request completed");
}

static void boot_to_ready(void)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
}

/* The script runs with the request's user data, its result reported to the request */
ZTEST(modem_cellular_core_requests, test_run)
{
	boot_to_ready();
	zassert_ok(modem_cellular_submit(modem, &req));
	zassert_equal(-EALREADY, modem_cellular_submit(modem, &req));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, "%FEATURE: 7,1\r");
	zassert_equal(-EALREADY, modem_cellular_submit(modem, &req));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, 0);
	zassert_equal_ptr(&feature_data, feature_user_data);
	zassert_str_equal("7", feature_arg);

	/* Can be run again once completed, a failure not recovering the modem */
	zassert_ok(modem_cellular_submit(modem, &req));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, -EIO);

	zassert_ok(modem_cellular_submit(modem, &req_2));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_2_CMD);
	expect_done(&req_2, -ETIMEDOUT);
	expect_no_line(K_MSEC(100));
	zassert_true(modem_cellular_is_ready(modem));
}

/* Submitted while booting, run once ready */
ZTEST(modem_cellular_core_requests, test_waits_for_ready)
{
	modem_restart(modem);
	zassert_ok(modem_cellular_submit(modem, &req));
	advance_to(modem, BOOT_AT_READY);
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, 0);
}

/* Requests run in order, after an RF level change and before the next one */
ZTEST(modem_cellular_core_requests, test_order)
{
	boot_to_ready();
	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_FULL));
	zassert_ok(modem_cellular_submit(modem, &req));
	zassert_ok(modem_cellular_submit(modem, &req_2));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_FULL_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);

	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_FULL));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, 0);

	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_OFF_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_2_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req_2, 0);
}

/* Withdrawn before running, not once running */
ZTEST(modem_cellular_core_requests, test_cancel)
{
	boot_to_ready();
	zassert_equal(-EALREADY, modem_cellular_cancel(modem, &req));
	zassert_ok(modem_cellular_submit(modem, &req));
	zassert_ok(modem_cellular_submit(modem, &req_2));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	zassert_equal(-EBUSY, modem_cellular_cancel(modem, &req));
	zassert_ok(modem_cellular_cancel(modem, &req_2));
	zassert_equal(-EALREADY, modem_cellular_cancel(modem, &req_2));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, 0);
	expect_no_line(K_MSEC(100));
	expect_not_done();
	zassert_equal(-EALREADY, modem_cellular_cancel(modem, &req));
}

/* A suspend lets the running request complete, and cancels those waiting */
ZTEST(modem_cellular_core_requests, test_cancelled_by_suspend)
{
	boot_to_ready();
	zassert_ok(modem_cellular_submit(modem, &req));
	zassert_ok(modem_cellular_submit(modem, &req_2));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	start_suspend(modem);
	expect_suspend_pending();
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, 0);
	expect_done(&req_2, -ECANCELED);
	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	finish_suspend(modem);

	zassert_equal(-ENETDOWN, modem_cellular_submit(modem, &req));
	expect_not_done();
}

/* A restart cancels the running request, and the script is aborted */
ZTEST(modem_cellular_core_requests, test_cancelled_by_recovery)
{
	boot_to_ready();
	zassert_ok(modem_cellular_submit(modem, &req));
	expect_line(TEST_BACKEND_PIPE_DLCI1, FEATURE_CMD);
	test_backend_pipe_disconnect(TEST_BACKEND_PIPE_DLCI1);
	expect_done(&req, -ECANCELED);
	expect_not_done();
}

static void requests_before(void *fixture)
{
	modem_test_before(fixture);
	k_msgq_purge(&completions);
	feature_user_data = NULL;
	feature_arg[0] = '\0';
}

ZTEST_SUITE(modem_cellular_core_requests, NULL, modem_test_setup, requests_before, modem_test_after,
	    NULL);
