/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_SPLIT gives the feature devices built on a modem its state and the chat settings
 * of its vendor.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/drivers/modem/modem_cellular_feature.h>
#include <modem_cellular_test.h>
#include <zephyr/ztest.h>

#include <string.h>

BUILD_ASSERT(IS_ENABLED(CONFIG_MODEM_CELLULAR_SPLIT));

/* Without a periodic script, so that only the commands under test are sent */
static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));

BUILD_ASSERT(DT_SAME_NODE(DT_PARENT(DT_NODELABEL(modem_runtime_ppp)), DT_NODELABEL(modem_runtime)));

/* Ready from the ready report until suspended */
ZTEST(modem_cellular_core_feature, test_ready)
{
	modem_restart(modem);
	zassert_false(modem_cellular_is_ready(modem));
	advance_to(modem, BOOT_AT_READY);
	zassert_true(modem_cellular_is_ready(modem));

	suspend_and_shutdown(modem);
	zassert_false(modem_cellular_is_ready(modem));
}

/* Attached by the packet domain registration, not the circuit-switched one */
ZTEST(modem_cellular_core_feature, test_attached)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_FULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_FULL_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	zassert_false(modem_cellular_attached(modem));

	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, "+CREG: 1\r");
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	flush_driver_events();
	zassert_false(modem_cellular_attached(modem));

	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, "+CGREG: 1\r");
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	flush_driver_events();
	zassert_true(modem_cellular_attached(modem));
	zassert_equal(0, modem_cellular_failure_reason(modem));

	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_FULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_OFF_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	flush_driver_events();
	zassert_false(modem_cellular_attached(modem));
}

/* A feature's chat runs the vendor's scripts with the core's data */
ZTEST(modem_cellular_core_feature, test_chat_config)
{
	const struct modem_cellular_vendor_config_common *vendor =
		modem_cellular_vendor_common(modem);
	struct modem_chat_config config = {0};

	modem_cellular_chat_config_init(modem, &config);
	zassert_equal_ptr(modem->data, config.user_data);
	zassert_equal(strlen(vendor->chat_delimiter), config.delimiter_size);
	zassert_mem_equal(vendor->chat_delimiter, config.delimiter, config.delimiter_size);
	zassert_equal((vendor->chat_filter != NULL) ? strlen(vendor->chat_filter) : 0,
		      config.filter_size);
	zassert_is_null(config.receive_buf);
	zassert_is_null(config.unsol_matches);
}

ZTEST_SUITE(modem_cellular_core_feature, NULL, modem_test_setup, modem_test_before,
	    modem_test_after, NULL);
