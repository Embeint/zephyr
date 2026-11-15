/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_SPLIT lets the devices built on a modem add unsolicited matches of their own to
 * its AT command channel, kept while the modem is suspended.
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

static uint32_t feature_data;
static atomic_t feature_reports;
static void *feature_user_data;
static char feature_arg[8];

static void on_feature(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	ARG_UNUSED(chat);

	feature_user_data = user_data;
	if (argc > 1) {
		strncpy(feature_arg, argv[1], sizeof(feature_arg) - 1);
	}
	atomic_inc(&feature_reports);
}

MODEM_CHAT_MATCHES_DEFINE(feature_matches, MODEM_CHAT_MATCH("%FEATURE: ", ",", on_feature));

static struct modem_chat_match_set feature_set = {
	.matches = feature_matches,
	.matches_size = ARRAY_SIZE(feature_matches),
	.user_data = &feature_data,
};

/* Report @p report on the AT command channel, and wait for the driver to read it */
static void report(const char *report)
{
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, report);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	flush_driver_events();
}

ZTEST(modem_cellular_core_unsol_matches, test_added_and_removed)
{
	/* Init starts without sets */
	modem_restart(modem);
	zassert_ok(modem_cellular_add_unsol_matches(modem, &feature_set));
	zassert_equal(-EALREADY, modem_cellular_add_unsol_matches(modem, &feature_set));
	advance_to(modem, BOOT_AT_READY);

	report("%FEATURE: 1,2\r");
	zassert_equal(1, atomic_get(&feature_reports));
	zassert_equal_ptr(&feature_data, feature_user_data);
	zassert_str_equal("1", feature_arg);

	/* Kept while suspended */
	suspend_and_shutdown(modem);
	zassert_ok(modem_cellular_pm_action(modem, PM_DEVICE_ACTION_RESUME));
	advance_to(modem, BOOT_AT_READY);
	report("%FEATURE: 3\r");
	zassert_equal(2, atomic_get(&feature_reports));
	zassert_str_equal("3", feature_arg);

	zassert_ok(modem_cellular_remove_unsol_matches(modem, &feature_set));
	zassert_equal(-ENOENT, modem_cellular_remove_unsol_matches(modem, &feature_set));
	report("%FEATURE: 4\r");
	zassert_equal(2, atomic_get(&feature_reports));
}

static int ready_add_ret;

static void on_ready(const struct device *dev, uint32_t event, const void *payload, void *user_data)
{
	ARG_UNUSED(event);
	ARG_UNUSED(payload);
	ARG_UNUSED(user_data);

	ready_add_ret = modem_cellular_add_unsol_matches(dev, &feature_set);
}

static struct modem_cellular_listener ready_listener = {
	.mask = CELLULAR_EVENT_MODEM_READY,
	.fn = on_ready,
};

/* Listeners run on the modem workqueue, where sets are added without waiting */
ZTEST(modem_cellular_core_unsol_matches, test_added_from_listener)
{
	modem_restart(modem);
	zassert_ok(modem_cellular_add_listener(modem, &ready_listener));
	ready_add_ret = -EINPROGRESS;
	advance_to(modem, BOOT_AT_READY);
	flush_driver_events();
	zassert_ok(ready_add_ret);

	report("%FEATURE: 5\r");
	zassert_equal(1, atomic_get(&feature_reports));
	zassert_equal_ptr(&feature_data, feature_user_data);
}

static void unsol_matches_before(void *fixture)
{
	modem_test_before(fixture);
	atomic_set(&feature_reports, 0);
	feature_user_data = NULL;
	memset(feature_arg, 0, sizeof(feature_arg));
}

static void unsol_matches_after(void *fixture)
{
	(void)modem_cellular_remove_listener(modem, &ready_listener);
	(void)modem_cellular_remove_unsol_matches(modem, &feature_set);
	modem_test_after(fixture);
}

ZTEST_SUITE(modem_cellular_core_unsol_matches, NULL, modem_test_setup, unsol_matches_before,
	    unsol_matches_after, NULL);
