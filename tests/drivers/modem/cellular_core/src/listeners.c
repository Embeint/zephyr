/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * MODEM_CELLULAR_SPLIT reports its events to listeners after the application's callback, in the
 * order they were added, along with the events only listeners receive.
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

/* The application's callback, logged as listener 0 */
#define APP_ID 0

struct call {
	int id;
	uint32_t event;
	bool attached;
};

K_MSGQ_DEFINE(calls, sizeof(struct call), 16, 4);

static void log_call(int id, uint32_t event, const void *payload)
{
	struct call entry = {.id = id, .event = event};

	if (event == MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED) {
		entry.attached = ((const struct modem_cellular_evt_attach *)payload)->attached;
	}
	(void)k_msgq_put(&calls, &entry, K_NO_WAIT);
}

static void app_handler(const struct device *dev, enum cellular_event event, const void *payload,
			void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	log_call(APP_ID, event, payload);
}

static void listener_handler(const struct device *dev, uint32_t event, const void *payload,
			     void *user_data)
{
	ARG_UNUSED(dev);

	log_call(POINTER_TO_INT(user_data), event, payload);
}

static struct modem_cellular_listener *self_removing;

static void self_removing_handler(const struct device *dev, uint32_t event, const void *payload,
				  void *user_data)
{
	listener_handler(dev, event, payload, user_data);
	zassert_ok(modem_cellular_remove_listener(dev, self_removing));
}

static struct modem_cellular_listener listener1 = {
	.mask = CELLULAR_EVENT_RF_LEVEL_CHANGED,
	.fn = listener_handler,
	.user_data = INT_TO_POINTER(1),
};
static struct modem_cellular_listener listener2 = {
	.mask = CELLULAR_EVENT_REGISTRATION_STATUS_CHANGED,
	.fn = listener_handler,
	.user_data = INT_TO_POINTER(2),
};
static struct modem_cellular_listener listener3 = {
	.mask = CELLULAR_EVENT_RF_LEVEL_CHANGED,
	.fn = self_removing_handler,
	.user_data = INT_TO_POINTER(3),
};
static struct modem_cellular_listener attach_listener = {
	.mask = MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED,
	.fn = listener_handler,
	.user_data = INT_TO_POINTER(4),
};

static void expect_call(int id, uint32_t event)
{
	struct call entry;

	zassert_ok(k_msgq_get(&calls, &entry, K_NO_WAIT), "no call to %d", id);
	zassert_equal(id, entry.id, "call to %d, expected %d", entry.id, id);
	zassert_equal(event, entry.event, "event 0x%x, expected 0x%x", entry.event, event);
}

static void expect_attach(bool attached)
{
	struct call entry;

	flush_driver_events();
	zassert_ok(k_msgq_get(&calls, &entry, K_NO_WAIT), "no attachment change");
	zassert_equal(attach_listener.user_data, INT_TO_POINTER(entry.id));
	zassert_equal(MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED, entry.event);
	zassert_equal(attached, entry.attached);
}

static void expect_no_call(void)
{
	struct call entry;

	flush_driver_events();
	zassert_not_equal(0, k_msgq_get(&calls, &entry, K_NO_WAIT), "unexpected call to %d",
			  entry.id);
}

/* Report @p report on the AT command channel, and wait for the driver to read it */
static void report(const char *report)
{
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, report);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
}

ZTEST(modem_cellular_core_listeners, test_order_and_mask)
{
	zassert_ok(
		cellular_set_callback(modem, CELLULAR_EVENT_RF_LEVEL_CHANGED, app_handler, NULL));
	/* Init starts without listeners */
	modem_restart(modem);
	zassert_ok(modem_cellular_add_listener(modem, &listener1));
	zassert_ok(modem_cellular_add_listener(modem, &listener2));
	zassert_ok(modem_cellular_add_listener(modem, &listener3));
	zassert_equal(-EALREADY, modem_cellular_add_listener(modem, &listener1));
	self_removing = &listener3;

	advance_to(modem, BOOT_AT_READY);
	zassert_ok(modem_cellular_rf_request(modem, CELLULAR_RF_LEVEL_RX_ONLY));
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_RX_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);
	flush_driver_events();
	expect_call(APP_ID, CELLULAR_EVENT_RF_LEVEL_CHANGED);
	expect_call(1, CELLULAR_EVENT_RF_LEVEL_CHANGED);
	expect_call(3, CELLULAR_EVENT_RF_LEVEL_CHANGED);
	expect_no_call();

	/* The third listener removed itself when called */
	zassert_equal(-ENOENT, modem_cellular_remove_listener(modem, &listener3));
	zassert_ok(modem_cellular_remove_listener(modem, &listener1));
	zassert_equal(-ENOENT, modem_cellular_remove_listener(modem, &listener1));

	suspend_with_rf_and_shutdown(modem);
	flush_driver_events();
	expect_call(APP_ID, CELLULAR_EVENT_RF_LEVEL_CHANGED);
	expect_no_call();
	zassert_ok(modem_cellular_rf_release(modem, CELLULAR_RF_LEVEL_RX_ONLY));
}

/* An attachment change the registration status reported does not show reaches listeners */
ZTEST(modem_cellular_core_listeners, test_attach_changed)
{
	set_test_apn();
	zassert_ok(cellular_set_callback(modem, UINT32_MAX, app_handler, NULL));
	modem_restart(modem);
	zassert_ok(modem_cellular_add_listener(modem, &attach_listener));
	advance_to(modem, BOOT_AT_READY);
	zassert_ok(modem_cellular_data_request(modem));
	expect_apn_configured();
	expect_line(TEST_BACKEND_PIPE_DLCI1, MODEM_CELLULAR_TEST_RF_FULL_CMD);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_read(TEST_BACKEND_PIPE_DLCI1);

	/* Registered in the circuit-switched domain only */
	report("+CREG: 1\r");
	flush_driver_events();
	k_msgq_purge(&calls);

	/* The packet domain registration is left out of the status reported */
	report("+CGREG: 5\r");
	expect_attach(true);
	expect_no_call();

	report("+CGREG: 0\r");
	expect_attach(false);
	expect_no_call();
}

static void listeners_before(void *fixture)
{
	modem_test_before(fixture);
	k_msgq_purge(&calls);
}

static void listeners_after(void *fixture)
{
	(void)cellular_set_callback(modem, 0, NULL, NULL);
	(void)modem_cellular_remove_listener(modem, &listener1);
	(void)modem_cellular_remove_listener(modem, &listener2);
	(void)modem_cellular_remove_listener(modem, &listener3);
	(void)modem_cellular_remove_listener(modem, &attach_listener);
	modem_test_after(fixture);
}

ZTEST_SUITE(modem_cellular_core_listeners, NULL, modem_test_setup, listeners_before,
	    listeners_after, NULL);
