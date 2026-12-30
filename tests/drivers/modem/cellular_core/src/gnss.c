/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The Telit LE910Cx GNSS feature device switches GNSS on with AT$GPSP=1 as a request to its
 * modem while resumed, again each time the modem is ready, polls the location with AT$GPSACP at
 * the fix rate, and switches GNSS off with AT$GPSP=0 when suspended. It holds a runtime PM
 * reference on the modem while resumed, until GNSS is switched off.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <modem_cellular_test.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/ztest.h>

static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));
static const struct device *const gnss = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic_gnss));
static const struct device *const runtime_modem = DEVICE_DT_GET(DT_NODELABEL(modem_runtime));
static const struct device *const runtime_gnss = DEVICE_DT_GET(DT_NODELABEL(modem_runtime_gnss));

/* Long enough that no poll comes unless a test asks for one */
#define FIX_INTERVAL_IDLE_MS 10000
#define FIX_INTERVAL_POLL_MS 200

/* 33 deg 52.2 min S, 151 deg 12.6 min E, 58.3 m, at 12:35:19 on 23 March 2026. The
 * coordinates are converted to within a nanodegree, as a minute is not a whole number of
 * picodegrees.
 */
#define GPSACP_FIX                                                                                 \
	"$GPSACP: 123519.000,3352.2000S,15112.6000E,0.9,58.3,3,0.0,0.0,0.0,230326,04,03\r"

struct published {
	const struct device *dev;
	struct gnss_data data;
};

K_MSGQ_DEFINE(published_data, sizeof(struct published), 4, 4);

static void on_gnss_data(const struct device *dev, const struct gnss_data *data)
{
	struct published entry = {.dev = dev, .data = *data};

	zassert_ok(k_msgq_put(&published_data, &entry, K_NO_WAIT));
}

GNSS_DATA_CALLBACK_DEFINE(NULL, on_gnss_data);

static struct gnss_data expect_published(const struct device *dev)
{
	struct published entry;

	zassert_ok(k_msgq_get(&published_data, &entry, K_SECONDS(1)), "nothing published");
	zassert_equal_ptr(dev, entry.dev);
	return entry.data;
}

static void expect_no_fix(const struct device *dev)
{
	struct gnss_data data = expect_published(dev);

	zassert_equal(GNSS_FIX_STATUS_NO_FIX, data.info.fix_status);
	zassert_equal(GNSS_FIX_QUALITY_INVALID, data.info.fix_quality);
}

static void respond(const char *line)
{
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, line);
}

static void expect_enable(bool active_antenna)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, active_antenna ? "AT$GPSELNA=1" : "AT$GPSELNA=0");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSP=1");
	ok(TEST_BACKEND_PIPE_DLCI1);
}

/* Answer the next location poll with @p response */
static void answer_poll(const char *response)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSACP");
	respond(response);
	ok(TEST_BACKEND_PIPE_DLCI1);
}

static void expect_disable(void)
{
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSP=0");
	ok(TEST_BACKEND_PIPE_DLCI1);
}

/* Resume the GNSS of the modem without runtime PM, once the modem is ready */
static void gnss_up(uint32_t fix_interval_ms)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
	zassert_ok(gnss_set_fix_rate(gnss, fix_interval_ms));
	zassert_ok(pm_device_runtime_get(gnss));
	expect_enable(false);
}

static bool wait_for_pm_state(const struct device *dev, enum pm_device_state state,
			      k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);
	enum pm_device_state current;

	do {
		if ((pm_device_state_get(dev, &current) == 0) && (current == state)) {
			return true;
		}
		k_msleep(1);
	} while (!sys_timepoint_expired(end));

	return false;
}

/* A fix is polled for at the fix rate and published */
ZTEST(modem_cellular_core_gnss, test_poll_fix)
{
	struct gnss_data data;
	uint32_t interval;

	gnss_up(FIX_INTERVAL_POLL_MS);
	zassert_ok(gnss_get_fix_rate(gnss, &interval));
	zassert_equal(FIX_INTERVAL_POLL_MS, interval);

	answer_poll(GPSACP_FIX);
	data = expect_published(gnss);
	zassert_equal(GNSS_FIX_STATUS_GNSS_FIX, data.info.fix_status);
	zassert_equal(GNSS_FIX_QUALITY_GNSS_SPS, data.info.fix_quality);
	zassert_within(data.nav_data.latitude, -33870000000LL, 1, "%lld", data.nav_data.latitude);
	zassert_within(data.nav_data.longitude, 151210000000LL, 1, "%lld", data.nav_data.longitude);
	zassert_equal(58300, data.nav_data.altitude);
	zassert_equal(0, data.nav_data.speed);
	zassert_equal(900, data.info.hdop);
	zassert_equal(7, data.info.satellites_cnt);
	zassert_equal(12, data.utc.hour);
	zassert_equal(35, data.utc.minute);
	zassert_equal(19000, data.utc.millisecond);
	zassert_equal(23, data.utc.month_day);
	zassert_equal(3, data.utc.month);
	zassert_equal(26, data.utc.century_year);

	/* A 2D fix, west and north, has no altitude */
	answer_poll("$GPSACP: 123520.000,3352.2000N,15112.6000W,1.5,58.3,2,0.0,0.0,0.0,"
		    "230326,03,00\r");
	data = expect_published(gnss);
	zassert_equal(GNSS_FIX_STATUS_ESTIMATED_FIX, data.info.fix_status);
	zassert_equal(GNSS_FIX_QUALITY_ESTIMATED, data.info.fix_quality);
	zassert_within(data.nav_data.latitude, 33870000000LL, 1, "%lld", data.nav_data.latitude);
	zassert_within(data.nav_data.longitude, -151210000000LL, 1, "%lld",
		       data.nav_data.longitude);
	zassert_equal(0, data.nav_data.altitude);
	zassert_equal(3, data.info.satellites_cnt);

	/* An empty GLONASS satellite count, a trailing argument the chat module drops */
	answer_poll("$GPSACP: 123521.000,3352.2000S,15112.6000E,0.9,58.3,3,0.0,0.0,0.0,"
		    "230326,05,\r");
	data = expect_published(gnss);
	zassert_equal(GNSS_FIX_STATUS_GNSS_FIX, data.info.fix_status);
	zassert_equal(5, data.info.satellites_cnt);

	/* Firmware with the estimated position errors */
	answer_poll("$GPSACP: 123522.000,3352.2000S,15112.6000E,0.9,58.3,3,0.0,0.0,0.0,"
		    "230326,05,02,3.50,6.20\r");
	data = expect_published(gnss);
	zassert_equal(GNSS_FIX_STATUS_GNSS_FIX, data.info.fix_status);
	zassert_within(data.nav_data.latitude, -33870000000LL, 1, "%lld", data.nav_data.latitude);
	zassert_equal(7, data.info.satellites_cnt);

	zassert_ok(pm_device_runtime_put(gnss));
	expect_disable();
	/* No more polls */
	expect_no_line(K_MSEC(2 * FIX_INTERVAL_POLL_MS));
}

/* Responses without a new fix are published as no fix, malformed ones not at all */
ZTEST(modem_cellular_core_gnss, test_no_fix)
{
	gnss_up(FIX_INTERVAL_POLL_MS);

	/* Before the receiver has the time */
	answer_poll("$GPSACP: ,,,,,1,,,,,00,00\r");
	expect_no_fix(gnss);

	/* Empty to the end, as the LE910C1-AP M0F.280013 answers, or with the position errors */
	answer_poll("$GPSACP: ,,,,,1,,,,,,\r");
	expect_no_fix(gnss);
	answer_poll("$GPSACP: ,,,,,1,,,,,,,,\r");
	expect_no_fix(gnss);

	/* The time, but no fix yet */
	answer_poll("$GPSACP: 123519.000,,,,,1,,,,230326,00,00\r");
	expect_no_fix(gnss);

	answer_poll(GPSACP_FIX);
	zassert_equal(GNSS_FIX_STATUS_GNSS_FIX, expect_published(gnss).info.fix_status);

	/* The same fix again, which the modem answers with until it has a new one */
	answer_poll(GPSACP_FIX);
	expect_no_fix(gnss);

	/* Unparsable coordinates */
	answer_poll("$GPSACP: 123521.000,3352.2000X,15112.6000E,0.9,58.3,3,0.0,0.0,0.0,"
		    "230326,04,03\r");
	expect_no_fix(gnss);

	/* Missing fields */
	answer_poll("$GPSACP: 123522.000,3352.2000S\r");
	zassert_equal(-EAGAIN, k_msgq_get(&published_data, &(struct published){0}, K_MSEC(50)));

	zassert_ok(pm_device_runtime_put(gnss));
	expect_disable();
}

/* GNSS is switched on again once the modem is ready after it was powered down */
ZTEST(modem_cellular_core_gnss, test_reenabled_after_power_cycle)
{
	gnss_up(FIX_INTERVAL_POLL_MS);
	answer_poll(GPSACP_FIX);
	(void)expect_published(gnss);

	suspend_and_shutdown(modem);
	/* Not polled while the modem is down */
	expect_no_line(K_MSEC(2 * FIX_INTERVAL_POLL_MS));

	zassert_ok(modem_cellular_pm_action(modem, PM_DEVICE_ACTION_RESUME));
	advance_to(modem, BOOT_AT_READY);
	expect_enable(false);
	answer_poll(GPSACP_FIX);
	/* The same fix, the last one being remembered while resumed */
	expect_no_fix(gnss);

	zassert_ok(pm_device_runtime_put(gnss));
	expect_disable();
}

/* Switching GNSS on is tried twice, and polling waits for it */
ZTEST(modem_cellular_core_gnss, test_enable_retried)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
	zassert_ok(gnss_set_fix_rate(gnss, FIX_INTERVAL_POLL_MS));
	zassert_ok(pm_device_runtime_get(gnss));

	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSELNA=0");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSP=1");
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSELNA=0");
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	/* Given up on, so nothing is polled */
	expect_no_line(K_MSEC(2 * FIX_INTERVAL_POLL_MS));

	zassert_ok(pm_device_runtime_put(gnss));
	expect_disable();
}

/* Suspended before the modem is ready, nothing is sent */
ZTEST(modem_cellular_core_gnss, test_suspend_before_ready)
{
	modem_restart(modem);
	zassert_ok(pm_device_runtime_get(gnss));
	zassert_ok(pm_device_runtime_put(gnss));
	advance_to(modem, BOOT_AT_READY);
	expect_no_line(K_MSEC(100));
}

/* The modem is powered while the GNSS is resumed, and until GNSS is switched off */
ZTEST(modem_cellular_core_gnss, test_powers_modem)
{
	zassert_equal(TEST_BACKEND_STATE_OFF, test_backend_state(runtime_modem));
	zassert_ok(pm_device_runtime_get(runtime_gnss));
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_ACTIVE, K_SECONDS(2)));
	advance_to(runtime_modem, BOOT_AT_READY);
	expect_enable(true);

	zassert_ok(pm_device_runtime_put(runtime_gnss));
	/* Still powered until GNSS is off */
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT$GPSP=0");
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_ACTIVE, K_NO_WAIT));
	ok(TEST_BACKEND_PIPE_DLCI1);

	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	expect_state(runtime_modem, TEST_BACKEND_STATE_OFF);
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_SUSPENDED, K_SECONDS(2)));
}

ZTEST(modem_cellular_core_gnss, test_fix_rate)
{
	uint32_t interval;

	zassert_equal(-EINVAL, gnss_set_fix_rate(gnss, 0));
	zassert_ok(gnss_set_fix_rate(gnss, 5000));
	zassert_ok(gnss_get_fix_rate(gnss, &interval));
	zassert_equal(5000, interval);
}

static void gnss_before(void *fixture)
{
	/* A failed test can leave a GNSS device resumed */
	while (pm_device_runtime_usage(gnss) > 0) {
		(void)pm_device_runtime_put(gnss);
	}
	while (pm_device_runtime_usage(runtime_gnss) > 0) {
		(void)pm_device_runtime_put(runtime_gnss);
	}
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_SUSPENDED, K_SECONDS(5)),
		     "modem left active");
	modem_test_before(fixture);
	modem_reset_state(runtime_modem);
	zassert_ok(gnss_set_fix_rate(gnss, FIX_INTERVAL_IDLE_MS));
	zassert_ok(gnss_set_fix_rate(runtime_gnss, FIX_INTERVAL_IDLE_MS));
	k_msgq_purge(&published_data);
}

ZTEST_SUITE(modem_cellular_core_gnss, NULL, modem_test_setup, gnss_before, modem_test_after, NULL);
