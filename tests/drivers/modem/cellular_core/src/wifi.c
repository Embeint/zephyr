/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The nRF93M1 Wi-Fi feature device scans with AT%WIFISCAN as a request to its modem, reporting
 * the access points the modem finds, filtered by the scan parameters. Its network interface
 * holds a runtime PM reference on the modem while it is up.
 */

#include "test_helpers.h"

#include <zephyr/device.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi_mgmt.h>
#include <modem_cellular_test.h>
#include <zephyr/pm/device.h>
#include <zephyr/ztest.h>

#include <string.h>

static const struct device *const modem = DEVICE_DT_GET(DT_NODELABEL(modem_no_periodic));
static const struct device *const runtime_modem = DEVICE_DT_GET(DT_NODELABEL(modem_runtime));

#define SCAN_CMD_DEFAULT "AT%WIFISCAN=12000,1,10,5,0"

K_MSGQ_DEFINE(scan_results, sizeof(struct wifi_scan_result), 8, 4);
K_MSGQ_DEFINE(scan_done, sizeof(int), 2, 4);

/* The interface scanned on, of the modem without runtime PM unless a test changes it */
static struct net_if *scan_iface;
static struct net_if *modem_iface;
static struct net_if *runtime_iface;

static void on_scan(struct net_if *iface, int status, struct wifi_scan_result *entry)
{
	zassert_equal_ptr(scan_iface, iface);
	if (entry == NULL) {
		zassert_ok(k_msgq_put(&scan_done, &status, K_NO_WAIT));
	} else {
		zassert_ok(k_msgq_put(&scan_results, entry, K_NO_WAIT));
	}
}

static int scan(struct wifi_scan_params *params)
{
	const struct device *dev = net_if_get_device(scan_iface);
	const struct net_wifi_mgmt_offload *api = dev->api;

	return api->wifi_mgmt_api->scan(dev, scan_iface, params, on_scan);
}

static void expect_result(const char *ssid, int8_t rssi, const uint8_t mac[WIFI_MAC_ADDR_LEN],
			  uint8_t channel)
{
	struct wifi_scan_result res;

	zassert_ok(k_msgq_get(&scan_results, &res, K_SECONDS(1)), "no result");
	zassert_equal(strlen(ssid), res.ssid_length);
	zassert_str_equal(ssid, (const char *)res.ssid);
	zassert_equal(rssi, res.rssi);
	zassert_equal(WIFI_MAC_ADDR_LEN, res.mac_length);
	zassert_mem_equal(mac, res.mac, WIFI_MAC_ADDR_LEN);
	zassert_equal(channel, res.channel);
	zassert_equal(WIFI_FREQ_BAND_2_4_GHZ, res.band);
	zassert_equal(WIFI_SECURITY_TYPE_UNKNOWN, res.security);
}

static void expect_done(int status)
{
	int reported;

	zassert_ok(k_msgq_get(&scan_done, &reported, K_SECONDS(2)), "scan not done");
	zassert_equal(status, reported);
	zassert_equal(0, k_msgq_num_used_get(&scan_results), "results left");
}

static void respond(const char *line)
{
	test_backend_respond(TEST_BACKEND_PIPE_DLCI1, line);
}

static const uint8_t mac_1[] = {0x00, 0xBE, 0xD5, 0x20, 0xEA, 0x54};
static const uint8_t mac_2[] = {0x8E, 0x86, 0xDD, 0x3C, 0x28, 0x01};
static const uint8_t mac_3[] = {0xD2, 0x62, 0x79, 0xAC, 0x38, 0x2A};

static void boot_to_ready(void)
{
	modem_restart(modem);
	advance_to(modem, BOOT_AT_READY);
}

/* Every access point is reported, the SSID taken as is between its quotes */
ZTEST(modem_cellular_core_wifi, test_scan)
{
	boot_to_ready();
	zassert_ok(scan(NULL));
	zassert_equal(-EBUSY, scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	respond("%WIFISCAN:(-,\"WiFi-3C2800\",-28,\"00:BE:D5:20:EA:54\",11)\r");
	respond("%WIFISCAN:(-,\"\",-71,\"8E:86:DD:3C:28:01\",3)\r");
	respond("%WIFISCAN:(-,\"a,\"b)\",-1,\"D2:62:79:AC:38:2A\",14)\r");
	/* Without quotes, as documented */
	respond("%WIFISCAN: (-,,-90,\"D2:62:79:AC:38:2A\",1)\r");
	/* Dropped */
	respond("%WIFISCAN:(-,\"bad\",-28,\"00:BE:D5:20:EA\",11)\r");
	respond("%WIFISCAN:(-,\"bad\",-28,\"00:BE:D5:20:EA:54\",15)\r");
	ok(TEST_BACKEND_PIPE_DLCI1);

	expect_result("WiFi-3C2800", -28, mac_1, 11);
	expect_result("", -71, mac_2, 3);
	expect_result("a,\"b)", -1, mac_3, 14);
	expect_result("", -90, mac_3, 1);
	expect_done(0);
}

/* The modem finds at least 4 access points, the results past those asked for are dropped */
ZTEST(modem_cellular_core_wifi, test_params)
{
	struct wifi_scan_params params = {
		.bands = BIT(WIFI_FREQ_BAND_2_4_GHZ),
		.dwell_time_passive = 150,
		.max_bss_cnt = 1,
		.band_chan = {
			{.band = WIFI_FREQ_BAND_2_4_GHZ, .channel = 1},
			{.band = WIFI_FREQ_BAND_2_4_GHZ, .channel = 6},
			{.band = WIFI_FREQ_BAND_2_4_GHZ, .channel = 11},
		},
	};

	boot_to_ready();
	zassert_ok(scan(&params));
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT%WIFISCAN=12000,1,4,5,0,150,3,1,6,11");
	respond("%WIFISCAN:(-,\"one\",-28,\"00:BE:D5:20:EA:54\",1)\r");
	respond("%WIFISCAN:(-,\"two\",-29,\"8E:86:DD:3C:28:01\",6)\r");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_result("one", -28, mac_1, 1);
	expect_done(0);

	/* The channel time is kept to the modem's range, and given before the channels */
	params.dwell_time_passive = 0;
	params.dwell_time_active = 1000;
	params.max_bss_cnt = 50;
	params.band_chan[0].channel = 0;
	zassert_ok(scan(&params));
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT%WIFISCAN=12000,1,40,5,0,280");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(0);
}

/* The modem cannot filter SSIDs, so scans for as many access points as it can */
ZTEST(modem_cellular_core_wifi, test_ssid_filter)
{
	struct wifi_scan_params params = {
		.ssids = {"two"},
	};

	boot_to_ready();
	zassert_ok(scan(&params));
	expect_line(TEST_BACKEND_PIPE_DLCI1, "AT%WIFISCAN=12000,1,40,5,0");
	respond("%WIFISCAN:(-,\"one\",-28,\"00:BE:D5:20:EA:54\",1)\r");
	respond("%WIFISCAN:(-,\"two\",-29,\"8E:86:DD:3C:28:01\",6)\r");
	respond("%WIFISCAN:(-,\"two2\",-30,\"D2:62:79:AC:38:2A\",6)\r");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_result("two", -29, mac_2, 6);
	expect_done(0);
}

ZTEST(modem_cellular_core_wifi, test_unsupported_params)
{
	struct wifi_scan_params params = {
		.bands = BIT(WIFI_FREQ_BAND_2_4_GHZ) | BIT(WIFI_FREQ_BAND_5_GHZ),
	};

	boot_to_ready();
	zassert_equal(-ENOTSUP, scan(&params));

	params.bands = 0;
	params.band_chan[0].band = WIFI_FREQ_BAND_5_GHZ;
	params.band_chan[0].channel = 36;
	zassert_equal(-EINVAL, scan(&params));

	params.band_chan[0].band = WIFI_FREQ_BAND_2_4_GHZ;
	params.band_chan[0].channel = 15;
	zassert_equal(-EINVAL, scan(&params));

	/* Not left busy */
	zassert_ok(scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(0);
}

/* A failed scan is reported done with the error, and the next one can start */
ZTEST(modem_cellular_core_wifi, test_failed)
{
	boot_to_ready();
	zassert_ok(scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	respond("%WIFISCAN:(-,\"one\",-28,\"00:BE:D5:20:EA:54\",1)\r");
	respond_error(TEST_BACKEND_PIPE_DLCI1);
	expect_result("one", -28, mac_1, 1);
	expect_done(-EIO);

	/* Cancelled by the modem restarting */
	zassert_ok(scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	test_backend_pipe_disconnect(TEST_BACKEND_PIPE_DLCI1);
	expect_done(-ECANCELED);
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

/* Bring the interface of the modem with runtime PM up, and the modem with it */
static void runtime_up(void)
{
	scan_iface = runtime_iface;
	zassert_ok(net_if_up(runtime_iface));
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_ACTIVE, K_SECONDS(2)));
	advance_to(runtime_modem, BOOT_AT_READY);
}

/* Answer the modem's shutdown once the interface is taken down */
static void expect_powered_down(void)
{
	expect_line(TEST_BACKEND_PIPE_UART, MODEM_CELLULAR_TEST_SHUTDOWN_CMD);
	ok(TEST_BACKEND_PIPE_UART);
	expect_state(runtime_modem, TEST_BACKEND_STATE_OFF);
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_SUSPENDED, K_SECONDS(2)));
}

static void runtime_down(void)
{
	zassert_ok(net_if_down(runtime_iface));
	expect_powered_down();
}

/* The modem is powered while the interface is up, and only then scans */
ZTEST(modem_cellular_core_wifi, test_interface_powers_modem)
{
	scan_iface = runtime_iface;
	zassert_false(net_if_is_admin_up(runtime_iface));
	zassert_equal(-ENETDOWN, scan(NULL));
	expect_no_line(K_MSEC(100));
	zassert_equal(TEST_BACKEND_STATE_OFF, test_backend_state(runtime_modem));

	runtime_up();
	zassert_ok(scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	respond("%WIFISCAN:(-,\"one\",-28,\"00:BE:D5:20:EA:54\",1)\r");
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_result("one", -28, mac_1, 1);
	expect_done(0);

	/* Kept powered between scans */
	expect_no_line(K_MSEC(100));
	runtime_down();
}

/* Taking the interface down powers the modem down once the scan running completes */
ZTEST(modem_cellular_core_wifi, test_down_waits_for_scan)
{
	runtime_up();
	zassert_ok(scan(NULL));
	expect_line(TEST_BACKEND_PIPE_DLCI1, SCAN_CMD_DEFAULT);
	zassert_ok(net_if_down(runtime_iface));
	expect_no_line(K_MSEC(100));
	ok(TEST_BACKEND_PIPE_DLCI1);
	expect_done(0);
	expect_powered_down();
}

/* The interface of the Wi-Fi device named @p name */
static struct net_if *wifi_iface(const char *name)
{
	struct net_if *iface = NULL;

	STRUCT_SECTION_FOREACH(net_if, candidate) {
		if (strcmp(net_if_get_device(candidate)->name, name) == 0) {
			iface = candidate;
		}
	}
	zassert_not_null(iface, "no interface %s", name);
	zassert_true(net_if_is_wifi(iface));
	return iface;
}

static void *wifi_setup(void)
{
	modem_iface = wifi_iface(DEVICE_DT_NAME(DT_NODELABEL(modem_no_periodic_wifi)));
	runtime_iface = wifi_iface(DEVICE_DT_NAME(DT_NODELABEL(modem_runtime_wifi)));
	return modem_test_setup();
}

static void wifi_before(void *fixture)
{
	/* A failed test can leave the interface up */
	(void)net_if_down(runtime_iface);
	zassert_true(wait_for_pm_state(runtime_modem, PM_DEVICE_STATE_SUSPENDED, K_SECONDS(5)),
		     "modem left active");
	modem_test_before(fixture);
	modem_reset_state(runtime_modem);
	scan_iface = modem_iface;
	k_msgq_purge(&scan_results);
	k_msgq_purge(&scan_done);
}

ZTEST_SUITE(modem_cellular_core_wifi, NULL, wifi_setup, wifi_before, modem_test_after, NULL);
