/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Wi-Fi scanning of a Nordic nRF93M1 modem, a feature device of its cellular modem core.
 *
 * The network interface holds a runtime PM reference on the core while it is up, which powers
 * the modem up. Each scan runs AT%WIFISCAN on the modem's AT command channel, as a request to the
 * core. The modem scans with its cellular radio off, so no RF level is requested.
 */

#define DT_DRV_COMPAT nordic_nrf93m1_wifi

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/modem/modem_cellular_feature.h>
#include <zephyr/modem/chat.h>
#include <zephyr/net/conn_mgr/connectivity_wifi_mgmt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_offload.h>
#include <zephyr/net/offloaded_netdev.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/util.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(wifi_nrf93m1, CONFIG_WIFI_LOG_LEVEL);

/* Limits of the AT%WIFISCAN parameters */
#define SCAN_MAX_BSS_MIN       4
#define SCAN_MAX_BSS_MAX       40
#define SCAN_CHANNEL_TIME_MIN  100
#define SCAN_CHANNEL_TIME_MAX  280
#define SCAN_CHANNEL_MAX       14
/* Time the modem may take to answer beyond the scan time */
#define SCAN_RESPONSE_MARGIN_S 5

/* "AT%WIFISCAN=<time>,<round>,<maxbssidnum>,<scantimeout>,<priority>,<channelRecLen>,
 * <channelCount>" and up to 14 channels
 */
#define SCAN_CMD_SIZE (sizeof("AT%WIFISCAN=255000,3,40,255,1,280,14") + SCAN_CHANNEL_MAX * 3)

/* The interface takes no packets */
#define NRF93M1_WIFI_MTU 1500

/* "xx:xx:xx:xx:xx:xx" */
#define MAC_STR_LEN 17

BUILD_ASSERT(CONFIG_WIFI_NRF93M1_SCAN_TIME_MS >=
		     CONFIG_WIFI_NRF93M1_SCAN_ROUNDS * CONFIG_WIFI_NRF93M1_SCAN_ROUND_TIME_S * 1000,
	     "Scan time shorter than its rounds");

struct nrf93m1_wifi_config {
	const struct device *core;
};

struct nrf93m1_wifi_data {
	struct net_if *iface;
	struct modem_cellular_request req;
	struct modem_chat_script script;
	struct modem_chat_script_chat chat;
	char cmd[SCAN_CMD_SIZE];
	/* Set while a scan runs, from when it is started until its callback reports it done */
	atomic_t scanning;
	scan_result_cb_t cb;
	/* Results reported, and the number to stop at, 0 for no limit */
	uint16_t results;
	uint16_t max_results;
	/* SSIDs to report, all if none */
	char ssids[WIFI_MGMT_SCAN_SSID_FILT_MAX][WIFI_SSID_MAX_LEN + 1];
	uint8_t ssids_count;
};

/* Parse a number of @p str in [@p min, @p max] */
static int parse_int(const char *str, int32_t min, int32_t max, int32_t *value)
{
	char *end;
	long parsed = strtol(str, &end, 10);

	if ((end == str) || (*end != '\0') || (parsed < min) || (parsed > max)) {
		return -EBADMSG;
	}
	*value = (int32_t)parsed;
	return 0;
}

/* Cut the last comma separated field off @p line, returning it */
static char *cut_last_field(char *line)
{
	char *comma = strrchr(line, ',');

	if (comma == NULL) {
		return NULL;
	}
	*comma = '\0';
	return comma + 1;
}

/* Remove the quotes around @p str, if any */
static char *unquote(char *str)
{
	size_t len = strlen(str);

	if ((len >= 2) && (str[0] == '"') && (str[len - 1] == '"')) {
		str[len - 1] = '\0';
		return str + 1;
	}
	return str;
}

/*
 * Parse "(<ecn>,"<ssid>",<rssi>,"<mac>",<channel>)". The SSID can hold any character, so the
 * fields after it are cut off the end first, and it is what is left after the encryption type.
 */
static int parse_result(char *line, struct wifi_scan_result *res)
{
	size_t len;
	char *field;
	char *ssid;
	int32_t value;

	/* Documented with a space after the prefix, which the modem leaves out */
	while (*line == ' ') {
		line++;
	}
	len = strlen(line);
	if ((len < 2) || (line[0] != '(') || (line[len - 1] != ')')) {
		return -EBADMSG;
	}
	line[len - 1] = '\0';

	field = cut_last_field(line);
	if ((field == NULL) || (parse_int(field, 1, SCAN_CHANNEL_MAX, &value) < 0)) {
		return -EBADMSG;
	}
	res->channel = value;

	field = cut_last_field(line);
	if (field == NULL) {
		return -EBADMSG;
	}
	field = unquote(field);
	if ((strlen(field) != MAC_STR_LEN) ||
	    (net_bytes_from_str(res->mac, WIFI_MAC_ADDR_LEN, field) < 0)) {
		return -EBADMSG;
	}
	res->mac_length = WIFI_MAC_ADDR_LEN;

	field = cut_last_field(line);
	if ((field == NULL) || (parse_int(field, -128, 0, &value) < 0)) {
		return -EBADMSG;
	}
	res->rssi = value;

	ssid = strchr(line, ',');
	if (ssid == NULL) {
		return -EBADMSG;
	}
	ssid = unquote(ssid + 1);
	len = strlen(ssid);
	if (len > WIFI_SSID_MAX_LEN) {
		return -EBADMSG;
	}
	memcpy(res->ssid, ssid, len);
	res->ssid[len] = '\0';
	res->ssid_length = len;

	res->band = WIFI_FREQ_BAND_2_4_GHZ;
	/* The modem reports no encryption type, only "-" */
	res->security = WIFI_SECURITY_TYPE_UNKNOWN;
	res->mfp = WIFI_MFP_UNKNOWN;
	return 0;
}

static bool ssid_wanted(const struct nrf93m1_wifi_data *data, const struct wifi_scan_result *res)
{
	if (data->ssids_count == 0U) {
		return true;
	}

	for (uint8_t i = 0; i < data->ssids_count; i++) {
		if (strcmp(data->ssids[i], (const char *)res->ssid) == 0) {
			return true;
		}
	}
	return false;
}

static void on_wifiscan(struct modem_chat *chat, char **argv, uint16_t argc, void *user_data)
{
	struct nrf93m1_wifi_data *data = user_data;
	struct wifi_scan_result res = {0};

	ARG_UNUSED(chat);

	/* Results of a scan cancelled before the script was aborted are dropped */
	if ((data->cb == NULL) || (argc != 2)) {
		return;
	}

	if (parse_result(argv[1], &res) < 0) {
		LOG_WRN("Unparsed scan result");
		return;
	}

	if (!ssid_wanted(data, &res) ||
	    ((data->max_results != 0U) && (data->results >= data->max_results))) {
		return;
	}

	data->results++;
	data->cb(data->iface, 0, &res);
}

/* Results come before OK, the whole line after the prefix as one argument */
MODEM_CHAT_MATCHES_DEFINE(wifiscan_matches,
			  MODEM_CHAT_MATCH_INITIALIZER("%WIFISCAN:", "", on_wifiscan, false, true),
			  MODEM_CHAT_MATCH("OK", "", NULL));
MODEM_CHAT_MATCHES_DEFINE(wifiscan_abort_matches, MODEM_CHAT_MATCH("ERROR", "", NULL),
			  MODEM_CHAT_MATCH("+CME ERROR", "", NULL));

static void scan_done(const struct device *core, struct modem_cellular_request *req, int result)
{
	struct nrf93m1_wifi_data *data = CONTAINER_OF(req, struct nrf93m1_wifi_data, req);
	scan_result_cb_t cb = data->cb;

	if (result < 0) {
		LOG_WRN("Scan failed (%d)", result);
	}

	data->cb = NULL;
	/* A new scan can be started from the callback */
	atomic_clear(&data->scanning);
	cb(data->iface, result, NULL);
}

/* The command buffer holds the largest values allowed */
static void append(struct nrf93m1_wifi_data *data, size_t *len, int value)
{
	*len += snprintf(&data->cmd[*len], sizeof(data->cmd) - *len, ",%d", value);
}

/* Build the scan command and the result filters from @p params, which may be NULL */
static int build_scan(struct nrf93m1_wifi_data *data, const struct wifi_scan_params *params)
{
	uint8_t channels[SCAN_CHANNEL_MAX];
	uint8_t channels_count = 0U;
	uint16_t channel_time = 0U;
	uint16_t max_bss = 0U;
	size_t len;

	data->ssids_count = 0U;
	if (params != NULL) {
		if ((params->bands & ~BIT(WIFI_FREQ_BAND_2_4_GHZ)) != 0U) {
			LOG_ERR("Unsupported bands 0x%x", params->bands);
			return -ENOTSUP;
		}

		for (int i = 0;
		     (i < WIFI_MGMT_SCAN_CHAN_MAX_MANUAL) && (params->band_chan[i].channel != 0U);
		     i++) {
			const struct wifi_band_channel *band_chan = &params->band_chan[i];

			if ((band_chan->band != WIFI_FREQ_BAND_2_4_GHZ) ||
			    (band_chan->channel > SCAN_CHANNEL_MAX) ||
			    (channels_count == SCAN_CHANNEL_MAX)) {
				LOG_ERR("Unsupported channel %u", band_chan->channel);
				return -EINVAL;
			}
			channels[channels_count++] = band_chan->channel;
		}

		for (int i = 0; (i < WIFI_MGMT_SCAN_SSID_FILT_MAX) && (params->ssids[i] != NULL) &&
				(params->ssids[i][0] != '\0');
		     i++) {
			strncpy(data->ssids[i], params->ssids[i], WIFI_SSID_MAX_LEN);
			data->ssids[i][WIFI_SSID_MAX_LEN] = '\0';
			data->ssids_count++;
		}

		/* The modem scans each channel for one time, whether active or passive */
		channel_time = (params->dwell_time_active != 0U) ? params->dwell_time_active
								 : params->dwell_time_passive;
		max_bss = params->max_bss_cnt;
	}

	/* Results past the number asked for are dropped, the modem finding at least 4 */
	data->max_results = max_bss;
	if (data->ssids_count != 0U) {
		/* The modem stops at the number found, before the SSIDs filtered for */
		max_bss = SCAN_MAX_BSS_MAX;
	} else if (max_bss == 0U) {
		max_bss = CONFIG_WIFI_NRF93M1_SCAN_MAX_BSS_CNT;
	}

	len = snprintf(data->cmd, sizeof(data->cmd), "AT%%WIFISCAN=%d,%d,%d,%d,%d",
		       CONFIG_WIFI_NRF93M1_SCAN_TIME_MS, CONFIG_WIFI_NRF93M1_SCAN_ROUNDS,
		       CLAMP(max_bss, SCAN_MAX_BSS_MIN, SCAN_MAX_BSS_MAX),
		       CONFIG_WIFI_NRF93M1_SCAN_ROUND_TIME_S,
		       IS_ENABLED(CONFIG_WIFI_NRF93M1_SCAN_WIFI_PREFERRED));
	/* Each parameter is positional, the channel time coming before the channels */
	if ((channel_time != 0U) || (channels_count != 0U)) {
		if (channel_time == 0U) {
			channel_time = SCAN_CHANNEL_TIME_MAX;
		}
		append(data, &len,
		       CLAMP(channel_time, SCAN_CHANNEL_TIME_MIN, SCAN_CHANNEL_TIME_MAX));
	}
	if (channels_count != 0U) {
		append(data, &len, channels_count);
		for (uint8_t i = 0; i < channels_count; i++) {
			append(data, &len, channels[i]);
		}
	}

	LOG_DBG("%s", data->cmd);
	data->chat.request = (const uint8_t *)data->cmd;
	data->chat.request_size = len;
	return 0;
}

static int nrf93m1_wifi_scan(const struct device *dev, struct net_if *iface,
			     struct wifi_scan_params *params, scan_result_cb_t cb)
{
	const struct nrf93m1_wifi_config *config = dev->config;
	struct nrf93m1_wifi_data *data = dev->data;
	int ret;

	ARG_UNUSED(iface);

	if (!atomic_cas(&data->scanning, 0, 1)) {
		LOG_INF("Scan already in progress");
		return -EBUSY;
	}

	ret = build_scan(data, params);
	if (ret < 0) {
		goto out;
	}

	data->results = 0U;
	data->cb = cb;
	/* Runs once the modem resumed by the interface is ready */
	ret = modem_cellular_submit(config->core, &data->req);
	if (ret < 0) {
		LOG_ERR("Failed to start scan (%d)", ret);
		goto out;
	}
	return 0;

out:
	data->cb = NULL;
	atomic_clear(&data->scanning);
	return ret;
}

/* The interface only scans, so takes no sockets */
static int nrf93m1_wifi_offload_get(net_sa_family_t family, enum net_sock_type type,
				    enum net_ip_protocol ip_proto, struct net_context **context)
{
	ARG_UNUSED(family);
	ARG_UNUSED(type);
	ARG_UNUSED(ip_proto);
	ARG_UNUSED(context);

	return -ENOTSUP;
}

static struct net_offload nrf93m1_wifi_offload = {
	.get = nrf93m1_wifi_offload_get,
};

static void nrf93m1_wifi_iface_init(struct net_if *iface)
{
	struct nrf93m1_wifi_data *data = net_if_get_device(iface)->data;

	data->iface = iface;
	/* Offloaded interfaces are told apart by their offload */
	net_if_offload_set(iface, &nrf93m1_wifi_offload);
	/* Never connected */
	net_if_dormant_on(iface);
	/* Brought up by the application, as it powers the modem up */
	net_if_flag_set(iface, NET_IF_NO_AUTO_START);
}

/* The modem is powered while the interface is up */
static int nrf93m1_wifi_enable(const struct net_if *iface, bool state)
{
	const struct device *dev = net_if_get_device((struct net_if *)iface);
	const struct nrf93m1_wifi_config *config = dev->config;

	if (state) {
		return pm_device_runtime_get(config->core);
	}

	/* Not waited for, as a scan running holds the suspend back until it completes */
	return pm_device_runtime_put_async(config->core, K_NO_WAIT);
}

static enum offloaded_net_if_types nrf93m1_wifi_get_type(void)
{
	return L2_OFFLOADED_NET_IF_TYPE_WIFI;
}

static const struct wifi_mgmt_ops nrf93m1_wifi_mgmt_ops = {
	.scan = nrf93m1_wifi_scan,
};

static DEVICE_API(wifi_offload, nrf93m1_wifi_api) = {
	.wifi_iface.iface_api.init = nrf93m1_wifi_iface_init,
	.wifi_iface.enable = nrf93m1_wifi_enable,
	.wifi_iface.get_type = nrf93m1_wifi_get_type,
	.wifi_mgmt_api = &nrf93m1_wifi_mgmt_ops,
};

/* The core is initialized after the network stack, so is not used here */
static int nrf93m1_wifi_init(const struct device *dev)
{
	struct nrf93m1_wifi_data *data = dev->data;

	data->chat.response_matches = wifiscan_matches;
	data->chat.response_matches_size = ARRAY_SIZE(wifiscan_matches);
	data->script.name = dev->name;
	data->script.script_chats = &data->chat;
	data->script.script_chats_size = 1;
	data->script.abort_matches = wifiscan_abort_matches;
	data->script.abort_matches_size = ARRAY_SIZE(wifiscan_abort_matches);
	data->script.timeout = DIV_ROUND_UP(CONFIG_WIFI_NRF93M1_SCAN_TIME_MS, MSEC_PER_SEC) +
			       SCAN_RESPONSE_MARGIN_S;
	data->req.script = &data->script;
	data->req.user_data = data;
	data->req.done = scan_done;
	return 0;
}

#define NRF93M1_WIFI_DEFINE(inst)                                                                  \
	static const struct nrf93m1_wifi_config nrf93m1_wifi_config_##inst = {                     \
		.core = MODEM_CELLULAR_FEATURE_DT_INST_CORE(inst),                                 \
	};                                                                                         \
                                                                                                   \
	static struct nrf93m1_wifi_data nrf93m1_wifi_data_##inst;                                  \
                                                                                                   \
	/* Not the node's device, initialized after the core and so after the network stack */     \
	NET_DEVICE_OFFLOAD_INIT(nrf93m1_wifi_##inst, DEVICE_DT_NAME(DT_DRV_INST(inst)),            \
				nrf93m1_wifi_init, NULL, &nrf93m1_wifi_data_##inst,                \
				&nrf93m1_wifi_config_##inst, CONFIG_WIFI_INIT_PRIORITY,            \
				&nrf93m1_wifi_api, NRF93M1_WIFI_MTU);                              \
                                                                                                   \
	CONNECTIVITY_WIFI_MGMT_BIND(nrf93m1_wifi_##inst);

DT_INST_FOREACH_STATUS_OKAY(NRF93M1_WIFI_DEFINE)
