/*
 * Copyright (c) 2025 Embeint Pty Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * GNSS receiver of a Telit LE910Cx modem, a feature device of its cellular modem core.
 *
 * While resumed, the device holds a runtime PM reference on the core, which powers the modem
 * up. Its commands run on the modem's AT command channel as requests to the core: GNSS is
 * switched on with AT$GPSP=1 once the modem is ready, and again each time the modem reports
 * itself ready after a restart, which switches GNSS off. The location is then polled with
 * AT$GPSACP at the fix rate, as the NMEA stream cannot be routed to a CMUX channel. Suspending
 * the device switches GNSS off with AT$GPSP=0 without waiting for it, the reference on the core
 * being released once the command completes. No RF level is requested, the modem scheduling
 * GNSS and the cellular radio itself.
 */

#define DT_DRV_COMPAT telit_le910cx_gnss

#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gnss.h>
#include <zephyr/drivers/gnss/gnss_publish.h>
#include <zephyr/drivers/modem/modem_cellular_feature.h>
#include <zephyr/modem/chat.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/atomic.h>

#include "gnss_nmea0183.h"
#include "gnss_parse.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(gnss_telit_le910cx, CONFIG_GNSS_LOG_LEVEL);

#define LE910CX_GNSS_FIX_INTERVAL_DEFAULT_MS 1000
/* Attempts at switching GNSS on each time the modem is ready */
#define LE910CX_GNSS_ENABLE_ATTEMPTS         2

/* Systems the receiver tracks, which it does not let be chosen */
#define LE910CX_GNSS_SYSTEMS                                                                       \
	(GNSS_SYSTEM_GPS | GNSS_SYSTEM_GLONASS | GNSS_SYSTEM_GALILEO | GNSS_SYSTEM_BEIDOU |        \
	 GNSS_SYSTEM_QZSS | GNSS_SYSTEM_SBAS)

/* $GPSACP: <UTC>,<lat>,<lon>,<hdop>,<alt>,<fix>,<cog>,<spkm>,<spkn>,<date>,<nsat_gps>,
 * <nsat_glonass>[,<ehpe>,<evpe>], the position errors depending on the firmware
 */
enum gpsacp_arg {
	GPSACP_UTC = 1,
	GPSACP_LATITUDE,
	GPSACP_LONGITUDE,
	GPSACP_HDOP,
	GPSACP_ALTITUDE,
	GPSACP_FIX,
	GPSACP_COG,
	GPSACP_SPEED_KMH,
	GPSACP_SPEED_KNOTS,
	GPSACP_DATE,
	GPSACP_NSAT_GPS,
	GPSACP_NSAT_GLONASS,
};

/* The arguments of a response without the position errors and an empty <nsat_glonass>, as the
 * chat module drops an empty trailing argument
 */
#define GPSACP_ARGC_MIN GPSACP_NSAT_GLONASS

struct le910cx_gnss_config {
	const struct device *core;
	bool active_antenna;
};

struct le910cx_gnss_data {
	const struct device *dev;
	struct modem_cellular_listener listener;
	struct modem_cellular_request enable_req;
	struct modem_cellular_request poll_req;
	struct modem_cellular_request disable_req;
	struct k_work_delayable poll_work;
	int64_t next_poll;
	uint32_t fix_interval_ms;
	/* UTC time of the last location reported, -1 for none */
	int32_t last_fix_time;
	/* Set while the device is resumed */
	atomic_t active;
	/* Set once GNSS is switched on, until the modem restarts */
	atomic_t gnss_on;
	uint8_t enable_attempts;
};

static bool le910cx_gnss_active_antenna(void *user_data)
{
	const struct device *dev = user_data;
	const struct le910cx_gnss_config *config = dev->config;

	return config->active_antenna;
}

static bool le910cx_gnss_passive_antenna(void *user_data)
{
	return !le910cx_gnss_active_antenna(user_data);
}

/* Parse a coordinate in NMEA 0183 form, followed by its direction instead of in a field of its
 * own, e.g. "15259.3141E" for 152 degrees 59.3141 minutes east
 */
static int le910cx_gnss_parse_coordinate(char *str, char positive, char negative, int64_t *ndeg)
{
	size_t len = strlen(str);
	char direction;
	int ret;

	if (len < 2) {
		return -EINVAL;
	}
	direction = str[len - 1];
	if ((direction != positive) && (direction != negative)) {
		return -EINVAL;
	}
	str[len - 1] = '\0';

	ret = gnss_nmea0183_ddmm_mmmm_to_ndeg(str, ndeg);
	if ((ret == 0) && (direction == negative)) {
		*ndeg = -*ndeg;
	}
	return ret;
}

static uint16_t le910cx_gnss_parse_satellites(const char *str)
{
	int32_t count;

	if ((gnss_parse_atoi(str, 10, &count) < 0) || (count < 0)) {
		return 0;
	}
	return (uint16_t)count;
}

/* Fill @p data from a $GPSACP response with a fix, returning false if it has none */
static bool le910cx_gnss_parse_fix(struct le910cx_gnss_data *dev_data, char **argv, uint16_t argc,
				   struct gnss_data *data)
{
	int32_t utc_time;
	int32_t fix;
	int64_t value;

	/* Empty until the receiver has the time */
	if (argv[GPSACP_UTC][0] == '\0') {
		return false;
	}
	/* hhmmss.sss, the fraction being left out */
	utc_time = strtol(argv[GPSACP_UTC], NULL, 10);

	/* The modem answers with the last fix until it has a new one */
	if (utc_time == dev_data->last_fix_time) {
		LOG_DBG("No new fix");
		return false;
	}

	if ((gnss_parse_atoi(argv[GPSACP_FIX], 10, &fix) < 0) || (fix < 2)) {
		return false;
	}

	if ((gnss_nmea0183_parse_hhmmss(argv[GPSACP_UTC], &data->utc) < 0) ||
	    (gnss_nmea0183_parse_ddmmyy(argv[GPSACP_DATE], &data->utc) < 0) ||
	    (le910cx_gnss_parse_coordinate(argv[GPSACP_LATITUDE], 'N', 'S',
					   &data->nav_data.latitude) < 0) ||
	    (le910cx_gnss_parse_coordinate(argv[GPSACP_LONGITUDE], 'E', 'W',
					   &data->nav_data.longitude) < 0)) {
		LOG_WRN("Unparsed fix");
		return false;
	}

	if (fix == 2) {
		data->info.fix_status = GNSS_FIX_STATUS_ESTIMATED_FIX;
		data->info.fix_quality = GNSS_FIX_QUALITY_ESTIMATED;
	} else {
		data->info.fix_status = GNSS_FIX_STATUS_GNSS_FIX;
		data->info.fix_quality = GNSS_FIX_QUALITY_GNSS_SPS;
		/* Only valid with a 3D fix */
		if (gnss_parse_dec_to_milli(argv[GPSACP_ALTITUDE], &value) == 0) {
			data->nav_data.altitude = (int32_t)value;
		}
	}

	if (gnss_nmea0183_knots_to_mms(argv[GPSACP_SPEED_KNOTS], &value) == 0) {
		data->nav_data.speed = (uint32_t)value;
	}
	/* The course over ground is left out, as "ddd.mm" is not a standard NMEA 0183 form */

	if (gnss_parse_dec_to_milli(argv[GPSACP_HDOP], &value) == 0) {
		data->info.hdop = (uint32_t)value;
	}

	data->info.satellites_cnt = le910cx_gnss_parse_satellites(argv[GPSACP_NSAT_GPS]);
	if (argc > GPSACP_NSAT_GLONASS) {
		data->info.satellites_cnt +=
			le910cx_gnss_parse_satellites(argv[GPSACP_NSAT_GLONASS]);
	}

	dev_data->last_fix_time = utc_time;
	return true;
}

static void le910cx_gnss_on_gpsacp(struct modem_chat *chat, char **argv, uint16_t argc,
				   void *user_data)
{
	const struct device *dev = user_data;
	struct le910cx_gnss_data *dev_data = dev->data;
	struct gnss_data data = {0};

	ARG_UNUSED(chat);

	/* A poll completing as the device is suspended reports nothing */
	if (!atomic_get(&dev_data->active)) {
		return;
	}

	if (argc < GPSACP_ARGC_MIN) {
		LOG_WRN("Unexpected $GPSACP format (%u parameters)", argc);
		return;
	}

	if (!le910cx_gnss_parse_fix(dev_data, argv, argc, &data)) {
		data = (struct gnss_data){0};
		data.info.fix_status = GNSS_FIX_STATUS_NO_FIX;
		data.info.fix_quality = GNSS_FIX_QUALITY_INVALID;
	}

	gnss_publish_data(dev, &data);
}

MODEM_CHAT_MATCH_DEFINE(ok_match, "OK", "", NULL);
MODEM_CHAT_MATCH_DEFINE(gpsacp_match, "$GPSACP: ", ",", le910cx_gnss_on_gpsacp);
MODEM_CHAT_MATCHES_DEFINE(abort_matches, MODEM_CHAT_MATCH("ERROR", "", NULL),
			  MODEM_CHAT_MATCH("+CME ERROR", "", NULL));

MODEM_CHAT_SCRIPT_CMDS_DEFINE(enable_script_cmds,
			      MODEM_CHAT_SCRIPT_CMD_RESP_COND("AT$GPSELNA=1", ok_match,
							      le910cx_gnss_active_antenna),
			      MODEM_CHAT_SCRIPT_CMD_RESP_COND("AT$GPSELNA=0", ok_match,
							      le910cx_gnss_passive_antenna),
			      MODEM_CHAT_SCRIPT_CMD_RESP("AT$GPSP=1", ok_match));
MODEM_CHAT_SCRIPT_DEFINE(enable_script, enable_script_cmds, abort_matches, NULL, 2);

MODEM_CHAT_SCRIPT_CMDS_DEFINE(poll_script_cmds,
			      MODEM_CHAT_SCRIPT_CMD_RESP("AT$GPSACP", gpsacp_match),
			      MODEM_CHAT_SCRIPT_CMD_RESP("", ok_match));
MODEM_CHAT_SCRIPT_DEFINE(poll_script, poll_script_cmds, abort_matches, NULL, 1);

MODEM_CHAT_SCRIPT_CMDS_DEFINE(disable_script_cmds,
			      MODEM_CHAT_SCRIPT_CMD_RESP("AT$GPSP=0", ok_match));
MODEM_CHAT_SCRIPT_DEFINE(disable_script, disable_script_cmds, abort_matches, NULL, 2);

static void le910cx_gnss_enable_done(const struct device *core, struct modem_cellular_request *req,
				     int result)
{
	struct le910cx_gnss_data *data = CONTAINER_OF(req, struct le910cx_gnss_data, enable_req);

	if (result == 0) {
		LOG_DBG("GNSS on");
		atomic_set(&data->gnss_on, 1);
		return;
	}

	/* Cancelled requests are submitted again once the modem is ready */
	if ((result != -ECANCELED) && atomic_get(&data->active)) {
		if (--data->enable_attempts > 0U) {
			LOG_DBG("Retrying GNSS on (%d)", result);
			(void)modem_cellular_submit(core, req);
			return;
		}
		LOG_ERR("Failed to switch GNSS on (%d)", result);
	}
}

static void le910cx_gnss_submit_enable(struct le910cx_gnss_data *data)
{
	const struct le910cx_gnss_config *config = data->dev->config;
	int ret;

	data->enable_attempts = LE910CX_GNSS_ENABLE_ATTEMPTS;
	ret = modem_cellular_submit(config->core, &data->enable_req);
	if ((ret < 0) && (ret != -EALREADY)) {
		LOG_ERR("Failed to submit GNSS on (%d)", ret);
	}
}

/* Run on the modem workqueue */
static void le910cx_gnss_on_modem_event(const struct device *core, uint32_t event,
					const void *payload, void *user_data)
{
	struct le910cx_gnss_data *data = user_data;

	ARG_UNUSED(core);
	ARG_UNUSED(event);
	ARG_UNUSED(payload);

	/* The modem was powered up or restarted, with GNSS off */
	atomic_clear(&data->gnss_on);
	if (atomic_get(&data->active)) {
		le910cx_gnss_submit_enable(data);
	}
}

static void le910cx_gnss_poll_done(const struct device *core, struct modem_cellular_request *req,
				   int result)
{
	ARG_UNUSED(core);
	ARG_UNUSED(req);

	if (result < 0) {
		LOG_DBG("Location poll failed (%d)", result);
	}
}

static void le910cx_gnss_poll(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct le910cx_gnss_data *data = CONTAINER_OF(dwork, struct le910cx_gnss_data, poll_work);
	const struct le910cx_gnss_config *config = data->dev->config;
	int ret;

	data->next_poll += data->fix_interval_ms;
	(void)k_work_schedule(&data->poll_work, K_TIMEOUT_ABS_MS(data->next_poll));

	/* Nothing to poll until GNSS is on */
	if (!atomic_get(&data->gnss_on) || !modem_cellular_is_ready(config->core)) {
		return;
	}

	ret = modem_cellular_submit(config->core, &data->poll_req);
	if (ret == -EALREADY) {
		LOG_DBG("Previous poll still pending");
	} else if (ret < 0) {
		LOG_DBG("Failed to submit poll (%d)", ret);
	}
}

/* Releases the reference on the core the suspend left to it */
static void le910cx_gnss_disable_done(const struct device *core, struct modem_cellular_request *req,
				      int result)
{
	ARG_UNUSED(req);

	/* Cancelled by the modem stopping being ready, which leaves GNSS off once it is again */
	if ((result < 0) && (result != -ECANCELED)) {
		LOG_WRN("Failed to switch GNSS off (%d)", result);
	}
	(void)pm_device_runtime_put_async(core, K_NO_WAIT);
}

static int le910cx_gnss_resume(const struct device *dev)
{
	const struct le910cx_gnss_config *config = dev->config;
	struct le910cx_gnss_data *data = dev->data;
	int ret;

	/* Added before the modem is resumed, so that its readiness is not missed */
	ret = modem_cellular_add_listener(config->core, &data->listener);
	if (ret < 0) {
		return ret;
	}

	ret = pm_device_runtime_get(config->core);
	if (ret < 0) {
		LOG_ERR("Failed to resume %s (%d)", config->core->name, ret);
		(void)modem_cellular_remove_listener(config->core, &data->listener);
		return ret;
	}

	data->last_fix_time = -1;
	atomic_clear(&data->gnss_on);
	atomic_set(&data->active, 1);
	/* Runs once the modem is ready, unless it already is */
	le910cx_gnss_submit_enable(data);

	data->next_poll = k_uptime_get() + data->fix_interval_ms;
	(void)k_work_schedule(&data->poll_work, K_TIMEOUT_ABS_MS(data->next_poll));
	return 0;
}

static int le910cx_gnss_suspend(const struct device *dev)
{
	const struct le910cx_gnss_config *config = dev->config;
	struct le910cx_gnss_data *data = dev->data;
	struct k_work_sync sync;

	atomic_clear(&data->active);
	(void)modem_cellular_remove_listener(config->core, &data->listener);
	(void)k_work_cancel_delayable_sync(&data->poll_work, &sync);
	(void)modem_cellular_cancel(config->core, &data->enable_req);
	(void)modem_cellular_cancel(config->core, &data->poll_req);
	atomic_clear(&data->gnss_on);

	/* A modem that is not ready has GNSS off once it is. Otherwise the reference on the
	 * core is held until GNSS is switched off, unless a previous suspend's command, which
	 * holds its own reference, is still pending.
	 */
	if (modem_cellular_is_ready(config->core) &&
	    (modem_cellular_submit(config->core, &data->disable_req) == 0)) {
		return 0;
	}

	/* Not waited for, as the core suspend blocks until the modem is powered down */
	return pm_device_runtime_put_async(config->core, K_NO_WAIT);
}

static int le910cx_gnss_pm_action(const struct device *dev, enum pm_device_action action)
{
	switch (action) {
	case PM_DEVICE_ACTION_RESUME:
		return le910cx_gnss_resume(dev);
	case PM_DEVICE_ACTION_SUSPEND:
		return le910cx_gnss_suspend(dev);
	default:
		return -ENOTSUP;
	}
}

static int le910cx_gnss_set_fix_rate(const struct device *dev, uint32_t fix_interval_ms)
{
	struct le910cx_gnss_data *data = dev->data;

	if (fix_interval_ms == 0U) {
		return -EINVAL;
	}

	/* Applies from the next poll */
	data->fix_interval_ms = fix_interval_ms;
	return 0;
}

static int le910cx_gnss_get_fix_rate(const struct device *dev, uint32_t *fix_interval_ms)
{
	struct le910cx_gnss_data *data = dev->data;

	*fix_interval_ms = data->fix_interval_ms;
	return 0;
}

static int le910cx_gnss_get_systems(const struct device *dev, gnss_systems_t *systems)
{
	ARG_UNUSED(dev);

	*systems = LE910CX_GNSS_SYSTEMS;
	return 0;
}

static DEVICE_API(gnss, le910cx_gnss_api) = {
	.set_fix_rate = le910cx_gnss_set_fix_rate,
	.get_fix_rate = le910cx_gnss_get_fix_rate,
	.get_enabled_systems = le910cx_gnss_get_systems,
	.get_supported_systems = le910cx_gnss_get_systems,
};

static void le910cx_gnss_request_init(struct modem_cellular_request *req,
				      const struct modem_chat_script *script,
				      const struct device *dev, modem_cellular_request_cb_t done)
{
	req->script = script;
	/* The run checks and matches of the scripts take the device */
	req->user_data = (void *)dev;
	req->done = done;
}

/* Initialized after the core, which devicetree orders before its child nodes */
static int le910cx_gnss_init(const struct device *dev)
{
	struct le910cx_gnss_data *data = dev->data;

	data->dev = dev;
	data->fix_interval_ms = LE910CX_GNSS_FIX_INTERVAL_DEFAULT_MS;
	data->last_fix_time = -1;
	data->listener.mask = CELLULAR_EVENT_MODEM_READY;
	data->listener.fn = le910cx_gnss_on_modem_event;
	data->listener.user_data = data;
	le910cx_gnss_request_init(&data->enable_req, &enable_script, dev, le910cx_gnss_enable_done);
	le910cx_gnss_request_init(&data->poll_req, &poll_script, dev, le910cx_gnss_poll_done);
	le910cx_gnss_request_init(&data->disable_req, &disable_script, dev,
				  le910cx_gnss_disable_done);
	k_work_init_delayable(&data->poll_work, le910cx_gnss_poll);

	return pm_device_driver_init(dev, le910cx_gnss_pm_action);
}

#define LE910CX_GNSS_DEFINE(inst)                                                                  \
	static const struct le910cx_gnss_config le910cx_gnss_config_##inst = {                     \
		.core = MODEM_CELLULAR_FEATURE_DT_INST_CORE(inst),                                 \
		.active_antenna = DT_INST_PROP(inst, active_antenna),                              \
	};                                                                                         \
                                                                                                   \
	static struct le910cx_gnss_data le910cx_gnss_data_##inst;                                  \
                                                                                                   \
	PM_DEVICE_DT_INST_DEFINE(inst, le910cx_gnss_pm_action);                                    \
	DEVICE_DT_INST_DEFINE(inst, le910cx_gnss_init, PM_DEVICE_DT_INST_GET(inst),                \
			      &le910cx_gnss_data_##inst, &le910cx_gnss_config_##inst, POST_KERNEL, \
			      CONFIG_MODEM_CELLULAR_INIT_PRIORITY, &le910cx_gnss_api);

DT_INST_FOREACH_STATUS_OKAY(LE910CX_GNSS_DEFINE)
