/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file modem_cellular_core.h
 * @brief State Machine Framework based cellular modem driver implementation.
 *
 * Included by modem_cellular.h when @kconfig{CONFIG_MODEM_CELLULAR_SPLIT} is enabled.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_CORE_H_
#define ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_CORE_H_

#ifndef ZEPHYR_INCLUDE_DRIVERS_CELLULAR_INTERNAL_H_
#error "Include <zephyr/drivers/modem/modem_cellular.h> instead"
#endif

#include <zephyr/smf.h>
#include <zephyr/sys/slist.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @addtogroup modem_cellular_backend
 * @{
 */

/** @cond INTERNAL_HIDDEN */

struct modem_cellular_request;

/* Runtime data of an instance, see the documentation of the legacy implementation */
struct modem_cellular_data {
	/* UART backend */
	struct modem_pipe *uart_pipe;
	struct modem_backend_uart uart_backend;
	uint8_t uart_backend_receive_buf[CONFIG_MODEM_CELLULAR_UART_BUFFER_SIZES];
	uint8_t uart_backend_transmit_buf[CONFIG_MODEM_CELLULAR_UART_BUFFER_SIZES];
	uint32_t original_baudrate;

	/* CMUX, with the AT command channel on DLCI 1 and the PPP channel on DLCI 2 */
	struct modem_cmux cmux;
	uint8_t cmux_receive_buf[MODEM_CMUX_WORK_BUFFER_SIZE];
	uint8_t cmux_transmit_buf[MODEM_CMUX_WORK_BUFFER_SIZE];
	struct modem_cmux_dlci dlci1;
	struct modem_cmux_dlci dlci2;
	struct modem_pipe *dlci1_pipe;
	struct modem_pipe *dlci2_pipe;
	/* Pipe the shutdown script runs on, NULL while there is none */
	struct modem_pipe *cmd_pipe;
	uint8_t dlci1_receive_buf[MODEM_CMUX_WORK_BUFFER_SIZE];
	uint8_t dlci2_receive_buf[MODEM_CMUX_WORK_BUFFER_SIZE];

	/* Modem chat */
	struct modem_chat chat;
	uint8_t chat_receive_buf[CONFIG_MODEM_CELLULAR_CHAT_BUFFER_SIZE];
	uint8_t *chat_argv[32];
	uint8_t recovery_count;
	uint8_t board_init_failures;
	struct modem_chat_script board_init_script;
	struct modem_chat_script user_pipe_setup_script;

	/* Status */
	enum cellular_registration_status registration_status_gsm;
	enum cellular_registration_status registration_status_gprs;
	enum cellular_registration_status registration_status_lte;
	enum cellular_registration_status registration_status_5g;
	/* The data context is active per +CGEV, which may stand in for registration */
	bool pdn_active;
	enum cellular_access_technology access_tech;
	uint8_t rssi;
	uint8_t rsrp;
	uint8_t rsrq;
	struct cellular_evt_network_status network_status;
	bool network_status_valid;
	uint8_t imei[MODEM_CELLULAR_DATA_IMEI_LEN];
	uint8_t sn[MODEM_CELLULAR_DATA_SN_LEN];
	uint8_t model_id[MODEM_CELLULAR_DATA_MODEL_ID_LEN];
	uint8_t imsi[MODEM_CELLULAR_DATA_IMSI_LEN];
	uint8_t iccid[MODEM_CELLULAR_DATA_ICCID_LEN];
	uint8_t manufacturer[MODEM_CELLULAR_DATA_MANUFACTURER_LEN];
	uint8_t fw_version[MODEM_CELLULAR_DATA_FW_VERSION_LEN];

	/* State machine, and the event it is running for */
	struct smf_ctx smf;
	uint8_t smf_event;
	/* Chat script the current state started, NULL until it starts one */
	const struct modem_chat_script *script_running;
	/* Result latched by the modem workqueue until its script-done signal is handled */
	bool script_succeeded;
	const struct device *dev;
	struct k_work_delayable timeout_work;
	/* Moved on by every start of the timer and every transition, so that a timeout that
	 * expired before either can be told apart from the current one
	 */
	uint32_t timer_gen;

	/* Number of requests held for each RF level, none for CELLULAR_RF_LEVEL_OFF */
	atomic_t rf_refs[CELLULAR_RF_LEVEL_COUNT];
	/* Number of data context requests held, each also counted as a FULL request */
	atomic_t data_refs;
	/* Bit-mask of the RF levels that failed to switch on, left off until requested again.
	 * Written under api_lock.
	 */
	uint8_t rf_failed;
	/* RF level the modem was last switched to */
	enum cellular_rf_level rf_level;
	/* RF level being switched to */
	enum cellular_rf_level rf_target;
	uint8_t rf_retries_left;
	/* Set once the data context is configured, until the RF leaves FULL */
	bool data_context_ready;

	/* Periodic script, run while ready for commands */
	struct k_work_delayable periodic_work;
	uint8_t script_failure_counter;
	atomic_t periodic_paused;
	/* Set when a run was skipped while paused, which then runs on resume */
	bool periodic_skipped;
	/* Set when a run became due while an RF level change ran, which then runs after it */
	bool periodic_pending;

	/* Requests submitted and not yet run, and the one running. Written under request_lock. */
	sys_slist_t requests;
	struct modem_cellular_request *request;
	struct k_spinlock request_lock;
	/* Copy of the running request's script, which completes it */
	struct modem_chat_script request_script;
	int request_result;

	/* Whether any report setup command or SIM query has received a response */
	bool at_response_seen;
	/* AT+CEREG=3 was rejected, AT+CEREG=2 is sent in its place */
	bool cereg_fallback;
	/* SIM status from the last AT+CPIN? query, when it gave one */
	enum cellular_sim_status sim_status;
	bool sim_status_known;
	/* When the SIM wait gives up */
	k_timepoint_t sim_deadline;
	/* Waiting for the SIM before configuring the APN, with the SIM_REQUIRES_RF quirk */
	bool apn_sim_wait;
	/* The RF was left at FULL after the SIM, with the SIM_REQUIRES_RF quirk */
	bool sim_rf_kept;
	/*
	 * The RF is being or has been switched off, so registration and data context activation
	 * reports are stale, sent before the switch and read since
	 */
	bool rf_switched_off;

	/* Data context APN, configured before the RF reaches FULL for a data request */
	uint8_t apn[MODEM_CELLULAR_DATA_APN_LEN];
	/* An APN has been set, which may be empty to use the default APN of the subscription */
	bool apn_set;
	struct modem_chat_script_chat apn_chats[MODEM_CELLULAR_MAX_APN_CMDS];
	struct modem_chat_script apn_script;
	char apn_buf[MODEM_CELLULAR_MAX_APN_CMDS][MODEM_CELLULAR_APN_BUF_SIZE];
	/* Set when the APN changes, until the data context is configured with it */
	atomic_t apn_changed;

	/* Power management */
	struct k_sem suspended_sem;

	/* Event dispatcher, for the events in the queue and the level signals pending */
	struct k_work event_dispatch_work;
	struct k_msgq event_queue;
	uint8_t event_buf[8];
	atomic_t signals;
	/* Whether the device is to be resumed, as last requested */
	atomic_t pm_resume;
	/* Set while ready for commands, with the pipelinks connected */
	atomic_t ready;

	struct k_mutex api_lock;
	struct modem_cellular_event_cb cb;
	/* Listeners, called after cb. The lock is held while they are called. */
	sys_slist_t listeners;
	struct k_mutex listener_lock;

	/* Set when the power-on pulse was skipped because the status GPIO reported the modem
	 * already powered, the init script then confirms it responds.
	 */
	bool power_on_skipped;
	/* Set after a power-on pulse completes or the modem responds during boot. */
	bool boot_power_confirmed;
	/* Index of the running script of the init sequence */
	uint8_t init_script_index;
	/* Init script result while waiting for the UART to close */
	bool init_script_succeeded;
	/* Whether the UART has closed after the baudrate change, which is then waited out */
	bool baudrate_bus_closed;
	/* Set when suspension during the init script leaves the powered modem at the new
	 * baudrate, which a resume must retain until the modem is power-cycled.
	 */
	bool baudrate_kept;
	/* Set when a suspend waits for the current step to settle */
	bool suspend_pending;
	/* Set when the CMUX connect attempt has failed, a suspend is then acted on at once */
	bool cmux_connect_failed;
	/* Set once the UART has opened for the CMUX connect attempt */
	bool cmux_bus_opened;
	/* Set while recovery turns a running modem off with the power key, before turning it
	 * back on.
	 */
	bool power_cycle;
	/* Uptime at which the wait for the modem to power off stops polling the status GPIO */
	int64_t power_off_deadline;
	/* Reason reported with CELLULAR_EVENT_MODEM_FAILED, 0 until the modem fails and again
	 * once it is resumed.
	 */
	int failure_reason;

#if defined(CONFIG_MODEM_CELLULAR_STATS)
	/* Exposed with cellular_get_stats() */
	struct cellular_stats stats;
	/* Uptime at which the registration was lost at FULL, 0 outside an outage */
	uint32_t stats_outage_start_ms;
#endif
};

struct modem_cellular_config {
	const struct device *uart;
	const struct modem_cellular_vendor_config *vendor;
	struct gpio_dt_spec power_gpio;
	struct gpio_dt_spec reset_gpio;
	struct gpio_dt_spec wake_gpio;
	struct gpio_dt_spec ring_gpio;
	struct gpio_dt_spec dtr_gpio;
	struct gpio_dt_spec status_gpio;
	bool autostarts;
	bool hold_reset_on_suspend;
	bool reset_on_resume;
	bool reset_on_recovery;
	bool cmux_enable_runtime_power_save;
	bool cmux_close_pipe_on_power_save;
	bool cmux_no_powersave_handshake;
	bool use_default_pdp_context;
	bool use_default_apn;
	k_timeout_t cmux_idle_timeout;
	struct modem_cellular_user_pipe *user_pipes;
	uint8_t user_pipes_size;
	struct modem_pipelink *ppp_pipelink;
};

/* The PPP device is defined from the modem's zephyr,cellular-modem-ppp child node */
#define Z_MODEM_CELLULAR_PPP_DEFINE(inst, _init_iface, _mtu, _buf_size)

#define Z_MODEM_CELLULAR_DEFINE_INSTANCE(inst, vendor_config)                                      \
	MODEM_PIPELINK_DT_INST_DEFINE(inst, MODEM_CELLULAR_PIPELINK_PPP);                          \
	static const struct modem_cellular_config MODEM_CELLULAR_INST_NAME(config, inst) = {       \
		Z_MODEM_CELLULAR_CONFIG_INIT(inst, vendor_config)                                  \
		.ppp_pipelink = MODEM_PIPELINK_DT_INST_GET(inst, MODEM_CELLULAR_PIPELINK_PPP),     \
	};                                                                                         \
	Z_MODEM_CELLULAR_DEVICE_DEFINE(inst);

/** @endcond */

/**
 * @brief Name of the pipelink to the PPP channel of a modem.
 *
 * The pipelink carries CMUX DLCI 2. It is connected once the CMUX is up and the AT command
 * channel on DLCI 1, which is kept by the driver, is set up, and disconnected along with the
 * CMUX. User pipes are connected and disconnected at the same time. Pass it as the name to
 * @ref MODEM_PIPELINK_DT_DECLARE and @ref MODEM_PIPELINK_DT_GET along with the modem's
 * devicetree node.
 */
#define MODEM_CELLULAR_PIPELINK_PPP ppp_pipe

/** @} */

/**
 * @addtogroup cellular_interface
 * @{
 */

/**
 * @brief Request the cellular radio of a cellular modem to be switched to at least a level.
 *
 * Requests are counted per level, and the modem is switched to the highest level with a request
 * held. A modem without a script for @ref CELLULAR_RF_LEVEL_RX_ONLY switches to
 * @ref CELLULAR_RF_LEVEL_FULL in its place. Requests are acted on once the modem is ready for
 * commands, which it reaches with the cellular radio off, and kept across the modem being
 * restarted by recovery. Each request holds a runtime PM reference on the modem, which powers it
 * up, and keeps it from being suspended until the request is released.
 *
 * Holding a request does not mean the level is reached: the modem reports the level it has
 * switched to with @ref CELLULAR_EVENT_RF_LEVEL_CHANGED, and modem_cellular_rf_level() reads it.
 *
 * If switching up to a level fails after the retries configured, the modem emits
 * @ref CELLULAR_EVENT_RF_FAILED, and switches to the highest level requested below it. Requests
 * remain held, and the modem does not try the level again until a new request is made for it,
 * which need not follow releasing every request held, or until it is restarted.
 *
 * Cellular event callbacks run on the modem workqueue. Defer RF and data context requests and
 * synchronous runtime PM reference acquisition for the modem or its PPP device to a different
 * thread.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param level @ref CELLULAR_RF_LEVEL_RX_ONLY or @ref CELLULAR_RF_LEVEL_FULL.
 *
 * @retval 0 Request held.
 * @retval -EINVAL @p level is not a level above @ref CELLULAR_RF_LEVEL_OFF.
 * @retval -EDEADLK A request from the modem workqueue could block its own completion.
 * @retval <0 The modem could not be resumed, see pm_device_runtime_get().
 *
 * @see modem_cellular_rf_release
 */
int modem_cellular_rf_request(const struct device *dev, enum cellular_rf_level level);

/**
 * @brief Release a request for an RF level of a cellular modem.
 *
 * The modem switches down once the last request for the highest level is released, before it is
 * suspended if no other runtime PM reference is held on it. The reference is released
 * asynchronously.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param level @ref CELLULAR_RF_LEVEL_RX_ONLY or @ref CELLULAR_RF_LEVEL_FULL.
 *
 * @retval 0 Request released.
 * @retval -EINVAL @p level is not a level above @ref CELLULAR_RF_LEVEL_OFF.
 * @retval -EALREADY No request is held for @p level.
 * @retval <0 The reference could not be released, see pm_device_runtime_put_async().
 *
 * @see modem_cellular_rf_request
 */
int modem_cellular_rf_release(const struct device *dev, enum cellular_rf_level level);

/**
 * @brief Request the data context of a cellular modem to be set up.
 *
 * Counts as a request for @ref CELLULAR_RF_LEVEL_FULL as well, see modem_cellular_rf_request().
 * Unless the modem uses its default PDP context, the data context is configured with the APN
 * with the cellular radio off, before it is switched to @ref CELLULAR_RF_LEVEL_FULL while a data
 * request is held, switching it off first where it was on without the data context. The APN,
 * from @kconfig{CONFIG_MODEM_CELLULAR_APN} or cellular_set_apn(), cannot be changed while a data
 * request is held.
 *
 * If APN configuration fails, the modem emits @ref CELLULAR_EVENT_RF_FAILED for
 * @ref CELLULAR_RF_LEVEL_FULL. A PPP device of the modem, which holds a data request while its
 * network interface is up, raises the failure as NET_EVENT_CONN_IF_FATAL_ERROR, and makes a new
 * request when the interface is taken down and up again.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 *
 * @retval 0 Request held.
 * @retval -EDEADLK A request from the modem workqueue could block its own completion.
 * @retval -ENODATA No APN is available for the data context.
 * @retval <0 The modem could not be resumed, see pm_device_runtime_get().
 *
 * @see modem_cellular_data_release
 */
int modem_cellular_data_request(const struct device *dev);

/**
 * @brief Release a request for the data context of a cellular modem.
 *
 * Releases the @ref CELLULAR_RF_LEVEL_FULL request the data request counted as, see
 * modem_cellular_rf_release().
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 *
 * @retval 0 Request released.
 * @retval -EALREADY No request is held.
 * @retval <0 The reference could not be released, see pm_device_runtime_put_async().
 *
 * @see modem_cellular_data_request
 */
int modem_cellular_data_release(const struct device *dev);

/**
 * @brief Get the RF level of a cellular modem.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 *
 * @return Level the cellular radio was last switched to, @ref CELLULAR_RF_LEVEL_OFF while the
 *         modem is not ready for commands.
 */
enum cellular_rf_level modem_cellular_rf_level(const struct device *dev);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_CORE_H_ */
