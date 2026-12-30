/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file modem_cellular_feature.h
 * @brief Interface between a cellular modem and the feature devices built on it.
 *
 * A feature device provides a function of a cellular modem driven by
 * @kconfig{CONFIG_MODEM_CELLULAR_SPLIT}, such as the PPP data call or an integrated GNSS, as a
 * device of its own. It is defined from a devicetree child node of the modem, and reaches the
 * modem, its core, only through this interface:
 *
 * - its runtime PM references and RF level requests on the core, see
 *   modem_cellular_rf_request() and modem_cellular_data_request();
 * - the events of the core, followed with a listener;
 * - the unsolicited responses of its function on the AT command channel, added as a set of
 *   matches;
 * - the scripts of its function, run on the AT command channel with requests;
 * - the channels the core hands out with pipelinks, such as @ref MODEM_CELLULAR_PIPELINK_PPP,
 *   got with @ref MODEM_PIPELINK_DT_GET from the core's node;
 * - the state of the core and the chat settings of its vendor;
 * - the core's statistics, which count the data links that end on their own.
 *
 * Feature devices are defined at @kconfig{CONFIG_MODEM_CELLULAR_INIT_PRIORITY}, the core's
 * init priority, which initializes them after their core, as devicetree orders a child node
 * after its parent. A network device initialized before the network stack, which comes before
 * the core, is defined apart from its node, and must not use the core until it is initialized.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_FEATURE_H_
#define ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_FEATURE_H_

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/modem/chat.h>
#include <zephyr/sys/slist.h>

#if !defined(CONFIG_MODEM_CELLULAR_SPLIT)
#error "Feature devices need CONFIG_MODEM_CELLULAR_SPLIT"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup modem_cellular_feature Cellular modem feature devices
 * @ingroup modem_cellular_backend
 * @{
 */

/**
 * @brief Core of a feature device.
 *
 * @param node_id Devicetree node of the feature device, a child node of the modem.
 */
#define MODEM_CELLULAR_FEATURE_CORE(node_id) DEVICE_DT_GET(DT_PARENT(node_id))

/**
 * @brief Core of a feature device instance.
 *
 * @param inst Devicetree instance number of the feature device.
 */
#define MODEM_CELLULAR_FEATURE_DT_INST_CORE(inst) MODEM_CELLULAR_FEATURE_CORE(DT_DRV_INST(inst))

/**
 * @brief Listener event: the modem's packet domain attachment changed.
 *
 * Reported when a registration report changes whether the modem is attached, registered in
 * the packet domain or with its data context active, while the registration status reported
 * with @ref CELLULAR_EVENT_REGISTRATION_STATUS_CHANGED stays the same. Other changes to the
 * attachment come with @ref CELLULAR_EVENT_REGISTRATION_STATUS_CHANGED or
 * @ref CELLULAR_EVENT_DATA_CONTEXT_CHANGED. The payload is a
 * @ref modem_cellular_evt_attach.
 */
#define MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED BIT(24)

/** Events only reported to listeners, above the range of @ref cellular_event */
#define MODEM_CELLULAR_LISTENER_EVENTS GENMASK(31, 24)

/** Payload of @ref MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED */
struct modem_cellular_evt_attach {
	/** Whether the modem is attached */
	bool attached;
};

/**
 * @brief Callback of a modem listener.
 *
 * @param dev Cellular modem reporting the event.
 * @param event One @ref cellular_event, or one of @ref MODEM_CELLULAR_LISTENER_EVENTS.
 * @param payload Payload of the event, valid for the duration of the callback.
 * @param user_data User data of the listener.
 */
typedef void (*modem_cellular_listener_cb_t)(const struct device *dev, uint32_t event,
					     const void *payload, void *user_data);

/**
 * @brief Listener for the events of a cellular modem.
 *
 * Lets the devices built on a modem, such as its PPP device, follow its events alongside the
 * callback an application sets with cellular_set_callback().
 */
struct modem_cellular_listener {
	/** @cond INTERNAL_HIDDEN */
	sys_snode_t node;
	/** @endcond */
	/** Events to report, @ref cellular_event and @ref MODEM_CELLULAR_LISTENER_EVENTS */
	cellular_event_mask_t mask;
	/** Callback, run on the modem workqueue */
	modem_cellular_listener_cb_t fn;
	/** User data passed to @a fn */
	void *user_data;
};

/**
 * @brief Add a listener for the events of a cellular modem.
 *
 * Listeners are called on the modem workqueue after the callback set with
 * cellular_set_callback(), in the order they were added. A callback may remove its own
 * listener. Callbacks must not block, see modem_cellular_rf_request().
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param listener Listener, which must stay valid until it is removed. Must not be NULL.
 *
 * @retval 0 Listener added.
 * @retval -EALREADY The listener was already added.
 */
int modem_cellular_add_listener(const struct device *dev, struct modem_cellular_listener *listener);

/**
 * @brief Remove a listener for the events of a cellular modem.
 *
 * Once it returns, the listener's callback is not running and will not be called again,
 * unless it is called from that callback.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param listener Listener added with modem_cellular_add_listener(). Must not be NULL.
 *
 * @retval 0 Listener removed.
 * @retval -ENOENT The listener was not added.
 */
int modem_cellular_remove_listener(const struct device *dev,
				   struct modem_cellular_listener *listener);

/**
 * @brief Add a set of unsolicited matches to the AT command channel of a cellular modem.
 *
 * Lets the devices built on a modem receive the unsolicited responses of their functions,
 * with user data of their own, as with modem_chat_add_unsol_matches(). The matches apply
 * from boot, before CMUX is set up, and are kept while the modem is suspended or
 * recovered, so a set can stay added for the lifetime of the device using it.
 *
 * Waits for the modem workqueue when called from another thread. Must be called after the
 * modem is initialized, which forgets sets added before.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param set Set of matches, which must stay valid until removed. Must not be NULL.
 *
 * @retval 0 Set added.
 * @retval -EALREADY The set was already added.
 */
int modem_cellular_add_unsol_matches(const struct device *dev, struct modem_chat_match_set *set);

/**
 * @brief Remove a set of unsolicited matches from the AT command channel of a cellular modem.
 *
 * Once it returns, the callbacks of the set's matches are not running and will not be called
 * again, unless it is called from one of them.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param set Set added with modem_cellular_add_unsol_matches(). Must not be NULL.
 *
 * @retval 0 Set removed.
 * @retval -ENOENT The set was not added.
 */
int modem_cellular_remove_unsol_matches(const struct device *dev, struct modem_chat_match_set *set);

/**
 * @brief Check whether a cellular modem is ready for commands.
 *
 * The modem is ready from when it reports @ref CELLULAR_EVENT_MODEM_READY until it is
 * suspended or restarted, which is also when its pipelinks are connected. Add the listener
 * following readiness before checking it, so that a change in between is not missed.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 */
bool modem_cellular_is_ready(const struct device *dev);

/**
 * @brief Check whether a cellular modem is attached.
 *
 * The modem is attached while registered in the packet domain, or while its data context is
 * active. Changes are reported with @ref CELLULAR_EVENT_REGISTRATION_STATUS_CHANGED,
 * @ref CELLULAR_EVENT_DATA_CONTEXT_CHANGED, or @ref MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 */
bool modem_cellular_attached(const struct device *dev);

/**
 * @brief Reason a cellular modem was reported failed.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 *
 * @return The reason reported with @ref CELLULAR_EVENT_MODEM_FAILED, or 0 if the modem has not
 *         failed since it was last resumed.
 */
int modem_cellular_failure_reason(const struct device *dev);

/**
 * @brief Vendor configuration of a cellular modem.
 *
 * Holds the scripts of the vendor, including those of feature devices such as the dial script
 * of the PPP device.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 */
const struct modem_cellular_vendor_config_common *
modem_cellular_vendor_common(const struct device *dev);

/**
 * @brief Initialize the vendor settings of a chat run by a feature device.
 *
 * Sets the delimiter and filter of the vendor, and as user data the core's, which the vendor's
 * scripts, matches and run checks expect. The receive buffer, arguments and unsolicited
 * matches are left for the caller to set.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param config Chat configuration to initialize.
 */
void modem_cellular_chat_config_init(const struct device *dev, struct modem_chat_config *config);

struct modem_cellular_request;

/**
 * @brief Count a data link of a cellular modem that ended without being taken down.
 *
 * Counted in the @c link_drops of the statistics returned by cellular_get_stats(). Does nothing
 * without @kconfig{CONFIG_MODEM_CELLULAR_STATS}.
 *
 * @param dev Cellular modem. Must not be NULL.
 */
void modem_cellular_count_link_drop(const struct device *dev);

/**
 * @brief Completion callback of a modem request.
 *
 * Run on the modem workqueue, so it must not block, see modem_cellular_rf_request(). The
 * request can be submitted again from it.
 *
 * @param dev Cellular modem the request was submitted to.
 * @param req Request completed.
 * @param result 0 if the script succeeded, -EIO if it was aborted by one of its abort
 *               matches or failed to start, -ETIMEDOUT if it timed out, or -ECANCELED if the
 *               modem stopped being ready before it completed.
 */
typedef void (*modem_cellular_request_cb_t)(const struct device *dev,
					    struct modem_cellular_request *req, int result);

/**
 * @brief Request to run a script on the AT command channel of a cellular modem.
 *
 * Requests run one at a time while the modem is ready, between the scripts the modem runs
 * itself, such as its periodic script and the RF level changes, which come first.
 */
struct modem_cellular_request {
	/** @cond INTERNAL_HIDDEN */
	sys_snode_t node;
	/** @endcond */
	/**
	 * Script to run. Its callback is not used, the core running a copy that completes
	 * the request.
	 */
	const struct modem_chat_script *script;
	/**
	 * User data passed to the run checks, response and abort match callbacks of the
	 * script, in place of the script's own. The core's user data is passed if NULL, as
	 * the vendor's matches and run checks expect.
	 */
	void *user_data;
	/** Completion callback */
	modem_cellular_request_cb_t done;
};

/**
 * @brief Submit a request to run a script on the AT command channel of a cellular modem.
 *
 * The request is run once the modem is ready, after those submitted before it, so it can be
 * submitted right after resuming the modem. It is cancelled when the modem stops being ready,
 * by being suspended or restarted, or when it fails to become ready. Its result does not count
 * towards the failures that restart the modem. Does not block.
 *
 * A request cancelled while its script runs has the script aborted, the response matches
 * received before that still being passed to its user data.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param req Request, which must stay valid until completed. Must not be NULL.
 *
 * @retval 0 Request submitted, @a req->done is called once it completes.
 * @retval -EALREADY The request is already submitted and not yet completed.
 * @retval -ENETDOWN The modem is suspended, or has failed.
 */
int modem_cellular_submit(const struct device *dev, struct modem_cellular_request *req);

/**
 * @brief Withdraw a request submitted to a cellular modem before it runs.
 *
 * @param dev Cellular device created with @ref MODEM_CELLULAR_DEFINE_INSTANCE(). Must not be NULL.
 * @param req Request submitted with modem_cellular_submit(). Must not be NULL.
 *
 * @retval 0 Request withdrawn, its completion callback is not called.
 * @retval -EBUSY The request's script is running, its completion callback is still called.
 * @retval -EALREADY The request is not submitted, or has completed.
 */
int modem_cellular_cancel(const struct device *dev, struct modem_cellular_request *req);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_MODEM_MODEM_CELLULAR_FEATURE_H_ */
