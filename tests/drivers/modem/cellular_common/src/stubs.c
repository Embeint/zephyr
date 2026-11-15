/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "test_backend.h"

#include <modem_cellular_test.h>

#define DT_DRV_COMPAT zephyr_modem_cellular_test

#include <zephyr/modem/backend/uart.h>
#include <zephyr/modem/cmux.h>
#include <zephyr/modem/pipe.h>
#include <zephyr/modem/ppp.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/ppp.h>
#include <zephyr/drivers/modem/modem_cellular.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/ztest.h>

#include <string.h>

LOG_MODULE_REGISTER(modem_cellular_test_backend, LOG_LEVEL_INF);

/*
 * This file supplies the non-chat pieces that modem_cellular.c normally gets
 * from the modem module stack. The test intentionally enables the real
 * MODEM_CHAT and MODEM_PIPELINK modules only; UART backend, CMUX, and PPP are
 * replaced with small synchronous shims so tests can drive the state machine one
 * AT line at a time.
 */

/* ------------------------------------------------------------------------- */
/* Scriptable modem pipes                                                    */
/* ------------------------------------------------------------------------- */

struct test_pipe {
	struct modem_pipe pipe;
	struct ring_buf rx_rb;
	uint8_t rx_buf[512];
	enum test_backend_pipe_id id;
	bool open;
	bool fail_next_open;
	bool fail_next_close;
	bool close_next_open;
	/* Leave the next open pending until test_backend_pipe_open_finish() */
	bool hold_next_open;
	/* An open is pending, later opens completing as usual */
	atomic_t open_held;
	/* Leave the next close pending until test_backend_pipe_close_finish() */
	bool hold_next_close;
	/* A close is pending, the pipe still open */
	atomic_t close_held;
	char line[128];
	size_t line_len;
};

struct test_backend {
	const struct device *modem;
	const struct device *uart;
	struct gpio_dt_spec power_gpio;
	struct gpio_dt_spec reset_gpio;
	bool set_baudrate_script;
	bool network_script;
	bool dlci_setup_script;
	bool sim_ready_script;
	bool periodic_script;
	bool modem_info_script;
	bool multi_init_script;
	bool default_pdp_context;
	struct modem_cmux *cmux;
	bool cmux_connecting;
	bool cmux_connected;
	/* CMUX disconnects of a connected CMUX, as the modem sees them */
	atomic_t cmux_disconnects;
	struct modem_ppp *ppp;
	struct test_pipe uart_pipe;
	struct test_pipe dlci1_pipe;
	struct test_pipe dlci2_pipe;
	struct test_pipe user3_pipe;
	struct test_pipe user4_pipe;
};

static const char *test_backend_pipe_name(enum test_backend_pipe_id pipe)
{
	switch (pipe) {
	case TEST_BACKEND_PIPE_UART:
		return "UART";
	case TEST_BACKEND_PIPE_DLCI1:
		return "DLCI1";
	case TEST_BACKEND_PIPE_DLCI2:
		return "DLCI2";
	case TEST_BACKEND_PIPE_USER3:
		return "USER3";
	case TEST_BACKEND_PIPE_USER4:
		return "USER4";
	default:
		return "unknown";
	}
}

K_MSGQ_DEFINE(line_msgq, sizeof(struct test_backend_line), 16, 4);

#define TEST_BACKEND_DEFINE(inst)                                                                  \
	{                                                                                          \
		.modem = DEVICE_DT_INST_GET(inst),                                                 \
		.uart = DEVICE_DT_GET(DT_INST_BUS(inst)),                                          \
		.power_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, mdm_power_gpios, {0}),                \
		.reset_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, mdm_reset_gpios, {0}),                \
		.set_baudrate_script = DT_INST_NODE_HAS_PROP(inst, target_baudrate),               \
		.network_script = !DT_INST_PROP(inst, no_network_script),                          \
		.dlci_setup_script = !DT_INST_PROP(inst, no_dlci_setup_script),                    \
		.sim_ready_script = !DT_INST_PROP(inst, no_sim_ready_script),                      \
		.periodic_script = !DT_INST_PROP(inst, no_periodic_script),                        \
		.modem_info_script = DT_INST_PROP(inst, modem_info_script),                        \
		.multi_init_script = DT_INST_PROP(inst, multi_init_script),                        \
		.default_pdp_context = DT_INST_PROP_OR(inst, zephyr_use_default_pdp_ctx, 0),       \
		.uart_pipe = {.id = TEST_BACKEND_PIPE_UART},                                       \
		.dlci1_pipe = {.id = TEST_BACKEND_PIPE_DLCI1},                                     \
		.dlci2_pipe = {.id = TEST_BACKEND_PIPE_DLCI2},                                     \
		.user3_pipe = {.id = TEST_BACKEND_PIPE_USER3},                                     \
		.user4_pipe = {.id = TEST_BACKEND_PIPE_USER4},                                     \
	},

static struct test_backend test_backends[] = {DT_INST_FOREACH_STATUS_OKAY(TEST_BACKEND_DEFINE)};
static struct test_backend *active_backend;
static bool cmux_connect_hold;
static bool cmux_disconnect_hold;
K_SEM_DEFINE(cmux_disconnect_started, 0, 1);
static bool uart_init_fail;
/* Set when a driver line was truncated or did not fit in the queue */
static bool lines_lost;

static struct test_backend *test_backend_from_modem(const struct device *modem)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_backends); i++) {
		if (test_backends[i].modem == modem) {
			return &test_backends[i];
		}
	}

	__ASSERT(false, "%s is not a test modem", modem->name);
	return NULL;
}

static struct test_backend *test_backend_from_uart(const struct device *uart)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_backends); i++) {
		if (test_backends[i].uart == uart) {
			return &test_backends[i];
		}
	}

	return NULL;
}

static struct test_backend *test_backend_from_cmux(const struct modem_cmux *cmux)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_backends); i++) {
		if (test_backends[i].cmux == cmux) {
			return &test_backends[i];
		}
	}

	return NULL;
}

static void test_backend_record_byte(struct test_pipe *tpipe, uint8_t byte)
{
	struct test_backend_line line = {
		.pipe = tpipe->id,
	};

	if (byte == '\n') {
		return;
	}

	if (byte == '\r') {
		tpipe->line[tpipe->line_len] = '\0';
		tpipe->line_len = 0;
		if (strcmp(tpipe->line, MODEM_CELLULAR_TEST_QUIET_PERIODIC_CMD) == 0) {
			/* Answered here, so that tests need not handle it */
			static const char ok[] = "OK\r\n";

			(void)ring_buf_put(&tpipe->rx_rb, (const uint8_t *)ok, strlen(ok));
			modem_pipe_notify_receive_ready(&tpipe->pipe);
			return;
		}
		LOG_INF("%s <- modem_cellular: %s", test_backend_pipe_name(tpipe->id), tpipe->line);
		strncpy(line.data, tpipe->line, sizeof(line.data) - 1);
		/* Runs on the driver's thread, so leave asserting to the test thread */
		if (k_msgq_put(&line_msgq, &line, K_NO_WAIT) != 0) {
			lines_lost = true;
		}
		return;
	}

	if (tpipe->line_len < sizeof(tpipe->line) - 1) {
		tpipe->line[tpipe->line_len++] = byte;
	} else {
		lines_lost = true;
	}
}

static int test_pipe_open(void *data)
{
	struct test_pipe *tpipe = data;

	if (tpipe->fail_next_open) {
		tpipe->fail_next_open = false;
		return -EIO;
	}
	if (tpipe->close_next_open) {
		tpipe->close_next_open = false;
		modem_pipe_notify_closed(&tpipe->pipe);
		return 0;
	}
	if (tpipe->hold_next_open) {
		tpipe->hold_next_open = false;
		atomic_set(&tpipe->open_held, 1);
		return 0;
	}

	tpipe->open = true;
	modem_pipe_notify_opened(&tpipe->pipe);
	return 0;
}

static int test_pipe_transmit_chain(void *data, const struct modem_pipe_data_fragment *frags,
				    size_t num_frags)
{
	struct test_pipe *tpipe = data;
	size_t total = 0;

	for (size_t i = 0; i < num_frags; i++) {
		for (size_t j = 0; j < frags[i].size; j++) {
			test_backend_record_byte(tpipe, frags[i].data[j]);
		}
		total += frags[i].size;
	}

	modem_pipe_notify_transmit_idle(&tpipe->pipe);
	return total;
}

static int test_pipe_receive(void *data, uint8_t *buf, size_t size)
{
	struct test_pipe *tpipe = data;

	return ring_buf_get(&tpipe->rx_rb, buf, size);
}

static int test_pipe_close(void *data)
{
	struct test_pipe *tpipe = data;

	if (tpipe->fail_next_close) {
		tpipe->fail_next_close = false;
		return -EIO;
	}
	if (tpipe->hold_next_close) {
		tpipe->hold_next_close = false;
		atomic_set(&tpipe->close_held, 1);
		return 0;
	}

	tpipe->open = false;
	modem_pipe_notify_closed(&tpipe->pipe);
	return 0;
}

static const struct modem_pipe_api test_pipe_api = {
	.open = test_pipe_open,
	.transmit_chain = test_pipe_transmit_chain,
	.receive = test_pipe_receive,
	.close = test_pipe_close,
};

static void test_pipe_init_once(struct test_pipe *tpipe)
{
	ring_buf_init(&tpipe->rx_rb, sizeof(tpipe->rx_buf), tpipe->rx_buf);
	modem_pipe_init(&tpipe->pipe, tpipe, &test_pipe_api);
}

void test_backend_reset(const struct device *modem)
{
	active_backend = test_backend_from_modem(modem);

	k_msgq_purge(&line_msgq);
	lines_lost = false;
	cmux_connect_hold = false;
	cmux_disconnect_hold = false;
	k_sem_reset(&cmux_disconnect_started);
	active_backend->cmux_connecting = false;
	active_backend->cmux_connected = false;
	atomic_clear(&active_backend->cmux_disconnects);

	active_backend->uart_pipe.open = false;
	active_backend->dlci1_pipe.open = false;
	active_backend->dlci2_pipe.open = false;
	active_backend->user3_pipe.open = false;
	active_backend->user4_pipe.open = false;
	active_backend->uart_pipe.fail_next_open = false;
	active_backend->uart_pipe.fail_next_close = false;
	active_backend->uart_pipe.close_next_open = false;
	active_backend->dlci1_pipe.fail_next_open = false;
	active_backend->dlci1_pipe.fail_next_close = false;
	active_backend->dlci1_pipe.close_next_open = false;
	active_backend->dlci2_pipe.fail_next_open = false;
	active_backend->dlci2_pipe.fail_next_close = false;
	active_backend->dlci2_pipe.close_next_open = false;
	active_backend->user3_pipe.fail_next_open = false;
	active_backend->user3_pipe.fail_next_close = false;
	active_backend->user3_pipe.close_next_open = false;
	active_backend->user4_pipe.fail_next_open = false;
	active_backend->user4_pipe.fail_next_close = false;
	active_backend->user4_pipe.close_next_open = false;

	struct test_pipe *const pipes[] = {
		&active_backend->uart_pipe,  &active_backend->dlci1_pipe,
		&active_backend->dlci2_pipe, &active_backend->user3_pipe,
		&active_backend->user4_pipe,
	};

	for (size_t i = 0; i < ARRAY_SIZE(pipes); i++) {
		pipes[i]->hold_next_open = false;
		atomic_clear(&pipes[i]->open_held);
		pipes[i]->hold_next_close = false;
		atomic_clear(&pipes[i]->close_held);
	}

	active_backend->uart_pipe.line_len = 0;
	active_backend->dlci1_pipe.line_len = 0;
	active_backend->dlci2_pipe.line_len = 0;
	active_backend->user3_pipe.line_len = 0;
	active_backend->user4_pipe.line_len = 0;

	ring_buf_reset(&active_backend->uart_pipe.rx_rb);
	ring_buf_reset(&active_backend->dlci1_pipe.rx_rb);
	ring_buf_reset(&active_backend->dlci2_pipe.rx_rb);
	ring_buf_reset(&active_backend->user3_pipe.rx_rb);
	ring_buf_reset(&active_backend->user4_pipe.rx_rb);
}

enum test_backend_state test_backend_state(const struct device *modem)
{
	const struct test_backend *backend = test_backend_from_modem(modem);
	const struct modem_ppp *ppp = backend->ppp;

	if ((ppp != NULL) && (ppp->pipe != NULL)) {
		return net_if_is_dormant(ppp->iface) ? TEST_BACKEND_STATE_DIALED
						     : TEST_BACKEND_STATE_LINK_UP;
	}

	if (backend->cmux_connected) {
		return TEST_BACKEND_STATE_CMUX;
	}

	return backend->uart_pipe.open ? TEST_BACKEND_STATE_AT : TEST_BACKEND_STATE_OFF;
}

const struct device *test_backend_uart(const struct device *modem)
{
	return test_backend_from_modem(modem)->uart;
}

const struct gpio_dt_spec *test_backend_power_gpio(const struct device *modem)
{
	return &test_backend_from_modem(modem)->power_gpio;
}

const struct gpio_dt_spec *test_backend_reset_gpio(const struct device *modem)
{
	return &test_backend_from_modem(modem)->reset_gpio;
}

bool test_backend_has_set_baudrate_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->set_baudrate_script;
}

bool test_backend_has_network_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->network_script;
}

bool test_backend_has_dlci_setup_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->dlci_setup_script;
}

bool test_backend_has_sim_ready_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->sim_ready_script;
}

bool test_backend_has_periodic_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->periodic_script;
}

bool test_backend_has_modem_info_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->modem_info_script;
}

bool test_backend_has_multi_init_script(const struct device *modem)
{
	return test_backend_from_modem(modem)->multi_init_script;
}

bool test_backend_uses_default_pdp_context(const struct device *modem)
{
	return test_backend_from_modem(modem)->default_pdp_context;
}

void test_backend_uart_init_fail_once(void)
{
	uart_init_fail = true;
}

bool test_backend_wait_for_line(struct test_backend_line *line, k_timeout_t timeout)
{
	bool received = k_msgq_get(&line_msgq, line, timeout) == 0;

	zassert_false(lines_lost, "driver lines were truncated or dropped");
	return received;
}

static struct test_pipe *test_backend_pipe(enum test_backend_pipe_id pipe)
{
	switch (pipe) {
	case TEST_BACKEND_PIPE_UART:
		return &active_backend->uart_pipe;
	case TEST_BACKEND_PIPE_DLCI1:
		return &active_backend->dlci1_pipe;
	case TEST_BACKEND_PIPE_DLCI2:
		return &active_backend->dlci2_pipe;
	case TEST_BACKEND_PIPE_USER3:
		return &active_backend->user3_pipe;
	case TEST_BACKEND_PIPE_USER4:
		return &active_backend->user4_pipe;
	default:
		zassert_unreachable("unknown pipe %d", pipe);
		return NULL;
	}
}

void test_backend_pipe_fail_next_open(enum test_backend_pipe_id pipe)
{
	test_backend_pipe(pipe)->fail_next_open = true;
}

void test_backend_pipe_fail_next_close(enum test_backend_pipe_id pipe)
{
	test_backend_pipe(pipe)->fail_next_close = true;
}

void test_backend_pipe_close_next_open(enum test_backend_pipe_id pipe)
{
	test_backend_pipe(pipe)->close_next_open = true;
}

void test_backend_pipe_open_hold(enum test_backend_pipe_id pipe)
{
	test_backend_pipe(pipe)->hold_next_open = true;
}

bool test_backend_pipe_wait_for_open(enum test_backend_pipe_id pipe, k_timeout_t timeout)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (!atomic_get(&tpipe->open_held)) {
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_msleep(1);
	}

	return true;
}

void test_backend_pipe_open_finish(enum test_backend_pipe_id pipe)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);

	zassert_true(atomic_cas(&tpipe->open_held, 1, 0), "no %s open pending",
		     test_backend_pipe_name(pipe));
	tpipe->open = true;
	modem_pipe_notify_opened(&tpipe->pipe);
}

void test_backend_pipe_close_hold(enum test_backend_pipe_id pipe)
{
	test_backend_pipe(pipe)->hold_next_close = true;
}

bool test_backend_pipe_wait_for_close(enum test_backend_pipe_id pipe, k_timeout_t timeout)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (!atomic_get(&tpipe->close_held)) {
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_msleep(1);
	}

	return true;
}

void test_backend_pipe_close_finish(enum test_backend_pipe_id pipe)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);

	zassert_true(atomic_cas(&tpipe->close_held, 1, 0), "no %s close pending",
		     test_backend_pipe_name(pipe));
	tpipe->open = false;
	modem_pipe_notify_closed(&tpipe->pipe);
}

void test_backend_pipe_disconnect(enum test_backend_pipe_id pipe)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);

	tpipe->open = false;
	modem_pipe_notify_closed(&tpipe->pipe);
}

void test_backend_respond(enum test_backend_pipe_id pipe, const char *response)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);
	const char *line;

	line = response;
	while (*line != '\0') {
		size_t line_len = strcspn(line, "\r\n");

		if (line_len > 0) {
			LOG_INF("%s -> modem_cellular: %.*s", test_backend_pipe_name(pipe),
				(int)line_len, line);
		}
		line += line_len;
		line += strspn(line, "\r\n");
	}

	zassert_equal(strlen(response),
		      ring_buf_put(&tpipe->rx_rb, (const uint8_t *)response, strlen(response)),
		      "%s receive buffer full", test_backend_pipe_name(pipe));
	modem_pipe_notify_receive_ready(&tpipe->pipe);
}

bool test_backend_pipe_is_open(enum test_backend_pipe_id pipe)
{
	return test_backend_pipe(pipe)->open;
}

bool test_backend_wait_for_read(enum test_backend_pipe_id pipe, k_timeout_t timeout)
{
	struct test_pipe *tpipe = test_backend_pipe(pipe);
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (!ring_buf_is_empty(&tpipe->rx_rb)) {
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_msleep(1);
	}

	return true;
}

/* ------------------------------------------------------------------------- */
/* UART backend shim                                                         */
/* ------------------------------------------------------------------------- */

struct modem_pipe *modem_backend_uart_init(struct modem_backend_uart *backend,
					   const struct modem_backend_uart_config *config)
{
	struct test_backend *tbackend = test_backend_from_uart(config->uart);

	ARG_UNUSED(backend);
	__ASSERT_NO_MSG(tbackend != NULL);
	if (uart_init_fail) {
		uart_init_fail = false;
		return NULL;
	}

	test_pipe_init_once(&tbackend->uart_pipe);
	return &tbackend->uart_pipe.pipe;
}

/* ------------------------------------------------------------------------- */
/* CMUX shim                                                                 */
/* ------------------------------------------------------------------------- */

/* Find the backend of the driver instance initialising a CMUX with @p config */
static struct test_backend *test_backend_from_cmux_config(const struct modem_cmux_config *config)
{
#ifdef CONFIG_MODEM_CELLULAR
	const struct modem_cellular_data *data = config->user_data;

	for (size_t i = 0; i < ARRAY_SIZE(test_backends); i++) {
		if (&test_backends[i].uart_pipe.pipe == data->uart_pipe) {
			return &test_backends[i];
		}
	}

	return NULL;
#else
#error "No cellular modem implementation to find the CMUX test backend of"
#endif
}

void modem_cmux_init(struct modem_cmux *cmux, const struct modem_cmux_config *config)
{
	struct test_backend *tbackend = test_backend_from_cmux_config(config);

	__ASSERT_NO_MSG(tbackend != NULL);
	tbackend->cmux = cmux;

	memset(cmux, 0, sizeof(*cmux));
	cmux->config = *config;

	test_pipe_init_once(&tbackend->dlci1_pipe);
	test_pipe_init_once(&tbackend->dlci2_pipe);
	test_pipe_init_once(&tbackend->user3_pipe);
	test_pipe_init_once(&tbackend->user4_pipe);
}

struct modem_pipe *modem_cmux_dlci_init(struct modem_cmux *cmux, struct modem_cmux_dlci *dlci,
					const struct modem_cmux_dlci_config *config)
{
	struct test_backend *tbackend = test_backend_from_cmux(cmux);

	ARG_UNUSED(dlci);
	__ASSERT_NO_MSG(tbackend != NULL);

	switch (config->dlci_address) {
	case 1:
		return &tbackend->dlci1_pipe.pipe;
	case 2:
		return &tbackend->dlci2_pipe.pipe;
	case 3:
		return &tbackend->user3_pipe.pipe;
	case 4:
		return &tbackend->user4_pipe.pipe;
	default:
		__ASSERT(false, "no test pipe for DLCI %u", config->dlci_address);
		return NULL;
	}
}

/* Takes over the bus pipe as the real CMUX does, so the driver no longer sees its events */
static void test_cmux_bus_callback(struct modem_pipe *pipe, enum modem_pipe_event event,
				   void *user_data)
{
	ARG_UNUSED(pipe);
	ARG_UNUSED(event);
	ARG_UNUSED(user_data);
}

int modem_cmux_attach(struct modem_cmux *cmux, struct modem_pipe *pipe)
{
	if (cmux->pipe != NULL) {
		return -EALREADY;
	}

	cmux->pipe = pipe;
	modem_pipe_attach(pipe, test_cmux_bus_callback, cmux);
	return 0;
}

void test_backend_cmux_power_save(void)
{
	zassert_not_null(active_backend->cmux->pipe, "CMUX is not attached");
	zassert_ok(modem_pipe_close_async(active_backend->cmux->pipe));
}

static void test_backend_cmux_settle(struct test_backend *tbackend, bool connected)
{
	struct modem_cmux *cmux = tbackend->cmux;
	/* A failed connect reports DISCONNECTED once the retries run out */
	enum modem_cmux_event event =
		connected ? MODEM_CMUX_EVENT_CONNECTED : MODEM_CMUX_EVENT_DISCONNECTED;

	tbackend->cmux_connecting = false;
	tbackend->cmux_connected = connected;
	cmux->state = connected ? MODEM_CMUX_STATE_CONNECTED : MODEM_CMUX_STATE_DISCONNECTED;

	if (cmux->config.callback != NULL) {
		cmux->config.callback(cmux, event, cmux->config.user_data);
	}
}

void test_backend_cmux_connect_hold(bool hold)
{
	cmux_connect_hold = hold;
}

bool test_backend_wait_for_cmux_connect(k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (!active_backend->cmux_connecting) {
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_msleep(1);
	}

	return true;
}

void test_backend_cmux_connect_finish(bool connected)
{
	zassert_true(active_backend->cmux_connecting, "no CMUX connect is pending");
	test_backend_cmux_settle(active_backend, connected);
}

int modem_cmux_connect(struct modem_cmux *cmux)
{
	struct test_backend *tbackend = test_backend_from_cmux(cmux);

	tbackend->cmux_connecting = true;
	cmux->state = MODEM_CMUX_STATE_CONNECTING;
	if (!cmux_connect_hold) {
		test_backend_cmux_settle(tbackend, true);
	}

	return 0;
}

int modem_cmux_connect_async(struct modem_cmux *cmux)
{
	return modem_cmux_connect(cmux);
}

static void test_backend_cmux_finish_disconnect(struct test_backend *tbackend)
{
	atomic_inc(&tbackend->cmux_disconnects);
	test_backend_cmux_settle(tbackend, false);
}

int modem_cmux_disconnect(struct modem_cmux *cmux)
{
	struct test_backend *tbackend = test_backend_from_cmux(cmux);

	/* As the real CMUX, nothing is reported unless connected */
	if (cmux->state != MODEM_CMUX_STATE_CONNECTED) {
		return -EALREADY;
	}

	test_backend_cmux_finish_disconnect(tbackend);
	return 0;
}

int test_backend_cmux_disconnects(void)
{
	return (int)atomic_get(&active_backend->cmux_disconnects);
}

int modem_cmux_disconnect_async(struct modem_cmux *cmux)
{
	if (cmux_disconnect_hold && (cmux->state == MODEM_CMUX_STATE_CONNECTED)) {
		cmux->state = MODEM_CMUX_STATE_DISCONNECTING;
		k_sem_give(&cmux_disconnect_started);
		return 0;
	}

	return modem_cmux_disconnect(cmux);
}

void test_backend_cmux_disconnect_hold(void)
{
	cmux_disconnect_hold = true;
}

bool test_backend_wait_for_cmux_disconnect(k_timeout_t timeout)
{
	return k_sem_take(&cmux_disconnect_started, timeout) == 0;
}

void test_backend_cmux_disconnect_finish(void)
{
	zassert_equal(MODEM_CMUX_STATE_DISCONNECTING, active_backend->cmux->state);
	test_backend_cmux_finish_disconnect(active_backend);
}

void modem_cmux_release(struct modem_cmux *cmux)
{
	struct test_backend *tbackend = test_backend_from_cmux(cmux);

	/* The driver may release a CMUX it never initialised */
	if (tbackend != NULL) {
		tbackend->cmux_connecting = false;
		tbackend->cmux_connected = false;
	}
	/* Releasing a CMUX that is not attached is a no-op */
	if (cmux->pipe == NULL) {
		return;
	}

	/* As the real CMUX does, close every DLCI pipe */
	if (tbackend != NULL) {
		struct test_pipe *const dlcis[] = {
			&tbackend->dlci1_pipe,
			&tbackend->dlci2_pipe,
			&tbackend->user3_pipe,
			&tbackend->user4_pipe,
		};

		for (size_t i = 0; i < ARRAY_SIZE(dlcis); i++) {
			dlcis[i]->open = false;
			modem_pipe_notify_closed(&dlcis[i]->pipe);
		}
	}
	modem_pipe_release(cmux->pipe);
	cmux->pipe = NULL;
	cmux->state = MODEM_CMUX_STATE_DISCONNECTED;
}

/* The emulated pipes drop nothing they receive */
uint32_t modem_cmux_get_frames_dropped(const struct modem_cmux *cmux)
{
	ARG_UNUSED(cmux);

	return 0U;
}

uint32_t modem_cmux_get_receive_dropped(const struct modem_cmux *cmux)
{
	ARG_UNUSED(cmux);

	return 0U;
}

uint32_t modem_backend_uart_get_receive_dropped(const struct modem_backend_uart *backend)
{
	ARG_UNUSED(backend);

	return 0U;
}

/* ------------------------------------------------------------------------- */
/* PPP shim                                                                  */
/* ------------------------------------------------------------------------- */

int modem_ppp_attach(struct modem_ppp *ppp, struct modem_pipe *pipe)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_backends); i++) {
		if (&test_backends[i].dlci2_pipe.pipe == pipe) {
			test_backends[i].ppp = ppp;
		}
	}

	ppp->pipe = pipe;
	return 0;
}

struct net_if *modem_ppp_get_iface(struct modem_ppp *ppp)
{
	return ppp->iface;
}

void modem_ppp_release(struct modem_ppp *ppp)
{
	/* As the real module, releasing an attached pipe drops the carrier */
	if (ppp->pipe == NULL) {
		return;
	}

	net_if_carrier_off(ppp->iface);
	ppp->pipe = NULL;
}

int modem_ppp_init_internal(const struct device *dev)
{
	struct modem_ppp *ppp = dev->data;

	ppp->iface = net_if_lookup_by_dev(dev);
	return 0;
}

/*
 * Answer an LCP Terminate-Request as the peer would, so that net_if_down() completes. As over a
 * real channel, the answer takes a moment to arrive, and is lost if PPP is released from the
 * channel meanwhile.
 */
#define TEST_PPP_TERMINATE_ACK_DELAY K_MSEC(20)

static struct {
	struct k_work_delayable work;
	struct modem_ppp *ppp;
	uint8_t id;
} test_ppp_terminate_ack;

static void test_ppp_terminate_ack_handler(struct k_work *work)
{
	struct modem_ppp *ppp = test_ppp_terminate_ack.ppp;
	struct net_pkt *ack;

	ARG_UNUSED(work);

	if (ppp->pipe == NULL) {
		LOG_DBG("LCP Terminate-Ack lost, PPP released");
		return;
	}

	ack = net_pkt_rx_alloc_with_buffer(ppp->iface, 6, NET_AF_UNSPEC, 0, K_NO_WAIT);
	if (ack == NULL) {
		LOG_ERR("no buffer for the LCP Terminate-Ack");
		return;
	}

	(void)net_pkt_write_be16(ack, PPP_LCP);
	(void)net_pkt_write_u8(ack, PPP_TERMINATE_ACK);
	(void)net_pkt_write_u8(ack, test_ppp_terminate_ack.id);
	(void)net_pkt_write_be16(ack, 4);
	net_pkt_cursor_init(ack);
	net_pkt_set_ppp(ack, true);

	if (net_recv_data(ppp->iface, ack) < 0) {
		net_pkt_unref(ack);
	}
}

static void test_ppp_ack_terminate(struct modem_ppp *ppp, struct net_pkt *pkt)
{
	uint16_t protocol;
	uint8_t code;
	uint8_t id;

	net_pkt_cursor_init(pkt);
	if ((net_pkt_read_be16(pkt, &protocol) < 0) || (protocol != PPP_LCP) ||
	    (net_pkt_read_u8(pkt, &code) < 0) || (code != PPP_TERMINATE_REQ) ||
	    (net_pkt_read_u8(pkt, &id) < 0)) {
		return;
	}

	test_ppp_terminate_ack.ppp = ppp;
	test_ppp_terminate_ack.id = id;
	(void)k_work_reschedule(&test_ppp_terminate_ack.work, TEST_PPP_TERMINATE_ACK_DELAY);
}

static void test_ppp_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct modem_ppp *ppp = dev->data;

	k_work_init_delayable(&test_ppp_terminate_ack.work, test_ppp_terminate_ack_handler);
	net_ppp_init(iface);
	net_if_flag_set(iface, NET_IF_NO_AUTO_START);
	net_if_carrier_off(iface);
	net_if_dormant_on(iface);

	ppp->iface = iface;
}

/* As the real module, hold the device the PPP was defined with active while the L2 is up */
static int test_ppp_start(const struct device *dev)
{
	const struct modem_ppp_config *config = dev->config;

	if ((config == NULL) || (config->dev == NULL)) {
		return 0;
	}

	return pm_device_runtime_get(config->dev);
}

static int test_ppp_stop(const struct device *dev)
{
	const struct modem_ppp_config *config = dev->config;

	if ((config == NULL) || (config->dev == NULL)) {
		return 0;
	}

	return pm_device_runtime_put_async(config->dev, K_NO_WAIT);
}

static int test_ppp_send(const struct device *dev, struct net_pkt *pkt)
{
	struct modem_ppp *ppp = dev->data;

	test_ppp_ack_terminate(ppp, pkt);
	return 0;
}

DEVICE_API(ppp, modem_ppp_ppp_api) = {
	.iface_api.init = test_ppp_iface_init,
	.start = test_ppp_start,
	.stop = test_ppp_stop,
	.send = test_ppp_send,
};
