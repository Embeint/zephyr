/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/ztest.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/sntp.h>
#include <zephyr/sys/clock.h>

#include "sntp_pkt.h"

#define SERVER_PORT         12300
/* 2030-01-01 00:00:00 UTC */
#define SERVER_UNIX_SECONDS 1893456000U
/* Seconds between the NTP epoch (1900) and the Unix epoch (1970) */
#define NTP_UNIX_OFFSET     2208988800U
/* Server timestamps are half a second past SERVER_UNIX_SECONDS */
#define SERVER_FRACTION     0x80000000U
#define SERVER_FRACTION_US  (USEC_PER_SEC / 2)
/* Time the server takes to respond */
#define SERVER_DELAY_MS     100
/* Step applied to the client realtime clock while the request is in flight */
#define REALTIME_STEP_S     1000

static int server_fd = -1;

static const struct net_sockaddr_in server_addr = {
	.sin_family = NET_AF_INET,
	.sin_port = net_htons(SERVER_PORT),
	.sin_addr = {{{127, 0, 0, 1}}},
};

static void serve_one_request(void)
{
	struct zsock_pollfd pfd = {.fd = server_fd, .events = ZSOCK_POLLIN};
	struct net_sockaddr_storage client;
	net_socklen_t client_len = sizeof(client);
	struct sntp_pkt pkt;
	struct timespec now;
	ssize_t len;

	zassert_equal(1, zsock_poll(&pfd, 1, 1000), "No SNTP request received");
	len = zsock_recvfrom(server_fd, &pkt, sizeof(pkt), 0, (struct net_sockaddr *)&client,
			     &client_len);
	zassert_equal(sizeof(pkt), len, "Unexpected request length %d", len);

	/* Step the client realtime clock while the request is in flight. This must
	 * not affect the measured round trip time or the reported time.
	 */
	zassert_ok(sys_clock_gettime(SYS_CLOCK_REALTIME, &now));
	now.tv_sec += REALTIME_STEP_S;
	zassert_ok(sys_clock_settime(SYS_CLOCK_REALTIME, &now));

	k_sleep(K_MSEC(SERVER_DELAY_MS));

	/* Server receive and transmit at the same instant, at a known time */
	pkt.mode = 4;
	pkt.stratum = 1;
	pkt.precision = -20;
	pkt.root_delay = 0;
	pkt.root_dispersion = 0;
	pkt.orig_tm_s = pkt.tx_tm_s;
	pkt.orig_tm_f = pkt.tx_tm_f;
	pkt.rx_tm_s = net_htonl(SERVER_UNIX_SECONDS + NTP_UNIX_OFFSET);
	pkt.rx_tm_f = net_htonl(SERVER_FRACTION);
	pkt.tx_tm_s = pkt.rx_tm_s;
	pkt.tx_tm_f = pkt.rx_tm_f;

	len = zsock_sendto(server_fd, &pkt, sizeof(pkt), 0, (struct net_sockaddr *)&client,
			   client_len);
	zassert_equal(sizeof(pkt), len, "Failed to send response (%d)", errno);
}

ZTEST(sntp, test_query)
{
	struct sntp_ctx ctx;
	struct sntp_time ts;
	uint32_t fraction_us;

	zassert_ok(sntp_init(&ctx, (const struct net_sockaddr *)&server_addr, sizeof(server_addr)));
	zassert_ok(sntp_send_async(&ctx));
	serve_one_request();
	zassert_ok(sntp_recv_response(&ctx, 1000, &ts));
	sntp_close(&ctx);

	/* The server takes no time to respond, so the response delay is half of the
	 * round trip time, which is dominated by the server delay.
	 */
	zassert_between_inclusive(ts.rsp_delay_us, SERVER_DELAY_MS * USEC_PER_MSEC / 2,
				  SERVER_DELAY_MS * USEC_PER_MSEC, "Response delay %u us",
				  ts.rsp_delay_us);

	/* Fractional seconds are always reported in NTP format (units of 2^-32 seconds) */
	fraction_us = ((uint64_t)ts.fraction * USEC_PER_SEC) >> 32;
	zassert_equal(SERVER_UNIX_SECONDS, ts.seconds);

#ifdef CONFIG_SNTP_UNCERTAINTY
	/* The reported time is the server time advanced by the response delay */
	zassert_within(fraction_us, SERVER_FRACTION_US + ts.rsp_delay_us, 2,
		       "Fraction %u us, expected %u us", fraction_us,
		       SERVER_FRACTION_US + ts.rsp_delay_us);
	zassert_between_inclusive(ts.uncertainty_us, ts.rsp_delay_us,
				  ts.rsp_delay_us + USEC_PER_MSEC, "Uncertainty %u us",
				  ts.uncertainty_us);
#else
	/* The reported time is the server transmit time */
	zassert_equal(SERVER_FRACTION, ts.fraction);
	zassert_equal(SERVER_FRACTION_US, fraction_us);
#endif /* CONFIG_SNTP_UNCERTAINTY */
}

static void *sntp_setup(void)
{
	server_fd = zsock_socket(NET_AF_INET, NET_SOCK_DGRAM, NET_IPPROTO_UDP);
	zassert_true(server_fd >= 0, "Failed to create server socket (%d)", errno);
	zassert_ok(zsock_bind(server_fd, (const struct net_sockaddr *)&server_addr,
			      sizeof(server_addr)));

	return NULL;
}

ZTEST_SUITE(sntp, NULL, sntp_setup, NULL, NULL, NULL);
