# Copyright (c) 2026 Embeint Inc
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
# The test driver binding is shared with the legacy driver's tests
list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../cellular_common)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(modem_cellular_core_test)

set(common ${CMAKE_CURRENT_SOURCE_DIR}/../cellular_common)
target_sources(app PRIVATE
  ${common}/driver/modem_cellular_test.c
  ${common}/src/stubs.c
  ${common}/src/test_helpers.c
  src/apn.c
  src/board_init.c
  src/core.c
  src/feature.c
  src/gpio.c
  src/listeners.c
  src/lte_rf.c
  src/modem_info.c
  src/multi_init.c
  src/periodic.c
  src/ppp.c
  src/registration.c
  src/requests.c
  src/rf_level.c
  src/script_errors.c
  src/signal.c
  src/sim.c
  src/sim_requires_rf.c
  src/suspend.c
  src/unsol_matches.c
)
target_sources_ifdef(CONFIG_GNSS_TELIT_LE910CX app PRIVATE src/gnss.c)
target_sources_ifdef(CONFIG_WIFI_NRF93M1 app PRIVATE src/wifi.c)
target_include_directories(app PRIVATE
  ${common}/driver
  ${common}/src
  ${ZEPHYR_BASE}/subsys/modem
)
