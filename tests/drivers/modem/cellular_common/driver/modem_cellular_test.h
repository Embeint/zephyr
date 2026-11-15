/*
 * Copyright (c) 2026 Embeint Inc
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_TESTS_DRIVERS_MODEM_CELLULAR_STATE_MACHINE_DRIVER_MODEM_CELLULAR_TEST_H_
#define ZEPHYR_TESTS_DRIVERS_MODEM_CELLULAR_STATE_MACHINE_DRIVER_MODEM_CELLULAR_TEST_H_

#ifdef __cplusplus
extern "C" {
#endif

#define MODEM_CELLULAR_TEST_SET_BAUDRATE_CMD "AT+ZEPHYRTEST=SET_BAUDRATE"
#define MODEM_CELLULAR_TEST_INIT_CMD         "AT+ZEPHYRTEST=INIT"
#define MODEM_CELLULAR_TEST_NETWORK_CMD      "AT+ZEPHYRTEST=NETWORK"
#define MODEM_CELLULAR_TEST_DIAL_CMD         "AT+ZEPHYRTEST=DIAL"
#define MODEM_CELLULAR_TEST_PERIODIC_CMD     "AT+ZEPHYRTEST=PERIODIC"
#define MODEM_CELLULAR_TEST_SHUTDOWN_CMD     "AT+ZEPHYRTEST=SHUTDOWN"
#define MODEM_CELLULAR_TEST_DLCI_SETUP_CMD   "AT+ZEPHYRTEST=DLCI_SETUP"
#define MODEM_CELLULAR_TEST_SIM_READY_CMD    "AT+ZEPHYRTEST=SIM_READY"

/* RF level scripts of MODEM_CELLULAR_SPLIT: off, receive only, which instances with the
 * no-rf-rx-script property do not have, and full functionality
 */
#define MODEM_CELLULAR_TEST_RF_OFF_CMD  "AT+ZEPHYRTEST=RF_OFF"
#define MODEM_CELLULAR_TEST_RF_RX_CMD   "AT+ZEPHYRTEST=RF_RX"
#define MODEM_CELLULAR_TEST_RF_FULL_CMD "AT+ZEPHYRTEST=RF_FULL"

/*
 * Periodic script command of instances with the no-periodic-script property under
 * MODEM_CELLULAR_SPLIT, which requires a periodic script. The test backend answers it with OK
 * itself and does not pass it on as a line, so that tests need not handle it.
 */
#define MODEM_CELLULAR_TEST_QUIET_PERIODIC_CMD "AT+ZEPHYRTEST=QUIET_PERIODIC"

/* Sent after MODEM_CELLULAR_TEST_PERIODIC_CMD by instances with the conditional-periodic-script
 * property, while the RF is below FULL, while it is at FULL and while registered respectively.
 */
#define MODEM_CELLULAR_TEST_PERIODIC_RF_NOT_FULL_CMD "AT+ZEPHYRTEST=PERIODIC_RF_NOT_FULL"
#define MODEM_CELLULAR_TEST_PERIODIC_RF_FULL_CMD     "AT+ZEPHYRTEST=PERIODIC_RF_FULL"
#define MODEM_CELLULAR_TEST_PERIODIC_REGISTERED_CMD  "AT+ZEPHYRTEST=PERIODIC_REGISTERED"

/* Sent after MODEM_CELLULAR_TEST_INIT_CMD, each from its own script, by instances with the
 * multi-init-script property
 */
#define MODEM_CELLULAR_TEST_MULTI_INIT_2_CMD "AT+ZEPHYRTEST=MULTI_INIT_2"
#define MODEM_CELLULAR_TEST_MULTI_INIT_3_CMD "AT+ZEPHYRTEST=MULTI_INIT_3"

/*
 * Optional serving cell report in answer to MODEM_CELLULAR_TEST_PERIODIC_CMD, all fields decimal:
 * +ZEPHYRTESTSC: <mcc>,<mnc>,<gci>,<tac>,<earfcn>,<band>,<phys_cell_id>,<rsrp>,<rsrq>
 * The registration status and access technology are those last reported by +CEREG.
 */
#define MODEM_CELLULAR_TEST_SERVING_CELL "+ZEPHYRTESTSC: "

/* Sent after MODEM_CELLULAR_TEST_INIT_CMD by instances with the modem-info-script property */
#define MODEM_CELLULAR_TEST_IMEI_SN_CMD       "AT+ZEPHYRTEST=IMEI_SN"
#define MODEM_CELLULAR_TEST_IMEI_CMD          "AT+ZEPHYRTEST=IMEI"
#define MODEM_CELLULAR_TEST_SERIAL_NUMBER_CMD "AT+ZEPHYRTEST=SERIAL_NUMBER"
#define MODEM_CELLULAR_TEST_MODEL_ID_CMD      "AT+ZEPHYRTEST=MODEL_ID"
#define MODEM_CELLULAR_TEST_MANUFACTURER_CMD  "AT+ZEPHYRTEST=MANUFACTURER"
#define MODEM_CELLULAR_TEST_FW_VERSION_CMD    "AT+ZEPHYRTEST=FW_VERSION"
#define MODEM_CELLULAR_TEST_IMSI_CMD          "AT+ZEPHYRTEST=IMSI"
#define MODEM_CELLULAR_TEST_ICCID_CMD         "AT+ZEPHYRTEST=ICCID"

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_TESTS_DRIVERS_MODEM_CELLULAR_STATE_MACHINE_DRIVER_MODEM_CELLULAR_TEST_H_ */
