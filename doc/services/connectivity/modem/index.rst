.. _modem:

Modem modules
#############

This service provides modules necessary to communicate with modems.

Modems are self-contained devices that implement the hardware and
software necessary to perform RF (Radio-Frequency) communication,
including GNSS, Cellular, WiFi etc.

The modem modules are inter-connected dynamically using
data-in/data-out pipes making them independently testable and
highly flexible, ensuring stability and scalability.

Modem pipe
**********

This module is used to abstract data-in/data-out communication over
a variety of mechanisms, like UART and CMUX DLCI channels, in a
thread-safe manner.

A modem backend will internally contain an instance of a modem_pipe
structure, alongside any buffers and additional structures required
to abstract away its underlying mechanism.

.. image:: images/modem_pipes.svg
        :alt: Modem pipes
        :align: center

The modem backend will return a pointer to its internal modem_pipe
structure when initialized, which will be used to interact with the
backend through the modem pipe API.

.. doxygengroup:: modem_pipe

Modem PPP
*********

This module defines and binds a L2 PPP network interface, described in
:ref:`net_l2_interface`, to a modem backend. The L2 PPP interface sends
and receives network packets. These network packets have to be wrapped
in PPP frames before being transported via a modem backend. This module
performs said wrapping.

.. doxygengroup:: modem_ppp

Modem CMUX
**********

This module is an implementation of CMUX following the 3GPP 27.010
specification. CMUX is a multiplexing protocol, allowing for multiple
bi-directional streams of data, called DLCI channels. The module
attaches to a single modem backend, exposing multiple modem backends,
each representing a DLCI channel.

Protocol defines simple framing for splitting each DLC into small chunks of data.

.. image:: images/cmux_frame.svg
        :alt: CMUX basic frame
        :align: center

Zephyr implements the basic frame type, with build-time configurable MTU size.

The module also implements power-saving using CMUX Power Saving Command (PSC) for
modems that support it. See the :ref:`cmux-power-saving` section below for more details.

.. doxygengroup:: modem_cmux

Modem pipelink
**************

This module is used to share modem pipes globally. This module aims to
decouple the creation and setup of modem pipes in device drivers from
the users of said pipes. See
:zephyr_file:`drivers/modem/modem_at_shell.c` and
:zephyr_file:`drivers/modem/modem_cellular.c` for examples of how to
use the modem pipelink between device driver and application.

.. doxygengroup:: modem_pipelink

Modem chat
**********

This module implements scripted AT command communication with a modem.
AT commands are organized into **scripts**, where each script is a
sequence of command–response exchanges. The module sends a command
string through a modem pipe and then waits for a response matching
one of the expected patterns. When a match is found, an optional
callback is invoked with parsed arguments.

Scripts are defined at build time using the :c:macro:`MODEM_CHAT_SCRIPT_DEFINE`
and :c:macro:`MODEM_CHAT_SCRIPT_CMDS_DEFINE` macros. Each script entry
pairs a request string with one or more :c:struct:`modem_chat_match`
patterns. Match patterns support argument parsing by specifying a
separator character (for example, ``","``), making it easy to extract
fields from responses such as ``+CSQ: 20,99``.

In addition to scripted exchanges, the module continuously monitors
the data stream for **unsolicited** responses — messages the modem
sends without a preceding command (for example, ``+CEREG:`` network
registration updates). These are handled by a separate set of match
patterns registered when the chat instance is initialized.

The chat module attaches to any modem pipe, so it can communicate
over a raw UART backend or over a CMUX DLCI channel interchangeably.

.. doxygengroup:: modem_chat

.. _cellular-modem:

Cellular Modem
**************

The generic cellular modem driver,
:zephyr_file:`drivers/modem/modem_cellular.c`, brings together all of
the modules described above to implement a complete, hardware-agnostic
cellular data connection. It exposes a standard Zephyr network
interface so that applications can use the :ref:`BSD sockets API <bsd_sockets_interface>`
without any modem-specific code.

This section describes the default implementation,
:kconfig:option:`CONFIG_MODEM_CELLULAR_LEGACY`. The experimental State Machine Framework based
implementation is described in :ref:`cellular-modem-split`.

Architecture overview
=====================

The driver assembles the modem modules into a layered pipe architecture:

#. **UART backend** — A :c:struct:`modem_backend_uart` instance provides
   the lowest-level modem pipe. It abstracts the physical UART
   peripheral into the modem pipe API, performing thread-safe,
   interrupt-driven transfers.

#. **CMUX** — The :c:struct:`modem_cmux` instance attaches to the UART
   pipe and multiplexes it into two DLCI channels, following the
   3GPP 27.010 specification.

#. **DLCI channel 1 (data)** — This pipe carries either AT command
   traffic during initialization, or PPP-framed IP data once the
   connection is established.

#. **DLCI channel 2 (commands)** — This pipe is dedicated to AT
   command traffic while the data connection is active, allowing the
   driver to query signal quality, registration status, and other
   parameters without interrupting the data flow.

#. **Modem chat** — A :c:struct:`modem_chat` instance executes AT
   command scripts. Before CMUX is started it attaches directly to the
   UART pipe; afterwards it moves to DLCI 1 for initialization scripts
   and then to DLCI 2 for periodic monitoring.

#. **Modem PPP** — A :c:struct:`modem_ppp` instance wraps Zephyr IP
   packets in PPP frames and sends them through DLCI 1. In the receive
   direction it strips the PPP framing and delivers packets to the
   network stack.

The simultaneous use of two DLCI channels is the key enabler: the
modem can transfer IP data at full speed on DLCI 1 while the driver
continues to exchange AT commands on DLCI 2 in the background.

Connection lifecycle
====================

The driver is built around an internal state machine that progresses
through the following phases:

Power-on and hardware reset
----------------------------

The driver pulses the modem reset and power GPIOs (if defined in the
Device Tree) and waits for the modem to become responsive.

Initial AT configuration
------------------------

The modem chat module attaches directly to the UART pipe and runs the
modem-specific ``init_chat_script``. This script typically disables
echo, queries the IMEI, model, firmware version, and configures
unsolicited response reporting. All communication at this stage is
plain AT over UART — CMUX is not yet active.

CMUX bring-up
--------------

After the init script succeeds the driver sends the ``AT+CMUX``
command to switch the modem into multiplexed mode. The CMUX module
attaches to the UART pipe and opens DLCI 1 and DLCI 2. From this
point all communication is framed inside CMUX.

APN configuration and dialing
------------------------------

The driver attaches the modem chat to DLCI 1 and runs a dynamically
built APN script (``AT+CGDCONT``) followed by the dial script
(``ATD*99#`` or equivalent). On success the modem enters data mode
on DLCI 1.

Data connection
----------------

The modem PPP module attaches to the DLCI 1 pipe, and the modem chat
moves to DLCI 2. The driver calls ``net_if_carrier_on()`` once a
``+CEREG`` (or ``+CREG`` / ``+CGREG``) unsolicited response indicates
that the modem has registered on the network.

At this point the Zephyr network stack negotiates a PPP session over
DLCI 1 and the application can use sockets normally. Meanwhile,
periodic chat scripts on DLCI 2 monitor signal quality and
registration status.

Shutdown
---------

The driver runs a shutdown script and pulses the power-off GPIO to
cleanly power down the modem. The state machine returns to the idle
state.

Adding support for a new modem
==============================

The generic cellular driver uses per-modem configuration supplied
through Device Tree compatible bindings and associated chat scripts.
Adding a new modem requires three artifacts:

#. A **Device Tree binding** that includes the common cellular modem
   base binding.

#. **Chat scripts** defining the AT command sequences for
   initialization, dialing, periodic monitoring, and (optionally)
   shutdown.

#. A **device instantiation macro** that ties the chat scripts and
   hardware configuration together.

The driver handles all pipe plumbing, CMUX management, PPP framing,
and state machine logic automatically.

Supported modems
----------------

The following modems are already supported in
:zephyr_file:`drivers/modem/modem_cellular.c`:

* Fibocom LE250
* Quectel BG95, BG96
* Quectel EG25-G, EG800Q
* SIMCom SIM7080, A76xx
* u-blox SARA-R4, SARA-R5, LARA-R6
* Sierra Wireless HL7800
* Telit ME910G1, ME310G1, LE910C1 Thread-x, LEx10Q1
* Nordic Semiconductor nRF91 SLM
* Sequans GM02S

Each supported modem is defined using the same set of macros
(``MODEM_CHAT_SCRIPT_CMDS_DEFINE``, ``MODEM_CHAT_SCRIPT_DEFINE``,
``MODEM_CELLULAR_DEFINE_INSTANCE``, etc.). Refer to
:zephyr_file:`drivers/modem/modem_cellular.c` for complete examples
of init, dial, periodic, and shutdown chat scripts. The common base
Device Tree properties shared by all modems are documented in
:zephyr_file:`dts/bindings/modem/zephyr,cellular-modem-device.yaml`.

Out-of-tree modem
-----------------

The driver macros and data structures are exported through
:zephyr_file:`include/zephyr/drivers/modem/modem_cellular.h`,
so a completely new modem can be defined **outside** the Zephyr tree —
for example in application source — without modifying any upstream
files. This is useful for fine-tuning AT command sequences for a
specific use case, or for developing support for a new modem before
submitting it upstream.

Start by creating a Device Tree binding that includes the common base
binding, then write a driver source file using the macros from
``modem_cellular.h``. The following three files are all that is needed.

**Device Tree binding** — ``app/dts/bindings/my,modem.yaml``:

.. code-block:: yaml

   compatible: "my,modem"

   include: zephyr,cellular-modem-device.yaml

**Device Tree overlay** — ``app.overlay`` (partial):

.. code-block:: devicetree

   &uart30 {
       modem: modem {
           compatible = "my,modem";
           status = "okay";
           mdm-power-gpios = <&gpio1 13 GPIO_ACTIVE_HIGH>;
       };
   };

**Driver source** — ``app/src/my_modem.c``:

.. code-block:: c

   #include <zephyr/drivers/modem/modem_cellular.h>
   #include <zephyr/device.h>

   MODEM_CELLULAR_COMMON_CHAT_MATCHES();
   MODEM_CHAT_MATCHES_DEFINE(my_modem_unsol,
       MODEM_CELLULAR_COMMON_UNSOL_MATCHES);

   /* Init script — configure the modem, enable unsolicited LTE
    * registration notifications, then switch to CMUX.
    */
   MODEM_CHAT_SCRIPT_CMDS_DEFINE(init_chat_script_cmds,
       MODEM_CHAT_SCRIPT_CMD_RESP("ATE0",              ok_match),
       MODEM_CHAT_SCRIPT_CMD_RESP("AT+CEREG=1",        ok_match),
       MODEM_CHAT_SCRIPT_CMD_RESP("AT+CMUX=0,0,5,127", ok_match));

   MODEM_CHAT_SCRIPT_DEFINE(init_chat_script, init_chat_script_cmds,
       abort_matches, modem_cellular_chat_callback_handler, 1);

   /* Dial script — enable the radio and open data mode */
   MODEM_CHAT_SCRIPT_CMDS_DEFINE(dial_chat_script_cmds,
       MODEM_CHAT_SCRIPT_CMD_RESP("AT+CFUN=1", ok_match),
       MODEM_CHAT_SCRIPT_CMD_RESP("ATD*99#",   connect_match));

   MODEM_CHAT_SCRIPT_DEFINE(dial_chat_script, dial_chat_script_cmds,
       dial_abort_matches, modem_cellular_chat_callback_handler, 60);

   static const struct modem_cellular_vendor_config_common my_modem_vendor = {
       .scripts = {
           .init = &init_chat_script,
           .dial = &dial_chat_script,
       },
       .unsol_matches = {
           .matches = my_modem_unsol,
           .size = ARRAY_SIZE(my_modem_unsol),
       },
       .chat_delimiter = "\r",
       .chat_filter = "\n",
       .power_pulse_duration_ms = 1000,
       .reset_pulse_duration_ms = 100,
       .startup_time_ms = 5000,
       .shutdown_time_ms = 5000,
   };

   /* Macro for defining a DT instance */
   #define MY_MODEM_DEVICE(inst)                                                   \
       MODEM_DT_INST_PPP_DEFINE(inst,                                              \
           MODEM_CELLULAR_INST_NAME(ppp, inst), NULL, 1500, 64);                   \
                                                                                   \
       static const struct modem_cellular_vendor_config                            \
           MODEM_CELLULAR_INST_NAME(vendor_config, inst) = {                       \
               .common = &my_modem_vendor,                                         \
       };                                                                          \
                                                                                   \
       static struct modem_cellular_data                                           \
           MODEM_CELLULAR_INST_NAME(data, inst);                                   \
                                                                                   \
       MODEM_CELLULAR_DEFINE_AND_INIT_USER_PIPES(inst,                             \
           (user_pipe_0, 3), (user_pipe_1, 4))                                     \
                                                                                   \
       MODEM_CELLULAR_DEFINE_INSTANCE(                                             \
           inst, &MODEM_CELLULAR_INST_NAME(vendor_config, inst))

   #define DT_DRV_COMPAT my_modem
   DT_INST_FOREACH_STATUS_OKAY(MY_MODEM_DEVICE)
   #undef DT_DRV_COMPAT

The example above is minimal but enough to start a PPP connection on a generic cellular modem.
Refer to :zephyr_file:`drivers/modem/modem_cellular.c` for more complete examples.

Board-specific init script
==========================

The init, network and dial scripts are vendor-scoped (keyed to the devicetree
compatible), so configuration that differs between boards using the same modem,
for example RF tuner band routing, would otherwise require forking the vendor
driver. A board may instead register its own chat script with
:c:macro:`MODEM_CELLULAR_BOARD_INIT_DEFINE`. The script runs over the AT control
channel after CMUX is established and before APN and network configuration.
Boards that register no script add no ROM or RAM footprint.

The driver overrides the script's completion callback with the one that
advances the connect sequence, so any callback set on the script is ignored.

.. code-block:: c

   MODEM_CHAT_MATCH_DEFINE(board_init_ok_match, "OK", "", NULL);
   MODEM_CHAT_SCRIPT_CMDS_DEFINE(board_init_cmds,
       MODEM_CHAT_SCRIPT_CMD_RESP("AT+QCFG=\"rf/tuner_cfg\",0,\"12,28\"", board_init_ok_match));
   MODEM_CHAT_SCRIPT_NO_ABORT_DEFINE(board_init, board_init_cmds, NULL, 10);

   MODEM_CELLULAR_BOARD_INIT_DEFINE(DT_NODELABEL(modem), &board_init);

.. _cellular-modem-split:

State Machine Framework based cellular modem
********************************************

:kconfig:option:`CONFIG_MODEM_CELLULAR_SPLIT` selects an experimental implementation of the
generic cellular modem driver, built on the :ref:`State Machine Framework <smf>` and device
runtime power management, which it requires. It splits the driver into separate devices:

* The **core**, :zephyr_file:`drivers/modem/modem_cellular_core.c`, is the modem's own device.
  It powers the modem up, brings up CMUX and the AT command channel, switches the cellular radio
  to the level requested, and powers the modem down again. It runs nothing else on its own.
* **Feature devices** are defined from devicetree child nodes of the modem and implement the
  modem's other functions on top of the core: the PPP data call, and vendor functions such as
  GNSS or Wi-Fi scanning. A modem without a child node for a function does not build it.

Modems use the same devicetree compatibles and vendor drivers with either implementation.

Devicetree
==========

.. code-block:: devicetree

   &uart30 {
       modem: modem {
           compatible = "nordic,nrf93m1";
           zephyr,pm-device-runtime-auto;
           status = "okay";

           ppp {
               compatible = "zephyr,cellular-modem-ppp";
           };

           wifi {
               compatible = "nordic,nrf93m1-wifi";
           };
       };
   };

A :dtcompatible:`zephyr,cellular-modem-ppp` child node defines the PPP device and its PPP
network interface, and enables :kconfig:option:`CONFIG_MODEM_CELLULAR_PPP`. Without it the
modem has no network interface and the PPP modules are not built.

Power management
================

The core is powered by runtime PM references. Taking one with :c:func:`pm_device_runtime_get`
powers the modem up, and releasing the last one powers it down: the core switches the cellular
radio off, so that the modem detaches from the network, disconnects CMUX, runs the shutdown
script and powers the modem off. Once the modem has booted, the core reports
:c:enumerator:`CELLULAR_EVENT_MODEM_READY`.

Feature devices hold references on the core while they are in use. Bringing the PPP network
interface up with :c:func:`net_if_up` powers the modem up and dials the data call, and taking
it down with :c:func:`net_if_down` hangs up and lets the modem power down again, unless
something else still holds a reference.

When the core cannot bring the modem up within
:kconfig:option:`CONFIG_MODEM_CELLULAR_MAX_RECOVERIES` attempts, it powers the modem down and
reports :c:enumerator:`CELLULAR_EVENT_MODEM_FAILED`. Every reference must then be released
before a new one restarts the modem.

RF levels
=========

The core switches the cellular radio between the levels of :c:enum:`cellular_rf_level`, which
follow the ``AT+CFUN`` functionality levels of 3GPP TS 27.007. Each level can do what the levels
below it do:

.. list-table::
   :header-rows: 1

   * - Level
     - Use
     - 3GPP TS 27.007
   * - :c:enumerator:`CELLULAR_RF_LEVEL_OFF`
     - Cellular radio off, SIM powered
     - ``AT+CFUN=4``
   * - :c:enumerator:`CELLULAR_RF_LEVEL_RX_ONLY`
     - Receiver only, for scans, without transmitting or attaching
     - ``AT+CFUN=2``
   * - :c:enumerator:`CELLULAR_RF_LEVEL_FULL`
     - Full functionality, registration and data
     - ``AT+CFUN=1``

The levels cover only the cellular radio. Other functions of the modem, such as GNSS, are left
to feature devices, see :ref:`cellular-modem-split-feature-devices`.

Requests for a level are counted, and the core switches to the highest level with a request
held. Each request also holds a runtime PM reference on the core:

* :c:func:`modem_cellular_rf_request` and :c:func:`modem_cellular_rf_release` request
  :c:enumerator:`CELLULAR_RF_LEVEL_RX_ONLY` or :c:enumerator:`CELLULAR_RF_LEVEL_FULL`, without a
  data context.
* :c:func:`modem_cellular_data_request` and :c:func:`modem_cellular_data_release` request the
  data context, which also counts as a request for :c:enumerator:`CELLULAR_RF_LEVEL_FULL`. The
  core configures the data context with the APN with the radio off before switching to
  :c:enumerator:`CELLULAR_RF_LEVEL_FULL`. The APN, from
  :kconfig:option:`CONFIG_MODEM_CELLULAR_APN` or :c:func:`cellular_set_apn`, cannot change while
  a data request is held.

Holding a request does not mean the level is reached. The core reports each level it switches to
with :c:enumerator:`CELLULAR_EVENT_RF_LEVEL_CHANGED`, and :c:func:`modem_cellular_rf_level`
reads it. A switch that fails is retried every :kconfig:option:`CONFIG_MODEM_CELLULAR_RF_RETRY_MS`.
After :kconfig:option:`CONFIG_MODEM_CELLULAR_RF_MAX_RETRIES` retries of a switch up, or a failure
to configure the APN, the core reports :c:enumerator:`CELLULAR_EVENT_RF_FAILED` and falls back to
the highest level requested below the one that failed. It tries that level again on a new
request for it, or when the modem next restarts.

Requests are acted on once the modem is ready, and are kept when recovery restarts the modem.
Cellular event callbacks run on the modem workqueue, so requests and synchronous runtime PM
calls must be made from another thread.

PPP data call
=============

The PPP device holds a data request on the core while its network interface is up. Once the
modem is attached to the packet domain it dials the call with the vendor's dial script on the
PPP channel, CMUX DLCI 2. When the call ends, the device marks the interface dormant and dials
again. Failures it cannot recover from are raised as
:ref:`connectivity events <conn_mgr_docs>` on the interface:

* ``NET_EVENT_CONN_IF_NO_CONFIGURATION`` when no APN is available.
* ``NET_EVENT_CONN_IF_FATAL_ERROR`` when the core reports
  :c:enumerator:`CELLULAR_EVENT_MODEM_FAILED`, or
  :c:enumerator:`CELLULAR_EVENT_RF_FAILED` for :c:enumerator:`CELLULAR_RF_LEVEL_FULL`.

Taking the interface down and up again starts over.

.. _cellular-modem-split-feature-devices:

Feature devices
===============

A feature device reaches the core only through
:zephyr_file:`include/zephyr/drivers/modem/modem_cellular_feature.h`:

* It takes runtime PM references and RF level requests on the core, which
  :c:macro:`MODEM_CELLULAR_FEATURE_CORE` returns from its devicetree node.
* It follows the core's events with a listener added with
  :c:func:`modem_cellular_add_listener`, which also receives
  :c:macro:`MODEM_CELLULAR_LISTENER_EVENT_ATTACH_CHANGED`.
* It parses the unsolicited responses of its function on the AT command channel with a set of
  matches added with :c:func:`modem_cellular_add_unsol_matches`.
* It runs the commands of its function as chat scripts submitted with
  :c:func:`modem_cellular_submit`. Requests run one at a time on the AT command channel while
  the modem is ready, after the core's own scripts, and are cancelled when the modem stops being
  ready.

The nRF93M1 Wi-Fi driver, :zephyr_file:`drivers/wifi/nrf93m1/nrf93m1_wifi.c`, is a small
example: its network interface holds a reference on the core while it is up, and each scan
runs ``AT%WIFISCAN`` as a request, without any RF level requested.

A GNSS feature device follows the same pattern for a modem with an integrated GNSS receiver. It
switches GNSS on and off with the modem's own commands, such as ``AT+QGPS`` or ``AT+CGNSPWR``,
submitted as requests, rather than through the RF levels, which leave GNSS as it is. As a restart
of the modem loses that state, it sends its commands again after
:c:enumerator:`CELLULAR_EVENT_MODEM_READY`, and it switches GNSS off before releasing its runtime
PM reference on the core. Where GNSS and the cellular radio share an RF path, the modem
schedules them itself, and any priority between them is a modem setting the GNSS device makes.
The Telit LE910Cx GNSS driver, :zephyr_file:`drivers/gnss/gnss_telit_le910cx.c`, switches GNSS
on and off with ``AT$GPSP`` and polls the location with ``AT$GPSACP`` at the fix rate.

Vendor scripts
==============

The core runs the scripts of :c:struct:`modem_cellular_config_scripts` at fixed steps, all on the
AT command channel, CMUX DLCI 1, except for the init script, which runs on the UART, and the dial
script, which the PPP device runs. Every script must report to
:c:func:`modem_cellular_chat_callback_handler`.

* ``init`` (or the instance ``multi_init`` scripts) is required. It must leave the cellular
  radio off with the SIM powered, for example with ``AT+CFUN=4``, and end by switching the modem
  to CMUX.
* ``dial`` is required with a PPP node.
* ``periodic`` is required. It runs every
  :kconfig:option:`CONFIG_MODEM_CELLULAR_PERIODIC_SCRIPT_MS` once the modem is ready, and is the
  only check that the AT command channel still answers.
* ``rf_level`` holds a script for each level, which puts the cellular radio at exactly that
  level from any other. The scripts for :c:enumerator:`CELLULAR_RF_LEVEL_OFF` and
  :c:enumerator:`CELLULAR_RF_LEVEL_FULL` are required. Without a script for
  :c:enumerator:`CELLULAR_RF_LEVEL_RX_ONLY`, :c:enumerator:`CELLULAR_RF_LEVEL_FULL` is used in its
  place. :c:macro:`MODEM_CELLULAR_COMMON_RF_LEVEL_CHAT_SCRIPTS` and
  :c:macro:`MODEM_CELLULAR_COMMON_RF_LEVEL_SCRIPTS` define the 3GPP ``AT+CFUN=4`` and
  ``AT+CFUN=1`` scripts.
* ``sim_ready`` is optional, and runs once the SIM is ready, before the radio is first switched
  on, for example to read the IMSI.
* ``dlci_setup`` and ``shutdown`` are optional, as with the legacy driver. The ``network``
  script is not used.

The core enables ``+CMEE``, ``+CEREG`` and ``+CGEV`` reports itself, so the scripts need not.
Commands that only make sense at some levels can be made conditional on them with
:c:macro:`MODEM_CHAT_SCRIPT_CMD_RESP_COND` and the run checks
:c:func:`modem_cellular_run_check_rf_full`, :c:func:`modem_cellular_run_check_rf_not_full`,
:c:func:`modem_cellular_run_check_rf_rx` and :c:func:`modem_cellular_run_check_rf_off`, which
needs :kconfig:option:`CONFIG_MODEM_CHAT_COMMANDS_CONDITIONAL`. For example, the nRF93M1 periodic
script only queries the serving cell while registering:

.. code-block:: c

   MODEM_CELLULAR_COMMON_RF_LEVEL_CHAT_SCRIPTS(10);

   MODEM_CHAT_SCRIPT_CMDS_DEFINE(periodic_chat_script_cmds,
       MODEM_CHAT_SCRIPT_CMD_RESP_COND("AT", ok_match, modem_cellular_run_check_rf_not_full),
       MODEM_CHAT_SCRIPT_CMD_RESP_COND("AT%BCINFO=0,4,0,1", ok_match,
                                       modem_cellular_run_check_rf_full));

   MODEM_CHAT_SCRIPT_DEFINE(periodic_chat_script, periodic_chat_script_cmds,
       abort_matches, modem_cellular_chat_callback_handler, 4);

   static const struct modem_cellular_vendor_config_common my_modem_vendor = {
       .scripts = {
           .init = &init_chat_script,
           .dial = &dial_chat_script,
           .periodic = &periodic_chat_script,
           MODEM_CELLULAR_COMMON_RF_LEVEL_SCRIPTS,
       },
       /* Remaining members as with the legacy driver */
   };

The ``zephyr,cellular-modem-ppp`` child node replaces :c:macro:`MODEM_CELLULAR_PPP_DEFINE`,
which defines nothing with this implementation, so a vendor driver can support both
implementations with the same instance macro.

Configuration
=============

Besides the options shared with the legacy driver:

* :kconfig:option:`CONFIG_MODEM_CELLULAR_SIM_TIMEOUT_MS` bounds the wait for the SIM after boot.
* :kconfig:option:`CONFIG_MODEM_CELLULAR_RF_RETRY_MS` and
  :kconfig:option:`CONFIG_MODEM_CELLULAR_RF_MAX_RETRIES` control the retries of RF level
  switches.
* :kconfig:option:`CONFIG_MODEM_CELLULAR_STATS` counts failures, recoveries, deregistrations and
  outages, read with :c:func:`cellular_get_stats`.
* :kconfig:option:`CONFIG_MODEM_CELLULAR_SHELL` provides the ``cellular`` shell command.

The :zephyr:code-sample:`cellular_control` sample shows the core controlled directly, and the
PPP network interface bringing the modem up on its own.

.. doxygengroup:: modem_cellular_feature

.. _cmux-power-saving:

CMUX Power Saving
*****************

The 3GPP TS 27.010 specifies a power saving mechanism for CMUX which can be used in
Zephyr when the modem supports it.

The power saving mechanism is covered in the following sections on the specification:

* 5.2.5 Inter-frame Fill
* 5.4.6.3.2 Power Saving Control (PSC) message
* 5.4.7 Power Control and Wake-up Mechanisms

The power saving mechanism allows runtime power management for the UART device
used by the CMUX module. When there is no data to be sent or received on any
DLCI channel, the CMUX module will enter the idle state after a configurable
timeout. In the idle state, the CMUX module will send a Power Saving Control message to the
modem, requesting it to enter a low power state. The CMUX module may then
close the pipe device, allowing the UART device to be powered down if
runtime power management is enabled.

When data is to be sent or received on any DLCI channel, the CMUX module
will exit the idle state and wakes the modem up by sending flag characters
until it receives a flag character from the modem.

For modems that drive sleep and wake from a hardware line outside CMUX
rather than via the in-band protocol, the ``cmux-no-powersave-handshake``
property opts out of the handshake on both halves. On entry CMUX skips
the PSC frame exchange and transitions directly to power save. On exit
CMUX skips the flag-character exchange and transitions directly to
connected once the pipe is re-opened. The next outgoing frame
re-synchronises framing on its own.

Some modems allow UART to be powered down only when the DTR (Data Terminal Ready)
signal is de-asserted. In this case, a UART device with DTR support can be used
with the CMUX module to control the DTR signal based on the power state of the UART.

Waking up on incoming data when UART is powered down requires a modem that supports
RING signal to wake up the host.
The RING signal is handled by the modem driver and it opens the pipe device when
the RING signal is detected, allowing the CMUX module to wake up the modem and
process incoming data.

The :zephyr_file:`subsys/modem/modem_cmux.c` module implements the power saving mechanism using the following state machine.

.. image:: images/cmux_state_machine.svg
        :alt: CMUX state machine when using power saving
        :align: center

Within a connected state, ``modem_cmux_process_received_byte()`` is required to reply repeated flag characters as described in 5.2.5 Inter-frame Fill at the specification.
Idle timer is kept running and cleared on every sent or received frame. Timer expiry will initiate transitioning to power saving modes.

Within the POWERSAVE state all DLC pipes remain open but the pipe towards UART is blocked or closed, so all data is buffered within CMUX ringbuffers to wait for waking up.
Within this state, repeated flag characters are also replied to allow remote end proceed with wake-up procedure as described in 5.4.7.
If pipe is closed, it allows UART device to be powered down if runtime power management is enabled.

When idle timer expires on CONNECTED state, CMUX state machine blocks all DLC pipes and sends PSC command for remote end to initiate transitioning to POWERSAVE state.
When PSC command is replied, CMUX transitions to POWERSAVE mode.

When within the CONNECTED state, the remote end may send a PSC command to initiate the transitioning to power saving mode. CMUX blocks all DLC pipes and sends a PSC response.
When TX buffers are emptied, CMUX enters the POWERSAVE state.

When any of DLC pipes try to transmit data during POWERSAVE state, CMUX buffers it and moves to WAKEUP state that initiates wake-up procedure as specified in 5.4.7 by sending repeated stream of flag characters.
Remote end replies the flag characters to indicate it is ready to receive data. CMUX then stops sending flag characters and moves back to CONNECTED state, resuming normal operation.

The CMUX power saving mechanism can be configured using the following Device Tree properties:

.. code-block:: yaml

  cmux-enable-runtime-power-save:
    type: boolean
    description: Enable runtime power saving using CMUX PSC commands.
                 This requires modem to support CMUX and PSC commands while keeping the data
                 connection active.
  cmux-close-pipe-on-power-save:
    type: boolean
    description: Close the modem pipe when entering power save mode.
                When runtime power management is enabled, this closes the UART.
                This requires modem to support waking up the UART using RING signal.
  cmux-idle-timeout-ms:
    type: int
    description: Time in milliseconds after which CMUX will enter power save mode.
    default: 10000


Example Device Tree setup for CMUX with power saving:

.. code-block:: devicetree

  &uart1 {
    status = "okay";
    zephyr,pm-device-runtime-auto;

    uart_dtr: uart-dtr {
      compatible = "zephyr,uart-dtr";
      dtr-gpios = <&interface_to_nrf9160 4 GPIO_ACTIVE_LOW>;
      status = "okay";
      zephyr,pm-device-runtime-auto;

      modem: modem {
        compatible = "nordic,nrf91-slm";
        status = "okay";
        mdm-ring-gpios = <&interface_to_nrf9160 5 (GPIO_PULL_UP | GPIO_ACTIVE_LOW)>;
        zephyr,pm-device-runtime-auto;
        cmux-enable-runtime-power-save;
        cmux-close-pipe-on-power-save;
        cmux-idle-timeout-ms = <5000>;
      };
    };
  };

The above example shows a UART device with DTR support being used by a modem that supports CMUX and PSC commands. The DTR signal is used to control the power state of the UART.
The RING signal from the modem is used to wake up the modem subsystem when it is powered down.
