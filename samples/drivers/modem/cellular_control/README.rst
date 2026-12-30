.. zephyr:code-sample:: cellular_control
   :name: Cellular modem state machine driver
   :relevant-api: cellular_interface modem_cellular_backend

   Control a cellular modem directly, then let its network interface bring it up by itself.

Overview
********

This sample uses the cellular modem driver built on the State Machine Framework,
:kconfig:option:`CONFIG_MODEM_CELLULAR_SPLIT`, in two phases, with the modem fully powered down in
between.

The first phase controls the modem directly through its core device, only using the PPP network
interface once the modem is registered:

#. Powers the modem up by taking a runtime PM reference on it with
   :c:func:`pm_device_runtime_get`.
#. Waits for :c:enumerator:`CELLULAR_EVENT_MODEM_READY`, then prints the modem and SIM identity.
   The cellular radio is still off at this point.
#. Selects the APN from the home network in the SIM's IMSI, from a short example table, falling
   back to :kconfig:option:`CONFIG_MODEM_CELLULAR_APN`, and sets it with
   :c:func:`cellular_set_apn`. An empty APN has the network select the default APN of the
   subscription.
#. Requests the data context with :c:func:`modem_cellular_data_request`, which configures the
   data context with the APN and switches LTE on, then waits for the modem to register with the
   network.
#. On a board with a ``zephyr,wifi`` chosen node, scans for Wi-Fi access points with the modem's
   Wi-Fi network interface, brought up with :c:func:`net_if_up` and requesting
   :c:macro:`NET_REQUEST_WIFI_SCAN`, then taken down with :c:func:`net_if_down`. The scan runs
   between the modem's own commands, waiting for the cellular connection to be idle.
#. Brings the PPP network interface up with :c:func:`net_if_up`, which dials the data call on the
   registered modem, resolves :kconfig:option:`CONFIG_SAMPLE_DNS_HOSTNAME` with the DNS servers
   PPP negotiates, then takes the interface down with :c:func:`net_if_down`. The interface holds
   its own data context request, so the modem stays registered while the sample holds its
   request.
#. Releases the data context with :c:func:`modem_cellular_data_release` and powers the modem down
   with :c:func:`pm_device_runtime_put`, which switches LTE off before the modem is shut down.

On a board with a ``zephyr,wifi`` chosen node, the sample scans for Wi-Fi access points again
between the phases. The interface powers the modem up while it is up, without switching the
cellular radio on, and the sample waits for the modem to power down again once it is down.

On a board with a ``gnss`` devicetree alias, the sample then searches for a GNSS fix with the
modem's GNSS receiver, a feature device of the modem. It resumes the GNSS device with
:c:func:`pm_device_runtime_get`, which powers the modem up and switches the receiver on without
switching the cellular radio on, and prints the location published while it waits for a fix, for
up to :kconfig:option:`CONFIG_SAMPLE_GNSS_TIMEOUT_S` seconds. It then suspends the device with
:c:func:`pm_device_runtime_put`, which switches the receiver off, and waits for the modem to power
down again.

The second phase only brings the PPP network interface up with :c:func:`net_if_up`. The driver
then powers the modem up, switches LTE on with the APN set in the first phase and dials the
data call by itself. Once PPP has negotiated an IPv4 address, the sample resolves
:kconfig:option:`CONFIG_SAMPLE_DNS_HOSTNAME` again, then keeps the call up for
:kconfig:option:`CONFIG_SAMPLE_CONNECTED_TIME_S` seconds, then takes the interface down with
:c:func:`net_if_down`, which hangs up and powers the modem down again. See
:zephyr:code-sample:`cellular-modem` for a sample that uses the interface for traffic.

Requirements
************

A board with a cellular modem whose vendor driver supports
:kconfig:option:`CONFIG_MODEM_CELLULAR_SPLIT`, referenced by the ``modem`` devicetree alias, and a
SIM card. The sample runs on the :zephyr:board:`nrf93m1dk`.

The PPP network interface is defined from a ``zephyr,cellular-modem-ppp`` child node of the
modem, which the sample's ``app.overlay`` adds to the node labelled ``modem``. The
:zephyr:board:`nrf93m1dk` defines that node itself, along with a ``nordic,nrf93m1-wifi`` child
node, which defines the Wi-Fi network interface the modem scans with, and is its ``zephyr,wifi``
chosen node.

The GNSS device is defined from a child node of the modem, such as a
:dtcompatible:`telit,le910cx-gnss` node, referenced by the ``gnss`` alias. The node needs the
``zephyr,pm-device-runtime-auto`` property, so that the GNSS device stays suspended, and the modem
powered down, until the sample resumes it:

.. code-block:: devicetree

   / {
       aliases {
           gnss = &modem_gnss;
       };
   };

   &modem {
       modem_gnss: gnss {
           compatible = "telit,le910cx-gnss";
           zephyr,pm-device-runtime-auto;
       };
   };

Building and Running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/modem/cellular_control
   :board: nrf93m1dk/nrf54l15/cpuapp
   :goals: build flash
   :compact:

Set :kconfig:option:`CONFIG_MODEM_CELLULAR_APN` to the APN of the SIM card's network if it is
not in the sample's table and the network does not provide a default APN.
