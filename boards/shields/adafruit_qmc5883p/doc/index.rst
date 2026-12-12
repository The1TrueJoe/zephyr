.. _adafruit_qmc5883p:

Adafruit QMC5883P Shield
########################

Overview
********

The `Adafruit QMC5883P Triple Axis Magnetometer`_ breakout carries a
`QST QMC5883P`_ three-axis magnetometer and two STEMMA QT connectors.

Requirements
************

This shield can be used with boards which provide an I2C connector, for
example STEMMA QT or Qwiic connectors.
The target board must define a ``zephyr_i2c`` node label.
See :ref:`shields` for more details.

Pin Assignments
===============

+--------------+----------------------+
| Shield Pin   | Function             |
+==============+======================+
| SDA          | QMC5883P I2C SDA     |
+--------------+----------------------+
| SCL          | QMC5883P I2C SCL     |
+--------------+----------------------+

See :dtcompatible:`qst,qmc5883p` for documentation on devicetree settings.

Programming
***********

Set ``--shield adafruit_qmc5883p`` when you invoke ``west build``. For example
when running the :zephyr:code-sample:`magn_polling` magnetometer sample:

.. zephyr-app-commands::
   :zephyr-app: samples/sensor/magn_polling
   :board: adafruit_qt_py_rp2040
   :shield: adafruit_qmc5883p
   :goals: build

.. _Adafruit QMC5883P Triple Axis Magnetometer:
   https://learn.adafruit.com/adafruit-qmc5883p-triple-axis-magnetometer

.. _QST QMC5883P:
   https://www.qstcorp.com/
