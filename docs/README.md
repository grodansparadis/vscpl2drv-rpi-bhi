# vscpl2drv-rpi-bhi

<img src="images/logo_100.png" alt="VSCP logo" width="100">

**vscpl2drv-rpi-bhi** is a VSCP Level II driver for Bosch's BHI260AP and BHI360 smart sensors on the I²C or SPI bus. It loads Bosch's firmware into the chips and sends the acceleration, the angular rate, the pitch and roll, and, with auxiliary sensors on the chip's own bus, the magnetic flux density, the heading, the temperature, the pressure, the humidity and the gas resistance as VSCP measurement events.

* Raspberry Pi with 32-bit (armhf) or 64-bit (arm64) Raspberry Pi OS, and any other Linux computer with I²C or SPI.
* Uses the kernel's i2c-dev and spidev interfaces: no wiringPi, pigpio or other library, and no root rights.
* Finds the sensors on I²C by itself, at addresses 0x28 and 0x29 on every bus, and checks the product and chip ids.
* Uploads Bosch's firmware to each chip (installed with the driver), or a firmware you choose, and loads it again if the chip loses it.
* Sixteen measurements, the averages of the samples since the last reading, each with its own sensor index, and its own GUID if you want.
* The acceleration with or without the gravity, the ranges of the accelerometer and the gyroscope, the sample rate, and a declination for the heading.
* Reports at the interval you set.
* Any measurement class: CLASS1.MEASUREMENT (float, string or normalized integer), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR.
* A sensor that stops answering is reported with CLASS1.ERROR.

The driver is loaded by the [VSCP daemon](https://github.com/grodansparadis/vscp), [VSCP Works](https://github.com/grodansparadis/vscp-works-qt) or any other program that uses the [VSCP Level II driver API](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

* Driver version: ${/var/driver-name} ${/var/document-version}
* Document created: ${/var/creation-time}
* Source code: [GitHub](https://github.com/grodansparadis/vscpl2drv-rpi-bhi)
* Manual as PDF: [vscpl2drv-rpi-bhi.pdf](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/releases/download/docs-latest/vscpl2drv-rpi-bhi.pdf)

## The chips

| Chip | Product id | Chip id | I²C address | Bosch's code |
|------|------------|---------|-------------|--------------|
| [BHI260AP](https://www.bosch-sensortec.com/en/products/smart-sensor-systems/bhi260ap) | 0x89 | not 0x7A | 0x28 or 0x29, or SPI | [BHI2xy Sensor API](https://github.com/boschsensortec/BHI2xy_SensorAPI) v1.6.0 |
| [BHI360](https://www.bosch-sensortec.com/en/products/smart-sensor-systems/bhi360) | 0x89 | 0x7A | 0x28 or 0x29, or SPI | [BHI360 Sensor API](https://github.com/boschsensortec/BHI360_SensorAPI) v2.3.1 |

Both are a 6-axis IMU (a 16-bit accelerometer and gyroscope) and a 32-bit microcontroller (Synopsys ARC) in one package. The microcontroller runs a firmware that is uploaded to its RAM after each reset: Bosch's firmware has the fusion (BSX), and reads sensors connected to the chip's auxiliary bus (a magnetometer such as the BMM150 or BMM350, a barometer such as the BMP390 or BMP58x, or a BME688), when it is built for them. The firmware's results are "virtual sensors" (acceleration, gravity, orientation, temperature, ...), which the host turns on at a sample rate and reads from a FIFO. The BHI260AP is also known for its self-learning AI (KLIO) and swim features, which this driver does not use. The driver runs both chips with Bosch Sensortec's own Sensor APIs.

[filename](./bottom-copyright.md ':include')
