# vscpl2drv-rpi-bhi

![License](https://img.shields.io/badge/license-MIT-blue.svg)
[![Linux](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-linux.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-linux.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi arm64](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-raspberry-pi-arm64.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-raspberry-pi-arm64.yml?query=branch%3Amain+is%3Asuccess)
[![Raspberry Pi armhf](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-raspberry-pi-armhf.yml/badge.svg?branch=main)](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/actions/workflows/build-raspberry-pi-armhf.yml?query=branch%3Amain+is%3Asuccess)
[![Project Status: Active](https://www.repostatus.org/badges/latest/active.svg)](https://www.repostatus.org/#active)

<img src="./logo.png" width="100">

**Documentation:** <https://grodansparadis.github.io/vscpl2drv-rpi-bhi/>

  * **Available for**: Linux (Raspberry Pi 32-bit and 64-bit, and other Linux computers with I²C or SPI)
  * **Driver**: libvscpl2drv-rpi-bhi.so

## Introduction

A VSCP Level II driver for Bosch's BHI260AP and BHI360 smart sensors on the I²C or SPI bus. These chips are an IMU (accelerometer and gyroscope) with a microcontroller that runs Bosch's firmware: it fuses the sensors, and also reads sensors on the chip's own auxiliary bus, such as a magnetometer, a barometer or a BME688. The chip has no firmware of its own: the driver uploads Bosch's firmware into it, boots it, turns on the firmware's "virtual sensors" and reads their samples from the chip's FIFO. Every reading it sends the averages of the samples as VSCP measurement events.

* **Sixteen measurements**: acceleration along x, y and z (m/s², with or without the gravity), angular rate about x, y and z (rpm, or revolutions per second), and pitch and roll (degree or radian) from the chip alone; with a firmware for an auxiliary magnetometer the magnetic flux density along x, y and z (tesla) and the heading; with auxiliary environment sensors the temperature, pressure, humidity and gas resistance. Each has its own sensor index and, if you want, its own GUID.
* **Bosch's code and firmware**: the chips are run with Bosch Sensortec's own [BHI2xy Sensor API](https://github.com/boschsensortec/BHI2xy_SensorAPI) (BHI260AP) and [BHI360 Sensor API](https://github.com/boschsensortec/BHI360_SensorAPI) (BHI360), and Bosch's firmware images from them are installed with the driver.
* **Firmware**: Bosch's firmware for the chip alone by default; another of Bosch's images (for auxiliary sensors), or your own, for each sensor.
* **I²C and SPI**: addresses 0x28 and 0x29 on every `/dev/i2c-*` bus are looked at; sensors on SPI, and sensors with their own settings, are listed in the configuration.
* **Any measurement class**: CLASS1.MEASUREMENT (float, string or normalized), CLASS1.MEASUREMENT32/64, CLASS1.MEASUREZONE, CLASS2.MEASUREMENT_FLOAT or CLASS2.MEASUREMENT_STR; temperature in °C, K or °F.
* **Errors**: a sensor that stops answering, or loses its firmware (a power dip), is reported with CLASS1.ERROR, and its firmware is loaded again when it answers.
* **No libraries**: the kernel's i2c-dev and spidev interfaces are used directly (no wiringPi or pigpio), and no root rights are needed, only the `i2c` and `spi` groups.
* `"device" : "simulate:0,0,1,0,0,30"` gives a chip in memory that takes the firmware upload and the commands of Bosch's code, to try the driver without hardware.

VSCP has no measurement type for angular velocity, so the angular rate is sent as a [frequency](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement?id=type9), in revolutions per minute (unit 3) or per second (Hz, unit 0): 1 rpm is 6 °/s.

Bosch publishes firmware for the BHI260AP and the BHI360. The BHI260AB and BHA260AB use the same Sensor API but other firmware, which Bosch does not publish; with such a firmware file of your own the driver may work with them, but that has not been tried.

The driver has been tested with simulated sensors only, not yet with a real BHI260AP or BHI360.

## Documentation

The manual is at <https://grodansparadis.github.io/vscpl2drv-rpi-bhi> and [as a PDF](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/releases/download/docs-latest/vscpl2drv-rpi-bhi.pdf). The sources are in the [docs](./docs) folder.

## Install

Install with apt from the VSCP apt repository, <https://apt.vscp.org> (see [Install the driver](https://grodansparadis.github.io/vscpl2drv-rpi-bhi/#/./install)), or download the Debian package for your computer (arm64 for 64-bit Raspberry Pi OS, armhf for 32-bit, amd64 for a PC) from the [releases](https://github.com/grodansparadis/vscpl2drv-rpi-bhi/releases) and install it with `sudo apt install ./vscpl2drv-rpi-bhi_x.y.z_arm64.deb`. Turn on I²C (or SPI) with `raspi-config`.

## Build

```bash
sudo apt install build-essential cmake libssl-dev libexpat1-dev pandoc
./build-unix.sh
```

Everything else (the VSCP code, spdlog, nlohmann/json and Bosch's Sensor APIs with their firmware) is fetched by CMake. `ctest --test-dir build` runs the tests. See [docs/build.md](./docs/build.md), which also shows how to cross-compile for the Raspberry Pi.

## Other sources of information

 * The VSCP site - https://www.vscp.org
 * The VSCP document site - https://docs.vscp.org/
 * VSCP discussions - https://github.com/grodansparadis/vscp/discussions

## License

The driver code is released under the [MIT license](./LICENSE). The documentation is licensed under Creative Commons BY 4.0.

The driver includes Bosch Sensortec's BHI2xy and BHI360 Sensor APIs, and its package Bosch's firmware images from them, which are licensed under BSD-3-Clause; their licenses are installed with the driver (*share/doc/vscpl2drv-rpi-bhi/LICENSE.BHI2xy_SensorAPI* and *LICENSE.BHI360_SensorAPI*).
