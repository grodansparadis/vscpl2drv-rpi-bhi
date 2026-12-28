# Changes in vscpl2drv-rpi-bhi

Every change that goes into a release is listed here, newest release first.
Add each change under **Unreleased** when it is made. When a release is
tagged, rename **Unreleased** to the version and date, and start a new
**Unreleased** section above it.

## Unreleased

- Docs: link to the documentation at the top of the README
- vscp library b77097bc: VSCP event dates read from JSON and XML were one month late, and the legacy JSON key `vscpObId` is read
## v2026.12.3-alpha - 2026-12-22

First alpha: tested with simulated sensors only, not yet on a Raspberry Pi with a real sensor.

- First version of the driver: runs Bosch BHI260AP and BHI360 smart sensors on Linux I²C and SPI buses (Raspberry Pi 32-bit and 64-bit and other Linux computers) and sends the acceleration, angular rate, pitch and roll, and with auxiliary sensors the magnetic flux density, heading, temperature, pressure, humidity and gas resistance as VSCP measurement events.
- The chips are run with Bosch Sensortec's BHI2xy Sensor API v1.6.0 and BHI360 Sensor API v2.3.1, fetched by CMake (BSD-3-Clause, their licenses installed with the driver); Bosch's firmware images from them are installed with the driver, uploaded to each chip, and uploaded again when a chip loses its firmware.
- The angular rate is sent as a frequency (VSCP has no type for angular velocity): rpm (unit 3) by default, or Hz (unit 0).
- The firmware, sample rate, total or linear acceleration, accelerometer and gyroscope ranges and declination for each sensor; the averages of all samples since the last reading.
- Autodetection on all I²C buses, sensors listed in the configuration (also on SPI), temperature correction, all measurement classes and codings, a sensor index, zone, subzone and GUID for each measurement, and CLASS1.ERROR for a sensor that stops answering or loses its firmware.
- Simulated chips that take the firmware upload and the commands of Bosch's code for tests without hardware, and tests that load the driver through the Level II driver API.
- Docsify manual, man page, Debian packages and CI builds for Linux x86-64 and Raspberry Pi arm64 and armhf.
