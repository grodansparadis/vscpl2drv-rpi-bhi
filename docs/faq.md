# FAQ

## The driver does not start: "No BHI260AP or BHI360 found"

* Check that I²C is on: `ls /dev/i2c-*` must list devices (see [Install the driver](./install.md#turn-on-i2c)).
* Check the wiring, and that the board has power. `i2cdetect -y 1` (package i2c-tools) must show `28` or `29`.
* Run the driver with `"debug" : true` and `"console-log-level" : "debug"`: the log tells which buses were looked at.
* A sensor on SPI is not looked for: list it in `sensors`.
* List the sensor in `sensors`: a listed sensor is used even if it does not answer at start.

## "cannot read its firmware ..."

The firmware file is not there. The driver's package installs Bosch's firmware in */usr/local/share/vscpl2drv-rpi-bhi/firmware*; check `firmware` and `firmware-folder`, and that the user that runs the driver can read the file.

## "the firmware upload of ... failed" or "does not boot the firmware"

* The file is not a firmware image for the chip (Bosch's API checks its magic number; the chip checks the rest). A BHI260AP firmware does not run on a BHI360, and the other way round.
* The bus is unreliable: long wires, weak pull-up resistors, or a too fast SPI clock (`spi-speed`).

## The first reading takes long

The firmware is uploaded first: about 10 s for 100 KB over I²C at the Raspberry Pi's default 100 kHz. Set the bus to 400 kHz (`dtparam=i2c_arm_baudrate=400000`), or use SPI. While a firmware is uploaded the driver's other sensors wait.

## A measurement is missing

The firmware has no virtual sensor for it: the log lists the ones it has when the chip is set up. The magnetic flux density and the heading need a firmware for an auxiliary magnetometer (as *BHI260AP_aux_BMM150.fw*), the temperature, pressure, humidity and gas resistance one for the sensor that has them, connected to the chip's auxiliary bus.

## "Failed to open /dev/i2c-1: Permission denied"

The user that runs the driver is not in the **i2c** group (or **spi** for `/dev/spidev*`):

```bash
sudo usermod -aG i2c,spi vscp
```

Then restart the daemon (or log in again).

## "is not a BHI260AP or BHI360 (product id 0x..)"

Another chip answers at the address (a BNO055, for one, also answers at 0x28 and 0x29). Check with `i2cdetect` what is on the bus, and the `address` in `sensors`. Autodetection leaves such chips alone (the log has them at the debug level).

## "is not a BHI360 (chip id 0x..: a BHI260)"

The `chip` in `sensors` is not the chip that answers. Use `"chip" : "auto"`, or the right one.

## Can I use a BHI260AB or BHA260AB?

They use the same Sensor API as the BHI260AP, but their own firmware, which Bosch does not publish. With such a firmware (`"firmware" : "/path/to/it.fw"`, `"chip" : "bhi260ap"`) the driver may work with them; it has not been tried.

## The heading is wrong, or drifts

* The magnetometer is not calibrated yet: the fusion calibrates it while the chip is moved (a figure of eight in the air helps).
* Iron, motors, speakers and wires with currents near the magnetometer disturb the Earth's field. Mount the sensor away from them.
* The heading is from magnetic north: set `declination` for true north.

## Why is the angular rate in rpm?

VSCP has no measurement type for angular velocity, so the driver sends it as a frequency, which VSCP has: revolutions per minute (unit 3) by default, or revolutions per second (Hz, unit 0) with `"angular-rate-unit" : "Hz"`. In °/s it is rpm × 6, or Hz × 360.

## Does it use the KLIO, swim, step counter or other features of the firmware?

No. The driver reads the measurements of the table in [Events](./using.md#the-measurements).

## Can I use two sensors on one bus?

Yes: one at 0x28 and one at 0x29 on I²C, and one on each chip select on SPI. Each sensor found gets its own sensor indexes (0-7, 8-15, ...). CLASS1.MEASUREMENT has room for one sensor only: with more, use a class with room for more sensor indexes, see [Finding the sensors](./configure.md#finding-the-sensors).

## Does it read other sensors, such as the BNO055?

No: the BNO055 has its own driver, vscpl2drv-rpi-bno055. There are drivers for Bosch's IMUs (vscpl2drv-rpi-bmi08x, -bmi160, -bmi270 and -bmi323), accelerometers (-bma) and magnetometers (-bmm) too.

## Does it work on other computers than the Raspberry Pi?

Yes, on any Linux computer with I²C (i2c-dev) or SPI (spidev), such as BeagleBone, Orange Pi or Rock Pi boards.

## Where do I find the VSCP level II driver API specification?

[Here](https://grodansparadis.github.io/vscp-doc-spec/#/./vscp_driver_interfaces).

## Which license is used?

The driver code is released under the MIT license. The documentation is licensed under Creative Commons BY 4.0. Bosch's Sensor APIs and firmware are licensed under BSD-3-Clause.

[filename](./bottom-copyright.md ':include')
