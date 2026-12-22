# Events and wiring

## Wiring on a Raspberry Pi

The BHI260AP and BHI360 are small LGA chips: use a board with the chip, such as Bosch's shuttle boards (Application Board 3.0 and Shuttle Board 3.0) or a breakout board, and check in its documentation that its supply and its I/O levels take 3.3 V, and how its I²C address and interface are set.

On I²C:

| Board | Raspberry Pi pin | Signal |
|-------|------------------|--------|
| VDD / VDDIO | 1 (3.3 V) | Power, if the board takes 3.3 V. |
| GND | 6 | Ground |
| SDA | 3 (GPIO 2) | I²C1 SDA (`/dev/i2c-1`) |
| SCL | 5 (GPIO 3) | I²C1 SCL |
| HSDO | GND or 3.3 V | The I²C address: 0x28 low, 0x29 high (on most boards a jumper or a pad). |
| HIRQ, RESETN | not connected | Not used: the driver reads the chip's status over the bus. |

On SPI, SCK to pin 23 (GPIO 11), SDI (MOSI) to pin 19 (GPIO 10), SDO (MISO) to pin 21 (GPIO 9) and CSB to pin 24 (CE0, `/dev/spidev0.0`) or 26 (CE1, `/dev/spidev0.1`). See the board's documentation for how it is set to SPI.

The Pi has pull-up resistors on pins 3 and 5. Two chips can share an I²C bus, at 0x28 and 0x29. The firmware upload is faster with the bus at 400 kHz: `dtparam=i2c_arm_baudrate=400000` in *config.txt* (see [Install the driver](./install.md#turn-on-i2c)).

### Mounting the sensor

The pitch, roll and heading are those of the chip, so mount the board firmly on what it is to measure, with the chip's x axis forward: a chip lying face up reads 0 g on x and y and +1 g on z, with pitch and roll 0°. Keep a magnetometer away from iron, motors and wires with currents, which disturb the heading.

## The measurements

When the driver has uploaded the firmware and booted it, it turns on the virtual sensors it reads at `rate` and reads the chip's FIFO ten times a second. Every `interval` seconds it sends, for each sensor, the averages of the samples since the last reading, of the virtual sensors the firmware has:

| Measurement | Type | Unit | Index | Virtual sensor |
|-------------|------|------|-------|----------------|
| Acceleration x | 33 | m/s² (0) | 0 | Accelerometer corrected (4), or linear acceleration (31) with `"acceleration" : "linear"` |
| Acceleration y | 33 | m/s² (0) | 1 | |
| Acceleration z | 33 | m/s² (0) | 2 | |
| Angular rate x | 9 (frequency) | rpm (3) or Hz (0) | 0 | Gyroscope corrected (13), in °/s ÷ 6 (rpm) or ÷ 360 (Hz) |
| Angular rate y | 9 (frequency) | rpm (3) or Hz (0) | 1 | |
| Angular rate z | 9 (frequency) | rpm (3) or Hz (0) | 2 | |
| Flux density x | 22 | tesla (0) | 0 | Magnetometer corrected (22): an auxiliary magnetometer |
| Flux density y | 22 | tesla (0) | 1 | |
| Flux density z | 22 | tesla (0) | 2 | |
| Pitch | 30 | degree (1) or radian (0) | 3 | Of the gravity (28), or of the acceleration if the firmware has no gravity sensor |
| Roll | 30 | degree (1) or radian (0) | 4 | |
| Heading | 30 | degree (1) or radian (0) | 5 | Orientation (43): 0° to 360°, clockwise from magnetic north, plus `declination`. Needs a magnetometer. |
| Temperature | 6 | °C (1), K (0) or °F (2) | 6 | Temperature (128): an auxiliary sensor, minus `temperature-correction` |
| Pressure | 7 | Pa (0) | 7 | Barometer (129): an auxiliary sensor |
| Humidity | 35 | %RH (0) | 7 | Humidity (130): an auxiliary sensor |
| Gas resistance | 47 | Ω (0) | 7 | Gas (131): a BME688 |

The pitch and roll are worked out from the averaged gravity as in the drivers for Bosch's IMUs: pitch = atan2(-x, √(y² + z²)) and roll = atan2(y, z). The gravity is the fusion's: unlike the acceleration, it stays steady when the chip moves. The headings are averaged as directions (the average of 359° and 1° is 0°).

VSCP has no measurement type for angular velocity. A rate of turn is a frequency (turns per unit of time), so it is sent as [type 9, frequency](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement?id=type9): 60 rpm, or 1 Hz, is one full turn a second (360 °/s). The angular rate and flux density measurements have the same indexes as the accelerations, and the pressure, humidity and gas resistance the same index: they are told apart by their type.

The chip is reset and set up with Bosch Sensortec's [BHI2xy Sensor API](https://github.com/boschsensortec/BHI2xy_SensorAPI) or [BHI360 Sensor API](https://github.com/boschsensortec/BHI360_SensorAPI): the reset, the firmware upload and boot, the list of the firmware's virtual sensors, their ranges and rates, and the FIFO. The samples are decoded as the Sensor APIs' documents give them: the vectors in steps of their range / 32768, the heading in steps of 360° / 32768, the temperature in 1/100 °C, the pressure in 1/128 Pa.

### Measurement events

The class and its data depend on `vscp-class`:

| `vscp-class` | Class | Data |
|--------------|-------|------|
| 10 (default) | [CLASS1.MEASUREMENT](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement) | Byte 0: coding, unit and sensor index (0-7). Bytes 1-: the value as a float, a string or a normalized integer (`coding`). |
| 60 | [CLASS1.MEASUREMENT64](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement64) | The value as a double. |
| 65 | [CLASS1.MEASUREZONE](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurezone) | Byte 0: index, byte 1: zone, byte 2: subzone, bytes 3-: the value as a normalized integer. |
| 70 | [CLASS1.MEASUREMENT32](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.measurement32) | The value as a float. |
| 1040 | [CLASS2.MEASUREMENT_STR](https://grodansparadis.github.io/vscp-doc-spec/#/./class2.measurement_str) | Byte 0: index, byte 1: zone, byte 2: subzone, byte 3: unit, bytes 4-: the value as a string. |
| 1060 | [CLASS2.MEASUREMENT_FLOAT](https://grodansparadis.github.io/vscp-doc-spec/#/./class2.measurement_float) | Byte 0: index, byte 1: zone, byte 2: subzone, byte 3: unit, bytes 4-11: the value as a double. |

All multi-byte values are sent MSB first. CLASS1.MEASUREMENT has room for sensor index 0-7 only (the three lowest bits are used). CLASS1.MEASUREMENT32 and 64 have no index or unit: tell the measurements apart by type and `guid-id`, and the values are then in the units given.

A value as a normalized integer (`"coding" : "normalized"`, and class 65) has up to seven significant digits; with class 65 it gets fewer if it does not fit in three bytes. The driver codes it itself, negative values included.

### Examples

A chip lying flat: acceleration z (index 2) is 1 g, 9.80665 m/s², as CLASS1.MEASUREMENT with float coding (the default):

```
class 10, type 33, data A2,41,1C,E8,0A
```

0xA2 is float coding (101), unit m/s² (00) and sensor index 2 (010). 0x411CE80A is 9.80665.

A heading of 90° (index 5, unit degree):

```
class 10, type 30, data AD,42,B4,00,00
```

A turn of 90 °/s about z (index 2), 15 rpm:

```
class 10, type 9, data BA,41,70,00,00
```

## Error events

When a sensor stops answering, its firmware cannot be loaded, or it has lost its firmware, the driver sends [CLASS1.ERROR](https://grodansparadis.github.io/vscp-doc-spec/#/./class1.error), type 13 (hardware error), once:

| Byte | Content |
|------|---------|
| 0 | Sensor index (the sensor's `index`) |
| 1 | Zone |
| 2 | Subzone |

No reading is sent for the sensor while the error lasts. Before each later reading the driver resets the chip and uploads its firmware again, and when that works the readings start again. The log tells what went wrong. Turn the error events off with `"report-errors" : false`; the log still has the errors.

## Events to the driver

The driver acts on no events from the host.

[filename](./bottom-copyright.md ':include')
