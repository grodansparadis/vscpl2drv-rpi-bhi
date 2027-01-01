% VSCPL2DRV-RPI-BHI(1) VSCP Level II driver
% Åke Hedman, Grodans Paradis AB
% December 2026

# NAME

vscpl2drv-rpi-bhi - VSCP Level II driver for BHI260AP and BHI360 smart sensors on I2C and SPI

# SYNOPSIS

**libvscpl2drv-rpi-bhi.so**

A VSCP Level II driver. It is loaded by the VSCP daemon (**vscpd**(8)), VSCP Works or any other program that uses the VSCP Level II driver API, and is configured with the JSON configuration file described below. The path of the configuration file is given to the driver when it is opened (**path-config** in the daemon's driver configuration).

# DESCRIPTION

The driver runs Bosch BHI260AP and BHI360 smart sensors (an IMU with a microcontroller that runs Bosch's firmware, which fuses the sensors and reads sensors on the chip's auxiliary bus) connected to an I2C bus (*/dev/i2c-N*) or SPI (*/dev/spidevB.C*) of a Raspberry Pi (32-bit or 64-bit) or any other Linux computer, with Bosch Sensortec's BHI2xy and BHI360 Sensor APIs (included in the driver; BSD-3-Clause). It uploads Bosch's firmware (installed in */usr/local/share/vscpl2drv-rpi-bhi/firmware*) to each chip, turns on the firmware's virtual sensors at **rate** and reads the chip's FIFO ten times a second. Every **interval** seconds it sends the averages of the samples as VSCP measurement events, for the virtual sensors the firmware has:

| Measurement | Type | Unit | Index |
| --- | --- | --- | --- |
| acceleration-x | 33 acceleration | m/s² (0) | 0 |
| acceleration-y | 33 acceleration | m/s² (0) | 1 |
| acceleration-z | 33 acceleration | m/s² (0) | 2 |
| angular-rate-x | 9 frequency | rpm (3), or Hz (0) | 0 |
| angular-rate-y | 9 frequency | rpm (3), or Hz (0) | 1 |
| angular-rate-z | 9 frequency | rpm (3), or Hz (0) | 2 |
| flux-density-x | 22 magnetic flux density | tesla (0) | 0 |
| flux-density-y | 22 magnetic flux density | tesla (0) | 1 |
| flux-density-z | 22 magnetic flux density | tesla (0) | 2 |
| pitch | 30 angle | degree (1), or radian (0) | 3 |
| roll | 30 angle | degree (1), or radian (0) | 4 |
| heading | 30 angle | degree (1), or radian (0) | 5 |
| temperature | 6 temperature | °C (1), or K/°F | 6 |
| pressure | 7 pressure | Pa (0) | 7 |
| humidity | 35 humidity | %RH (0) | 7 |
| gas | 47 electrical resistance | Ω (0) | 7 |

VSCP has no measurement type for angular velocity: the angular rate is sent as a frequency, 1 rpm being 6 °/s and 1 Hz 360 °/s. The pitch (-90 to 90°) and roll (-180 to 180°) are those of the fusion's gravity. The magnetic flux density and the heading (0 to 360°, clockwise from magnetic north, plus **declination**) need a firmware for an auxiliary magnetometer, the temperature, pressure, humidity and gas resistance one for an auxiliary environment sensor.

With **autodetect** on, the driver reads the product id at 0x28 and 0x29 on all I2C buses (or the ones in **autodetect-devices**) when it starts and uses every chip with product id 0x89 (chip id 0x7A: a BHI360, else a BHI260AP). Sensors listed in **sensors** are always used, even if they do not answer at the start.

A sensor that stops answering, whose firmware cannot be loaded, or that loses its firmware is reported once with CLASS1.ERROR hardware error (class 1, type 13) with the sensor's index, zone and subzone in data bytes 0-2. It is reset and its firmware uploaded again before each later reading until that works.

The device **simulate:**_x_,_y_,_z_,_rx_,_ry_,_rz_[,_name_=_value_...] gives a still chip in memory measuring that acceleration (in g, -16 to 16) and angular rate (in °/s, -2000 to 2000), at address 0x28, which takes the firmware upload and the commands of Bosch's code. The names **heading**, **temperature**, **pressure**, **humidity** and **gas** add those virtual sensors, **bhi360** makes it a BHI360 and **nogravity** leaves out the gravity sensor. **simulate:none** is a missing sensor.

# CONFIGURATION

```json
{
    "debug": false,
    "write": false,
    "rx-filter": "0,0,0,-,0,0,0,-",
    "max-queue-size": 32000,
    "interval": 60,
    "vscp-class": 10,
    "coding": "float",
    "temperature-unit": "C",
    "angle-unit": "degree",
    "angular-rate-unit": "rpm",
    "index": 0,
    "zone": 0,
    "subzone": 0,
    "temperature-correction": 0.0,
    "firmware": "",
    "firmware-folder": "",
    "rate": 25.0,
    "accelerometer-range": 0,
    "gyroscope-range": 0,
    "acceleration": "total",
    "declination": 0.0,
    "spi-speed": 4000000,
    "autodetect": true,
    "autodetect-devices": [],
    "report-errors": true,
    "measurements": {
        "acceleration-x": {
            "enable": true,
            "index": 0,
            "guid-id": -1
        },
        "acceleration-y": {
            "enable": true,
            "index": 1,
            "guid-id": -1
        },
        "acceleration-z": {
            "enable": true,
            "index": 2,
            "guid-id": -1
        },
        "angular-rate-x": {
            "enable": true,
            "index": 0,
            "guid-id": -1
        },
        "angular-rate-y": {
            "enable": true,
            "index": 1,
            "guid-id": -1
        },
        "angular-rate-z": {
            "enable": true,
            "index": 2,
            "guid-id": -1
        },
        "flux-density-x": {
            "enable": true,
            "index": 0,
            "guid-id": -1
        },
        "flux-density-y": {
            "enable": true,
            "index": 1,
            "guid-id": -1
        },
        "flux-density-z": {
            "enable": true,
            "index": 2,
            "guid-id": -1
        },
        "pitch": {
            "enable": true,
            "index": 3,
            "guid-id": -1
        },
        "roll": {
            "enable": true,
            "index": 4,
            "guid-id": -1
        },
        "heading": {
            "enable": true,
            "index": 5,
            "guid-id": -1
        },
        "temperature": {
            "enable": true,
            "index": 6,
            "guid-id": -1
        },
        "pressure": {
            "enable": true,
            "index": 7,
            "guid-id": -1
        },
        "humidity": {
            "enable": true,
            "index": 7,
            "guid-id": -1
        },
        "gas": {
            "enable": true,
            "index": 7,
            "guid-id": -1
        }
    },
    "sensors": [],
    "logging": {
        "console-enable-log": false,
        "console-log-level": "info",
        "console-pattern": "[vscpl2drv-rpi-bhi %c] [%^%l%$] %v",
        "file-enable-log": true,
        "file-log-level": "info",
        "file-pattern": "[vscpl2drv-rpi-bhi %c] [%^%l%$] %v",
        "file-path": "/var/log/vscp/vscpl2drv-rpi-bhi.log",
        "file-max-size": 5242880,
        "file-max-files": 7
    }
}
```

**interval**
:   Seconds between the readings (at least 1). Default 60.

**vscp-class**
:   Class of the measurement events: 10 CLASS1.MEASUREMENT (default), 60 CLASS1.MEASUREMENT64, 65 CLASS1.MEASUREZONE, 70 CLASS1.MEASUREMENT32, 1040 CLASS2.MEASUREMENT_STR or 1060 CLASS2.MEASUREMENT_FLOAT.

**coding**
:   Data coding of CLASS1.MEASUREMENT: **float** (default), **string** or **normalized**.

**temperature-unit**
:   Unit of the temperature: **C** (default), **K** or **F**.

**angle-unit**
:   Unit of the angles: **degree** (default) or **radian**.

**angular-rate-unit**
:   Unit of the angular rates: **rpm** (default) or **Hz**.

**index**, **zone**, **subzone**
:   Zone and subzone of the events, and a sensor index added to the index of each measurement. Default 0. Each sensor that is found gets the first free index from **index** in steps of 8 (0, 8, 16, ...).

**temperature-correction**
:   Subtracted from the temperature (°C). Default 0.

**firmware**
:   The firmware: a file name in the chip's folder (*bhi260ap/* or *bhi360/*) of the firmware folder, or a path. Default: *BHI260AP.fw* or *Bosch_Shuttle3_BHI360_bsxsam.fw*, for the chip alone.

**firmware-folder**
:   The firmware folder. Default: */usr/local/share/vscpl2drv-rpi-bhi/firmware*.

**rate**
:   Sample rate of the virtual sensors, 1-400 Hz. Default 25.

**accelerometer-range**, **gyroscope-range**
:   Ranges: 2, 4, 8 or 16 g, and 125, 250, 500, 1000 or 2000 °/s. Default 0: the firmware's.

**acceleration**
:   **total** (default, the gravity included) or **linear** (the gravity taken away by the fusion).

**declination**
:   Added to the heading (°, -180 to 180). Default 0.

**spi-speed**
:   SPI clock in Hz. Default 4000000.

**measurements**
:   For each of **acceleration-x**, **acceleration-y**, **acceleration-z**, **angular-rate-x**, **angular-rate-y**, **angular-rate-z**, **flux-density-x**, **flux-density-y**, **flux-density-z**, **pitch**, **roll**, **heading**, **temperature**, **pressure**, **humidity** and **gas**: **enable** (default true; *false* alone is short for { "enable" : false }), **index** (defaults in the table above) and **guid-id** (-1, the default: the driver's GUID; 0-65535: the two last bytes of the GUID).

**autodetect**, **autodetect-devices**
:   Look for sensors when the driver starts (default true), on these I2C buses (empty: all */dev/i2c-\**).

**report-errors**
:   Send CLASS1.ERROR when a sensor stops answering. Default true.

**sensors**
:   Sensors that are always used. Each has **device**, and optionally **chip** (**auto**, the default, **bhi260ap** or **bhi360**), **address** (default 0x28), **name**, **enable**, **index**, **zone**, **subzone**, **firmware**, **firmware-folder**, **rate**, **acceleration**, **accelerometer-range**, **gyroscope-range**, **temperature-correction**, **declination** and **measurements**.

**debug**, **rx-filter**, **max-queue-size**, **write**, **logging**
:   As for all VSCP Level II drivers. The driver does not act on events from the host.

# EXAMPLES

A BHI260AP with a BMM150 magnetometer on I2C bus 1 at 0x28, the heading to true north, and a BHI360 on SPI with a BMM350 and a BMP58x, as CLASS2.MEASUREMENT_FLOAT:

    "vscp-class" : 1060, "autodetect" : false,
    "sensors" : [ { "device" : "/dev/i2c-1", "declination" : 4.5, "firmware" : "BHI260AP_aux_BMM150.fw" },
                  { "device" : "/dev/spidev0.0", "chip" : "bhi360", "index" : 8,
                    "firmware" : "Bosch_Shuttle3_BHI360_BMM350_BMP58X_bsxsam_ndof.fw" } ]

# FILES

*/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bhi.so*
:   The driver.

*/usr/local/share/vscpl2drv-rpi-bhi/bhi.json*
:   Sample configuration.

*/usr/local/share/vscpl2drv-rpi-bhi/firmware/bhi260ap/*, */usr/local/share/vscpl2drv-rpi-bhi/firmware/bhi360/*
:   Bosch's firmware for the chips.

# SEE ALSO

**vscpd**(8), **vscpl2drv-rpi-bno055**(1), **vscpl2drv-rpi-bmi270**(1)

The source code and the full documentation: <https://github.com/grodansparadis/vscpl2drv-rpi-bhi> and <https://grodansparadis.github.io/vscpl2drv-rpi-bhi>

# COPYRIGHT

Copyright 2000-2027 Åke Hedman, Grodans Paradis AB. See the LICENSE file of the driver.
