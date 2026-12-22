# Configure the driver

The driver is configured with a JSON file, or a JSON string given to the driver in place of the path to the file. Sample files are in the *resources/* folder of the repository, and */usr/local/share/vscpl2drv-rpi-bhi/bhi.json* is installed with the driver.

## Adding the driver to the VSCP daemon

Add the driver to the level II driver section of the VSCP daemon configuration file (default */etc/vscp/vscpd.json*):

```json
"drivers" : {
  "level2" : [
    {
      "enable" : true,
      "name" : "smart-sensor",
      "path-driver" : "/var/lib/vscp/drivers/level2/libvscpl2drv-rpi-bhi.so",
      "path-config" : "/etc/vscp/bhi.json",
      "guid" : "FF:FF:FF:FF:FF:FF:FF:FC:88:99:AA:BB:CC:DD:00:00"
    }
  ]
}
```

| Option | Description |
|--------|-------------|
| `enable` | The driver is loaded if `true`. |
| `name` | A name of your choice for the driver instance. |
| `path-driver` | Path to the driver. |
| `path-config` | Path to the driver configuration file (described below). |
| `guid` | GUID of the driver instance. The measurement events carry it (see `guid-id` below for giving each measurement its own). |

## The configuration file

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
        "acceleration-x": { "enable": true, "index": 0, "guid-id": -1 },
        "acceleration-y": { "enable": true, "index": 1, "guid-id": -1 },
        "acceleration-z": { "enable": true, "index": 2, "guid-id": -1 },
        "angular-rate-x": { "enable": true, "index": 0, "guid-id": -1 },
        "angular-rate-y": { "enable": true, "index": 1, "guid-id": -1 },
        "angular-rate-z": { "enable": true, "index": 2, "guid-id": -1 },
        "flux-density-x": { "enable": true, "index": 0, "guid-id": -1 },
        "flux-density-y": { "enable": true, "index": 1, "guid-id": -1 },
        "flux-density-z": { "enable": true, "index": 2, "guid-id": -1 },
        "pitch": { "enable": true, "index": 3, "guid-id": -1 },
        "roll": { "enable": true, "index": 4, "guid-id": -1 },
        "heading": { "enable": true, "index": 5, "guid-id": -1 },
        "temperature": { "enable": true, "index": 6, "guid-id": -1 },
        "pressure": { "enable": true, "index": 7, "guid-id": -1 },
        "humidity": { "enable": true, "index": 7, "guid-id": -1 },
        "gas": { "enable": true, "index": 7, "guid-id": -1 }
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

### Readings

| Option | Default | Description |
|--------|---------|-------------|
| `interval` | 60 | Seconds between the readings. Decimals are allowed; the least is 1. Each reading has the averages of the samples since the reading before. |
| `vscp-class` | 10 | Class of the measurement events, see [Events](./using.md#measurement-events). |
| `coding` | `"float"` | Data coding of CLASS1.MEASUREMENT: `"float"`, `"string"` or `"normalized"`. |
| `temperature-unit` | `"C"` | Unit of the temperature: `"C"` (°C, unit 1), `"K"` (kelvin, unit 0) or `"F"` (°F, unit 2). |
| `angle-unit` | `"degree"` | Unit of the pitch, roll and heading: `"degree"` (unit 1) or `"radian"` (unit 0). |
| `angular-rate-unit` | `"rpm"` | Unit of the angular rates: `"rpm"` (revolutions per minute, unit 3) or `"Hz"` (revolutions per second, unit 0). |
| `report-errors` | true | Send [CLASS1.ERROR](./using.md#error-events) when a sensor stops answering. |

The acceleration is sent in m/s² (unit 0), the magnetic flux density in tesla (unit 0: the Earth's field is 25-65 µT, 0.000025-0.000065 T), the pressure in pascal (unit 0), the humidity in %RH (unit 0) and the gas resistance in ohm (unit 0).

VSCP has no measurement type for angular velocity, so the angular rate is sent as a frequency: a turn of 360° a second is 1 Hz, or 60 rpm, and 1 rpm is 6 °/s. A turn the other way is negative.

### The firmware

| Option | Default | Description |
|--------|---------|-------------|
| `firmware` | `""` | The firmware to upload to the chip: a file name in the firmware folder of the chip, or a path (anything with a `/`). Empty: *BHI260AP.fw* for a BHI260AP, *Bosch_Shuttle3_BHI360_bsxsam.fw* for a BHI360, Bosch's firmware for the chip alone. Usually set for each sensor in `sensors`, as it depends on what is connected to the chip's auxiliary bus. |
| `firmware-folder` | `""` | The folder of the firmware files, with a *bhi260ap/* and a *bhi360/* folder in it. Empty: the folder installed with the driver, */usr/local/share/vscpl2drv-rpi-bhi/firmware*. |

Bosch's firmware images installed with the driver, from the Sensor APIs:

| *bhi260ap/* | Auxiliary sensors |
|-------------|-------------------|
| *BHI260AP.fw* | None (the default) |
| *BHI260AP_aux_BMM150.fw* | BMM150 magnetometer |
| *BHI260AP_BMP390.fw* | BMP390 barometer |
| *BHI260AP_BME688.fw* | BME688 (temperature, pressure, humidity, gas) |
| *BHI260AP_aux_BMM150_BMP390_BME688.fw* | All three |
| *BHI260AP_turbo.fw* | None, the chip at a higher clock |
| *DataInject.fw*, *DataInject_nobsx.fw* | For Bosch's data injection tests, not for the driver |

| *bhi360/* | Auxiliary sensors |
|-----------|-------------------|
| *Bosch_Shuttle3_BHI360_bsxsam.fw* | None (the default) |
| *Bosch_Shuttle3_BHI360_BMM150_bsxsam_ndof.fw* | BMM150 magnetometer |
| *Bosch_Shuttle3_BHI360_BMM350_bsxsam_ndof.fw* | BMM350 magnetometer (also *_turbo* and *_Poll*) |
| *Bosch_Shuttle3_BHI360_BMP58X_bsxsam.fw* | BMP58x barometer |
| *Bosch_Shuttle3_BHI360_BMM350_BMP58X_bsxsam_ndof.fw* | BMM350 and BMP58x |
| *Bosch_Shuttle3_BHI360_BMM350_BME688_bsxsam_ndof.fw* | BMM350 and BME688 (also BME69x, and with a BMP58x) |
| *..._HeadOrientation.fw* | For head trackers (hearables), not for the driver |

The list in */usr/local/share/vscpl2drv-rpi-bhi/firmware* is the full one. Bosch builds the BHI360 images for its Shuttle Board 3.0; the auxiliary sensors must be connected as on that board. The firmware tells which virtual sensors it has; the driver logs them when it has set the chip up, and sends the measurements it has:

```
Sensor 'boat' (/dev/i2c-1 at 0x28): the BHI260AP runs: kernel 6001, firmware .../BHI260AP_aux_BMM150.fw: acceleration (range 8 g), gravity (range 8 g), angular rate (range 2000 °/s), magnetic field (range 2500 µT), orientation.
```

The upload takes time: Bosch's images are 80-160 KB, and 100 KB takes about 10 s over I²C at 100 kHz, the Raspberry Pi's default, under 3 s at 400 kHz, and well under a second over SPI. The driver uploads the firmware before the first reading of a sensor, and again when the chip has lost it.

### What the chip measures

| Option | Default | Description |
|--------|---------|-------------|
| `rate` | 25 | Sample rate of the virtual sensors, in Hz (1-400). The firmware takes the rate nearest it can give. Every sample is part of the averages. |
| `acceleration` | `"total"` | `"total"`: the acceleration the chip measures, the gravity included (a still chip reads 1 g upwards). `"linear"`: the acceleration with the gravity taken away by the fusion (a still chip reads 0). |
| `accelerometer-range` | 0 | The range of the acceleration, in g: 2, 4, 8 or 16. 0: the firmware's (8 g in Bosch's). |
| `gyroscope-range` | 0 | The range of the angular rate, in °/s: 125, 250, 500, 1000 or 2000. 0: the firmware's (2000 °/s in Bosch's). |
| `declination` | 0 | Added to the heading, in degrees (-180 to 180): the magnetic declination where the sensor is (east positive) turns the heading from magnetic north into true north. It can also be set for each sensor. |

`firmware`, `firmware-folder`, `rate`, `acceleration`, `accelerometer-range` and `gyroscope-range` can also be set for each sensor in `sensors`.

### Temperature correction

| Option | Default | Description |
|--------|---------|-------------|
| `temperature-correction` | 0 | Subtracted from the temperature, in °C. It can also be set for each sensor in `sensors`. |

### Measurements

Each of the sixteen measurements can be turned off, given its own sensor index, and given its own GUID:

```json
"measurements" : {
  "heading" : { "enable" : true, "index" : 5, "guid-id" : 5 },
  "gas" : false
}
```

| Measurement | Default index | |
|-------------|---------------|-|
| `acceleration-x` | 0 | Acceleration along the chip's x axis, m/s² |
| `acceleration-y` | 1 | Acceleration along y |
| `acceleration-z` | 2 | Acceleration along z |
| `angular-rate-x` | 0 | Angular rate about x, rpm or Hz (a frequency: another type than the acceleration, so the same index) |
| `angular-rate-y` | 1 | Angular rate about y |
| `angular-rate-z` | 2 | Angular rate about z |
| `flux-density-x` | 0 | Magnetic flux density along x, tesla (another type again). With a magnetometer. |
| `flux-density-y` | 1 | Magnetic flux density along y |
| `flux-density-z` | 2 | Magnetic flux density along z |
| `pitch` | 3 | Pitch of the gravity: -90° to 90° |
| `roll` | 4 | Roll of the gravity: -180° to 180° |
| `heading` | 5 | Heading from the fusion: 0° to 360°, clockwise from north, plus `declination`. With a magnetometer. |
| `temperature` | 6 | Temperature of an auxiliary sensor, minus `temperature-correction` |
| `pressure` | 7 | Pressure of an auxiliary sensor, Pa |
| `humidity` | 7 | Humidity of an auxiliary sensor, %RH |
| `gas` | 7 | Gas resistance of an auxiliary sensor (BME688), Ω |

| Option | Default | Description |
|--------|---------|-------------|
| `enable` | true | Send the measurement. `"heading" : false` is short for `"heading" : { "enable" : false }`. |
| `index` | see above | Sensor index of the measurement. The sensor's `index` is added to it. |
| `guid-id` | -1 | -1: the event has the driver's GUID. 0-65535: the two last bytes of the GUID are set to this number (MSB first), so the measurement has a GUID of its own. |

Only the measurements given are changed; the others keep their settings. A measurement the firmware has no virtual sensor for is not sent. See [Events](./using.md#the-measurements) for how they are made.

### Finding the sensors

| Option | Default | Description |
|--------|---------|-------------|
| `autodetect` | true | Look for sensors on the I²C buses when the driver starts. |
| `autodetect-devices` | `[]` | The I²C buses to look at. Empty: all `/dev/i2c-*`. |
| `index` | 0 | Added to the measurements' indexes. Each sensor found gets the first free one of `index`, `index` + 8, `index` + 16, ... |
| `zone`, `subzone` | 0 | Zone and subzone of the events. |

Autodetection reads the product id at 0x28 and 0x29 on each bus and uses the chips with product id 0x89; the chip id tells a BHI360 (0x7A) from a BHI260AP. Other chips at those addresses are left alone. The sensors are found in bus number order, then address order. The log tells which bus and address got which index. Sensors on SPI must be listed in `sensors`.

CLASS1.MEASUREMENT has sensor indexes 0-7 only, and one sensor uses eight (0-7). With more than one sensor use class 65, 1040 or 1060 (index 0-255, and zone and subzone), give the sensors different `zone` or `subzone` with those classes, or give the measurements their own GUIDs with `guid-id`.

### Sensors

Sensors listed in `sensors` are always used, also when autodetection is off:

```json
"sensors" : [
  { "device" : "/dev/i2c-1", "name" : "boat", "zone" : 1, "declination" : 4.5,
    "firmware" : "BHI260AP_aux_BMM150.fw" },
  { "device" : "/dev/spidev0.0", "chip" : "bhi360", "name" : "mast", "index" : 8,
    "firmware" : "Bosch_Shuttle3_BHI360_BMM350_BMP58X_bsxsam_ndof.fw", "rate" : 50 }
]
```

| Option | Default | Description |
|--------|---------|-------------|
| `device` | (required) | The I²C bus, `/dev/i2c-N`, or the SPI device, `/dev/spidevB.C`. |
| `chip` | `"auto"` | `"bhi260ap"`, `"bhi360"`, or `"auto"` to read the product and chip ids. |
| `address` | 0x28 | The I²C address, as a number (40) or a string (`"0x28"`). Not used on SPI. |
| `name` | the device | Name in the log. |
| `index` | `index` | Added to the measurements' indexes. |
| `zone`, `subzone` | `zone`, `subzone` | Zone and subzone of the events. |
| `firmware`, `firmware-folder`, `rate`, `acceleration`, `accelerometer-range`, `gyroscope-range` | the driver's | As above, for this sensor. |
| `temperature-correction` | the driver's | As above, for this sensor. |
| `declination` | the driver's | As above, for this sensor. |
| `measurements` | the driver's | As above: only the measurements and options given replace the driver's. |
| `enable` | true | Set to false to leave the sensor out. |

A listed sensor that does not answer is still used: the driver reports it with CLASS1.ERROR and starts sending its readings when it answers. Autodetection skips the bus and address pairs listed in `sensors`. The driver does not start if no sensor is listed and none is found.

| Option | Default | Description |
|--------|---------|-------------|
| `spi-speed` | 4000000 | The SPI clock in Hz (100000-50000000), for all sensors on SPI. SPI mode 0 is used. |

### Simulated sensors

For tests without hardware, a device can be `simulate:<x>,<y>,<z>,<rx>,<ry>,<rz>[,<name>=<value>...]`, for example `simulate:0,0,1,0,0,30,heading=90,temperature=22`: a still chip measuring that acceleration in g (-16 to 16) and that angular rate in °/s (-2000 to 2000). It takes the firmware upload, the boot and the commands of Bosch's code, as a chip does, and checks the firmware image's header (not the code in it); its "firmware" then has the virtual sensors for the acceleration, the linear acceleration (0), the gravity (the acceleration given) and the angular rate, and those for the values given:

| Name | Value | Virtual sensors |
|------|-------|-----------------|
| `heading` | 0-360° | Magnetic field (an Earth's field of 20 µT towards north and 40 µT down) and orientation |
| `temperature` | -40-85 °C | Temperature |
| `pressure` | 30000-125000 Pa | Pressure |
| `humidity` | 0-100 %RH | Humidity |
| `gas` | 1-1000000000 Ω | Gas resistance |

The word `bhi360` makes it a BHI360 (chip id 0x7A) instead of a BHI260AP, and `nogravity` leaves out the gravity sensor. It answers at 0x28. `simulate:none` is a missing sensor.

### General

| Option | Default | Description |
|--------|---------|-------------|
| `debug` | false | Log every reading. |
| `write` | false | Not used: the driver has no settings that can be changed remotely. |
| `rx-filter` | all | Filter for the events from the host. The driver does not act on them. |
| `max-queue-size` | 32000 | Maximum number of events in the queues. |

### Logging

| Option | Description |
|--------|-------------|
| `console-enable-log` | Log to the console. |
| `console-log-level` | off, critical, error, warn, info, debug or trace. |
| `console-pattern` | [spdlog pattern](https://github.com/gabime/spdlog/wiki/3.-Custom-formatting). |
| `file-enable-log` | Log to a file. |
| `file-log-level` | off, critical, error, warn, info, debug or trace. |
| `file-pattern` | spdlog pattern. |
| `file-path` | The log file. The user that runs the driver must be allowed to write it; if it cannot be opened, the driver logs to the console only. |
| `file-max-size` | Size in bytes at which the file is rotated. |
| `file-max-files` | Number of rotated files kept. |

[filename](./bottom-copyright.md ':include')
