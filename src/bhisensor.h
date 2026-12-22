// bhisensor.h
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman, the VSCP project <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
// ----------------------------------------------------------------------------
//
//  The chip layer of the BHI driver: a Bosch BHI260AP or BHI360 smart
//  sensor (an IMU with a microcontroller that runs Bosch's firmware and
//  fuses the sensors, also of auxiliary sensors on its own bus) on I2C or
//  SPI, read with Bosch's Sensor APIs (BHI2xy_SensorAPI and
//  BHI360_SensorAPI, github.com/boschsensortec), or a simulated sensor for
//  tests.
//
//  The chip has no firmware of its own after a reset: the driver uploads
//  it to the chip's RAM and boots it. The firmware has "virtual sensors"
//  (the accelerometer, the gravity, the orientation, ...): the driver turns
//  on those it reads, and the chip puts their samples in a FIFO, which the
//  driver reads and averages.
//

#if !defined(VSCP_BHISENSOR_H__INCLUDED_)
#define VSCP_BHISENSOR_H__INCLUDED_

#include <stdint.h>

#include <string>
#include <vector>

#include "bhiapi.h"
#include "i2c.h"
#include "spi.h"

class CBhiSim;

#define IMU_SIMULATE "simulate:"

#define IMU_SPIDEV "/dev/spidev"

#define IMU_NO_ANSWER "does not answer"

#define IMU_G 9.80665

// The chips
#define IMU_CHIP_AUTO     0 // The chip id tells
#define BHI_CHIP_BHI260AP 1 // BHI260AP (BHI2xy_SensorAPI); also the BHI260AB and BHA260AB, with their firmware
#define BHI_CHIP_BHI360   2 // BHI360 (BHI360_SensorAPI)

// The virtual sensors the driver reads (the same ids in both APIs)
#define BHI_ID_ACC  4   // Acceleration (corrected)
#define BHI_ID_GYRO 13  // Angular rate (corrected)
#define BHI_ID_MAG  22  // Magnetic field (corrected): needs a magnetometer on the chip's auxiliary bus
#define BHI_ID_GRA  28  // Gravity
#define BHI_ID_LACC 31  // Linear acceleration (the gravity removed)
#define BHI_ID_ORI  43  // Orientation (heading, pitch and roll): its heading needs a magnetometer
#define BHI_ID_TEMP 128 // Temperature: an auxiliary sensor (as a BME688)
#define BHI_ID_BARO 129 // Pressure: an auxiliary sensor (as a BMP390)
#define BHI_ID_HUM  130 // Humidity: an auxiliary sensor (as a BME688)
#define BHI_ID_GAS  131 // Gas resistance: an auxiliary sensor (as a BME688)

struct bhi_settings_t {
  std::string firmware; // The firmware: a file name (in the firmware folder) or path; empty for the default
  std::string folder;   // The firmware folder (with bhi260ap/ and bhi360/); empty for the installed one
  double rate;          // Sample rate of the virtual sensors (Hz)
  int accelRange;       // Accelerometer range (g), 0 for the firmware's
  int gyroRange;        // Gyroscope range (°/s), 0 for the firmware's
  bool bLinear;         // Read the linear acceleration (the gravity removed)
};

// The average of the samples since the last one. Each value is there if
// the firmware has its virtual sensor and it gave samples.
struct bhi_data_t {
  bool bAccel; // Acceleration (m/s²): the total or the linear one
  double ax;
  double ay;
  double az;

  bool bAngles; // Pitch and roll (°) of the gravity (or of the acceleration with no gravity sensor)
  double pitch; // -90-90
  double roll;  // -180-180

  bool bGyro; // Angular rate (°/s)
  double gx;
  double gy;
  double gz;

  bool bMag; // Magnetic flux density (µT)
  double mx;
  double my;
  double mz;

  bool bHeading; // Heading (°): 0-360, clockwise from magnetic north
  double heading;

  bool bTemperature; // °C
  double temperature;

  bool bPressure; // Pa
  double pressure;

  bool bHumidity; // %RH
  double humidity;

  bool bGas; // Ω
  double gas;
};

struct imu_where_t {
  std::string device; // I2C bus (/dev/i2c-N), SPI device (/dev/spidevB.C) or simulated sensor
  uint8_t address;    // I2C address (not used with SPI)
};

///////////////////////////////////////////////////////////////////////////////
// CBhi
//

class CBhi {

public:
  ~CBhi(void);

  /*!
    @brief Make the sensor object and open its bus
    @param where Where it is (bus and address, or a simulated sensor)
    @param chip The chip, or IMU_CHIP_AUTO to read the chip id (then a
      chip must answer)
    @param spiSpeed SPI clock in Hz
    @param errmsg Set to a description of the problem if it fails
    @return The sensor, or NULL
  */
  static CBhi *create(const imu_where_t &where, int chip, uint32_t spiSpeed, std::string &errmsg);

  /*!
    @brief The chip of a name ("auto", "bhi260ap" or "bhi360")
    @return true if it is one
  */
  static bool chipFromName(const std::string &name, int &chip);

  /*!
    @brief The chip name (BHI260AP or BHI360)
  */
  static const char *chipName(int chip);

  /*!
    @brief The chip names of the configuration, for messages
  */
  static const char *chipNames(void) { return "auto, bhi260ap or bhi360"; }

  /*!
    @brief The chips, for messages
  */
  static const char *chipList(void) { return "BHI260AP or BHI360"; }

  /*!
    @brief The default I2C address (0x28)
  */
  static uint8_t defaultAddress(void) { return 0x28; }

  /*!
    @brief The I2C addresses autodetect looks at (0x28 and 0x29)
  */
  static std::vector<uint8_t> autodetectAddresses(void);

  /*!
    @brief The firmware file of a chip if the configuration has none
  */
  static const char *defaultFirmware(int chip);

  /*!
    @brief The path of a firmware: a name is in the chip's folder
      (bhi260ap/ or bhi360/) of the firmware folder (the installed one if
      folder is empty), a path (with a /) is used as it is
  */
  static std::string firmwarePath(const std::string &firmware, const std::string &folder, int chip);

  /*!
    @brief Reset the chip, upload its firmware, boot it and turn on the
      virtual sensors the driver reads
    @param settings How to measure
    @param errmsg Set to a description of the problem if it fails
    @return true on success
  */
  bool init(const bhi_settings_t &settings, std::string &errmsg);

  /*!
    @brief What init found: the kernel version and the virtual sensors
  */
  const std::string &getDescription(void) const { return m_description; }

  /*!
    @brief Read the FIFO and add its samples to the averages
    @param errmsg Set to a description of the problem if it fails
    @return false if the chip did not answer, or has been reset (then it
      must be set up again)
  */
  bool process(std::string &errmsg);

  /*!
    @brief The averages of the samples since the last call (or init)
    @param data The averages
    @return false if there were no samples
  */
  bool takeAverage(bhi_data_t &data);

  /*!
    @brief Check that each virtual sensor that is on has given a sample
    since the last takeAverage() (or init). The sensors start one after the
    other: the first reading waits for them all.
  */
  bool hasAllSamples(void) const;

  /*!
    @brief Close the sensor
  */
  void close(void);

  /*!
    @brief Check that init() has been done
  */
  bool isInitialized(void) const { return m_bInitialized; }

  /*!
    @brief Forget the init (the chip must be set up again)
  */
  void setUninitialized(void) { m_bInitialized = false; }

  /*!
    @brief The chip
  */
  int getChip(void) const { return m_chip; }

  /*!
    @brief The chip name
  */
  const char *chipName(void) const { return chipName(m_chip); }

  /*!
    @brief Where the chip is
  */
  const imu_where_t &getWhere(void) const { return m_where; }

private:
  CBhi(void);

  enum bus_t { BUS_I2C, BUS_SPI, BUS_SIM };

  // The sums of the samples of a vector (x, y, z)
  struct vector_sum_t {
    double sum[3];
    unsigned long n;
  };

  // The sums of the samples of a value
  struct value_sum_t {
    double sum;
    unsigned long n;
  };

  /*!
    @brief Open the bus (or set up the simulated sensor)
  */
  bool openBus(const imu_where_t &where, uint32_t spiSpeed, std::string &errmsg);

  /*!
    @brief Read the product and chip ids without the Bosch API
    @return true if the chip answered
  */
  static bool probe(const imu_where_t &where,
                    uint32_t spiSpeed,
                    uint8_t &productId,
                    uint8_t &chipId,
                    std::string &errmsg);

  /*!
    @brief A Bosch API error, with the chip's error value if it has one
  */
  std::string apiError(int8_t rslt);

  /*!
    @brief Reset the sums of the samples
  */
  void clearSums(void);

  // The bus functions of the Bosch APIs (intf is the CBhi)
  static int8_t apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf);
  static int8_t apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf);
  static void apiDelay(uint32_t us, void *intf);

  // A sample out of the FIFO
  static void onSample(uint8_t sensorId, const uint8_t *pdata, uint8_t size, void *ref);

  int m_chip;                  // The chip
  imu_where_t m_where;         // Where it is
  bus_t m_bus;                 // Its bus
  CI2c m_i2c;                  // The I2C bus
  CSpi m_spi;                  // The SPI bus
  CBhiSim *m_psim;             // The simulated chip
  bool m_bSimPresent;          // The simulated chip answers
  bool m_bOpen;                // True when open
  bool m_bInitialized;         // True when set up for measurements
  CBhiApi *m_papi;             // Bosch's API for the chip
  bhi_settings_t m_settings;   // Settings of the last init
  std::string m_description;   // What init found
  uint8_t m_accelId;           // The virtual sensor of the acceleration (BHI_ID_ACC or BHI_ID_LACC)
  uint8_t m_gravityId;         // The virtual sensor of the angles (BHI_ID_GRA, or BHI_ID_ACC with no gravity)
  double m_scale[256];         // Unit per LSB of each vector virtual sensor (g, °/s or µT)
  std::vector<uint8_t> m_work; // The Bosch API's FIFO buffer
  vector_sum_t m_accel;        // Acceleration (g)
  vector_sum_t m_gravity;      // Gravity (g)
  vector_sum_t m_gyro;         // °/s
  vector_sum_t m_mag;          // µT
  double m_headingSin;         // The heading is averaged as a direction
  double m_headingCos;
  unsigned long m_headingN;
  value_sum_t m_temperature;  // °C
  value_sum_t m_pressure;     // Pa
  value_sum_t m_humidity;     // %RH
  value_sum_t m_gas;          // Ω
  std::vector<uint8_t> m_on;  // The virtual sensors turned on
  unsigned long m_count[256]; // Samples of each virtual sensor since the last average
};

#endif
