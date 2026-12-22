// rpi-bhi.h:
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2026 Ake Hedman and contributors, the VSCP Project
// <info@vscp.org>
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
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
//  The main driver class of the BHI driver. It finds the BHI260AP and
//  BHI360 sensors on the I2C buses (or uses the configured ones, also on
//  SPI), loads Bosch's firmware into them, reads their FIFOs and at the
//  configured interval sends the averages of the acceleration, the angular
//  rate, the magnetic flux density, the pitch, roll and heading, and the
//  auxiliary sensors' temperature, pressure, humidity and gas resistance as
//  VSCP measurement events.
// ----------------------------------------------------------------------------

#if !defined(VSCP_RPI_BHI_DRV_H__INCLUDED_)
#define VSCP_RPI_BHI_DRV_H__INCLUDED_

#include <chrono>
#include <list>
#include <vector>
#include <string>

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include <semaphore.h>
#include <syslog.h>
#include <unistd.h>

#include <time.h>

#include <guid.h>
#include <vscp.h>

#include <nlohmann/json.hpp> // Needs C++11  -std=c++11

#include "spdlog/sinks/rotating_file_sink.h"
#include "spdlog/spdlog.h"

#include "bhisensor.h"

// https://github.com/nlohmann/json
using json = nlohmann::json;

// Maximum number of events in the send queue
const uint16_t MAX_ITEMS_IN_QUEUE = 32000;

#define DRIVER_COPYRIGHT "Copyright © 2000-2026 Ake Hedman, the VSCP Project, https://www.vscp.org"

// Data coding of CLASS1.MEASUREMENT events
enum class measurementCoding { FLOAT, STRING, NORMALIZED };

// Least interval between readings (seconds)
#define BHIDRV_MIN_INTERVAL 1.0

// Time between the reads of the chips' FIFOs (ms)
#define BHIDRV_POLL_MS 100

// Sample rate of the virtual sensors (Hz): default and limits
#define BHIDRV_DEFAULT_RATE 25.0
#define BHIDRV_MIN_RATE     1.0
#define BHIDRV_MAX_RATE     400.0

// How long a reading waits for the first samples of a chip that has just
// been set up (ms)
#define BHIDRV_FIRST_SAMPLES_MS 3000

// SPI clock (Hz)
#define BHIDRV_SPI_SPEED 4000000

///////////////////////////////////////////////////////////////////////////////
// The measurements
//

enum measurementId {
  MEAS_ACCEL_X = 0, // m/s²
  MEAS_ACCEL_Y,     // m/s²
  MEAS_ACCEL_Z,     // m/s²
  MEAS_RATE_X,      // Angular rate about the x axis (rpm or Hz: revolutions per second)
  MEAS_RATE_Y,      // Angular rate about the y axis
  MEAS_RATE_Z,      // Angular rate about the z axis
  MEAS_FLUX_X,      // Magnetic flux density along x (tesla)
  MEAS_FLUX_Y,      // Magnetic flux density along y
  MEAS_FLUX_Z,      // Magnetic flux density along z
  MEAS_PITCH,       // Pitch of the gravity (degree or radian)
  MEAS_ROLL,        // Roll of the gravity
  MEAS_HEADING,     // Heading from the fusion (needs a magnetometer)
  MEAS_TEMPERATURE, // °C (or K, °F): an auxiliary sensor
  MEAS_PRESSURE,    // Pa: an auxiliary sensor
  MEAS_HUMIDITY,    // %RH: an auxiliary sensor
  MEAS_GAS,         // Gas resistance (Ω): an auxiliary sensor
  MEAS_COUNT
};

// Temperature unit of the temperature events
enum temperatureUnit { UNIT_KELVIN = 0, UNIT_CELSIUS = 1, UNIT_FAHRENHEIT = 2 };

// Unit of the angle events
enum angleUnit { UNIT_RADIAN = 0, UNIT_DEGREE = 1 };

// Unit of the angular rate events (units of the VSCP frequency type)
enum rateUnit { UNIT_HERTZ = 0, UNIT_RPM = 3 };

///////////////////////////////////////////////////////////////////////////////
// measurement_t
//
// How one measurement is sent
//

struct measurement_t {
  bool bEnable;   // Send it
  uint8_t index;  // Sensor index (added to the sensor's index)
  int32_t guidId; // -1: the driver GUID, else the two last GUID bytes (MSB, LSB)
};

///////////////////////////////////////////////////////////////////////////////
// sensor_t
//
// One BHI: where it is, where its events go and its state
//

struct sensor_t {
  imu_where_t where;                              // I2C bus and address, SPI device or simulated sensor
  std::string name;                               // Name in the log
  uint8_t index;                                  // Added to the measurements' sensor indexes
  uint8_t zone;                                   // Zone of its events
  uint8_t subzone;                                // Subzone of its events
  int chip;                                       // The chip (IMU_CHIP_AUTO: from the chip id)
  double temperatureCorrection;                   // Subtracted from the temperature (°C)
  bhi_settings_t settings;                        // How it measures (with its own firmware)
  double declination;                             // Added to the heading (°)
  measurement_t meas[MEAS_COUNT];                 // The measurements
  bool bAutodetected;                             // Found by autodetection
  bool bLostReported;                             // Sensor not answering reported
  bool bDue;                                      // A reading is due
  std::chrono::steady_clock::time_point dueSince; // When it became due
  bool bFirst;                                    // The first reading after the chip was set up
  CBhi *psensor;                                  // The sensor (NULL until a chip of IMU_CHIP_AUTO answers)
};

///////////////////////////////////////////////////////////////////////////////
// CBhiDrv
//
// The main driver class. The VSCP driver API (see vscpl2drv-rpi-bhi.cpp)
// forwards all calls to an instance of this class.
//

class CBhiDrv {

public:
  CBhiDrv(void);
  ~CBhiDrv(void);

  /*!
    @brief Init and start the driver
    @param path Path to configuration file (or JSON configuration string)
    @param pguid Pointer to GUID for the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int open(std::string &path, const uint8_t *pguid);

  /*!
    @brief Close the driver
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int close(void);

  /*!
    @brief Load configuration from file or JSON string
    @param path Path to configuration file or a JSON configuration string
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
            VSCP_ERROR_PARSING if there is a parsing error.
  */
  int doLoadConfig(std::string &path);

  /*!
    @brief Save configuration to file
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int doSaveConfig(void);

  /*!
    @brief Start the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int start(void);

  /*!
    @brief Stop the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int stop(void);

  /*!
    @brief Restart the driver worker thread
    @return VSCP_ERROR_SUCCESS if all is OK, otherwise VSCP error code.
  */
  int restart(void);

  /*!
    @brief Add an event to the send queue (host --> driver --> device)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2SendQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event to the receive queue (device --> driver --> host)
    @param pEvent Pointer to the VSCP event. The driver takes over ownership
      of the event and will free it when it has been handled.
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(const vscpEvent *pEvent);

  /*!
    @brief Add an event ex to the receive queue (device --> driver --> host)
    @param ex Reference to the VSCP event ex
    @return VSCP_ERROR_SUCCESS on success, otherwise VSCP error code.
  */
  int addEvent2ReceiveQueue(vscpEventEx &ex);

  /*!
    @brief Open the configured sensors and find the others
    @return Number of sensors that are used
  */
  size_t openSensors(void);

  /*!
    @brief Close all sensors
  */
  void closeSensors(void);

  /*!
    @brief Make a reading of a sensor: set it up if needed (upload its
      firmware), and send the averages of its samples since the last reading
    @param sensor The sensor
  */
  void readSensor(sensor_t &sensor);

  /*!
    @brief Read the FIFO of a sensor into its averages
    @param sensor The sensor
    @return false if it was lost (then it is set up again at its next
      reading)
  */
  bool processSensor(sensor_t &sensor);

  /*!
    @brief A sensor does not answer, or is not working: log it (once), send
      CLASS1.ERROR if configured, and set it up again at its next reading
    @param sensor The sensor
    @param errmsg What went wrong
  */
  void sensorLost(sensor_t &sensor, const std::string &errmsg);

  /*!
    @brief Send the measurement events of a reading
    @param sensor The sensor
    @param data The reading (the averages of the samples)
  */
  void sendReading(sensor_t &sensor, const bhi_data_t &data);

  /*!
    @brief Make the measurement event of a value
    @param ex Event to fill in (GUID, class, type, data)
    @param sensor The sensor
    @param id Which measurement
    @param value The value
    @return true on success
  */
  bool makeMeasurementEvent(vscpEventEx &ex, const sensor_t &sensor, measurementId id, double value);

  /*!
    @brief Send CLASS1.ERROR for a sensor (sensor lost)
    @param sensor The sensor
    @param type Error type
  */
  void sendSensorError(const sensor_t &sensor, uint16_t type);

  /*!
    @brief Called by the worker thread when it starts
  */
  void workerStarted(void);

  /*!
    @brief Act on an event from the host (it has passed the rx-filter)
    @param pEvent The event
  */
  void handleHostEvent(const vscpEvent *pEvent);

  /*!
    @brief Periodic work, called by the worker thread between events
  */
  void poll(void);

public:
  /// Parsed Config file
  json m_j_config;

  // ------------------------------------------------------------------------

  // * * * Configuration

  /// Path to configuration file
  std::string m_path;

  /// True if config is remote writable
  bool m_bWriteEnable;

  /// Filters events we are not interested in
  vscpEventFilter m_rxfilter;

  /////////////////////////////////////////////////////////
  //                 Environmental sensors
  /////////////////////////////////////////////////////////

  double m_interval;                                // Seconds between readings
  uint16_t m_vscpClass;                             // Class of the measurement events
  measurementCoding m_coding;                       // Data coding (CLASS1.MEASUREMENT)
  temperatureUnit m_temperatureUnit;                // Unit of the temperature
  uint8_t m_index;                                  // Index of the sensors (added to the measurements' indexes)
  uint8_t m_zone;                                   // Zone of the sensors
  uint8_t m_subzone;                                // Subzone of the sensors
  angleUnit m_angleUnit;                            // Unit of the angles
  rateUnit m_rateUnit;                              // Unit of the angular rates
  double m_temperatureCorrection;                   // Subtracted from the temperature (°C)
  measurement_t m_meas[MEAS_COUNT];                 // The measurements
  bhi_settings_t m_settings;                        // How the sensors measure
  uint32_t m_spiSpeed;                              // SPI clock (Hz)
  double m_declination;                             // Added to the heading (°)
  bool m_bAutodetect;                               // Look for sensors on the I2C buses
  std::vector<std::string> m_autodetectDevices;     // Buses to look at (empty: /dev/i2c-*)
  bool m_bReportErrors;                             // Send CLASS1.ERROR for lost sensors
  json m_j_sensors;                                 // Configured sensors
  std::vector<sensor_t> m_sensors;                  // The sensors in use
  std::chrono::steady_clock::time_point m_nextRead; // Time of the next reading
  std::chrono::steady_clock::time_point m_nextPoll; // Time of the next read of the FIFOs

  /////////////////////////////////////////////////////////
  //                      Logging
  /////////////////////////////////////////////////////////

  bool m_bEnableFileLog;                       // True to enable logging
  spdlog::level::level_enum m_fileLogLevel;    // log level
  std::string m_fileLogPattern;                // log file pattern
  std::string m_path_to_log_file;              // Path to logfile
  uint32_t m_max_log_size;                     // Max size for logfile before rotating occurs
  uint16_t m_max_log_files;                    // Max log files to keep
  bool m_bConsoleLogEnable;                    // True to enable logging to console
  spdlog::level::level_enum m_consoleLogLevel; // log level
  std::string m_consoleLogPattern;             // Console log pattern

  // ------------------------------------------------------------------------

  bool m_bQuit;  // Flag to indicate that the worker thread should quit
  bool m_bDebug; // Debug flag (gives extra debug output)
  cguid m_guid;  // Driver GUID

  sem_t m_semReceiveQueue;               // Semaphore for receive queue
  pthread_mutex_t m_mutexReceiveQueue;   // Mutex for receive queue
  std::list<vscpEvent *> m_receiveQueue; // Receive queue

  sem_t m_semSendQueue;               // Semaphore for send queue
  pthread_mutex_t m_mutexSendQueue;   // Mutex for send queue
  std::list<vscpEvent *> m_sendQueue; // Send queue

  pthread_t m_workerThread; // Worker thread for the driver

private:
  uint16_t m_maxQueueSize; // Max size of send/receive queues
};

#endif // !defined(VSCP_RPI_BHI_DRV_H__INCLUDED_)
