// bhisim.h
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
//  A simulated BHI260AP or BHI360 for the tests: its host interface
//  registers, with what Bosch's Sensor APIs do on them (reset, firmware
//  upload and boot, parameter reads, virtual sensor configuration and the
//  non-wake-up FIFO). The firmware is not run: the simulated chip checks
//  the image's header, and then has the virtual sensors of the values it
//  was given.
//

#if !defined(VSCP_BHISIM_H__INCLUDED_)
#define VSCP_BHISIM_H__INCLUDED_

#include <stdint.h>

#include <deque>
#include <string>
#include <vector>

struct bhi_sim_t {
  bool bBhi360;       // A BHI360 (else a BHI260AP)
  double accel[3];    // Acceleration (g): also the gravity (a still chip)
  double gyro[3];     // Angular rate (°/s)
  bool bTemperature;  // The firmware has a temperature sensor
  double temperature; // °C
  bool bHeading;      // The firmware has a magnetometer and the orientation
  double heading;     // ° (0-360, clockwise from magnetic north)
  bool bPressure;     // The firmware has a barometer
  double pressure;    // Pa
  bool bHumidity;     // The firmware has a humidity sensor
  double humidity;    // %RH
  bool bGas;          // The firmware has a gas sensor
  double gas;         // Ω
  bool bGravity;      // The firmware has the gravity sensor
};

class CBhiSim {

public:
  explicit CBhiSim(const bhi_sim_t &sim);

  /*!
    @brief Parse a simulated sensor:
      "<x g>,<y g>,<z g>,<x °/s>,<y °/s>,<z °/s>[,<name>=<value>...]" with
      the names temperature (°C), heading (°), pressure (Pa), humidity
      (%RH), gas (Ω), and the words bhi360 (the chip) and nogravity (no
      gravity sensor)
    @return true if it is one
  */
  static bool parse(const std::string &str, bhi_sim_t &sim);

  bool read(uint8_t reg, uint8_t *pdata, uint32_t len);
  bool write(uint8_t reg, const uint8_t *pdata, uint32_t len);

  /*!
    @brief Reset the chip, as when it loses its power
  */
  void reset(void);

private:
  void command(uint16_t cmd, const std::vector<uint8_t> &payload);
  void parameter(uint16_t param);
  void sample(void);
  bool isVirtual(uint8_t id) const;
  uint16_t defaultRange(uint8_t id) const;
  uint8_t eventSize(uint8_t id) const;

  bhi_sim_t m_sim;
  uint8_t m_regs[256];
  std::vector<uint8_t> m_cmd;                // Bytes written to the command channel, not yet a whole command
  std::vector<uint8_t> m_firmware;           // The uploaded image
  bool m_bVerified;                          // The image was good
  bool m_bBooted;                            // The firmware runs
  float m_rate[256];                         // Sample rate of each virtual sensor (Hz, 0: off)
  uint16_t m_range[256];                     // Dynamic range of each virtual sensor
  std::vector<uint8_t> m_fifo;               // The non-wake-up FIFO
  std::deque<std::vector<uint8_t>> m_status; // Status channel answers (code, length, payload)
  std::vector<uint8_t> m_out[4];             // Bytes of a channel read under way
  size_t m_outPos[4];                        // Next byte of it
  uint64_t m_time;                           // Time stamp (1/64000 s)
};

#endif
