// bhisim.cpp
//
// This file is part of the VSCP (https://www.vscp.org)
//
// The MIT License (MIT)
//
// Copyright © 2000-2027 Ake Hedman, the VSCP project <info@vscp.org>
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
//  The simulated BHI260AP or BHI360 (see bhisim.h). The registers,
//  commands, parameters and sample formats are those of Bosch's Sensor
//  APIs (bhy2_defs.h, bhi360_defs.h) and the BHI260AP datasheet.
//

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bhisim.h"

// Host interface registers
#define REG_CHAN_CMD       0x00
#define REG_CHAN_FIFO_W    0x01
#define REG_CHAN_FIFO_NW   0x02
#define REG_CHAN_STATUS    0x03
#define REG_RESET_REQ      0x14
#define REG_PRODUCT_ID     0x1C
#define REG_REVISION_ID    0x1D
#define REG_ROM_VERSION    0x1E
#define REG_KERNEL_VERSION 0x20
#define REG_BOOT_STATUS    0x25
#define REG_CHIP_ID        0x2B
#define REG_INT_STATUS     0x2D

// Boot status
#define BST_HOST_INTERFACE_READY 0x10
#define BST_HOST_FW_VERIFY_DONE  0x20
#define BST_HOST_FW_VERIFY_ERROR 0x40

// Interrupt status
#define IST_ASSERTED 0x01
#define IST_FIFO_NW  0x08 // Non-wake-up FIFO: data ready
#define IST_STATUS   0x20 // Status channel: an answer

// Commands
#define CMD_UPLOAD_TO_PROGRAM_RAM 0x0002 // Its length is in 32-bit words
#define CMD_BOOT_PROGRAM_RAM      0x0003
#define CMD_CONFIG_SENSOR         0x000D
#define CMD_CHANGE_RANGE          0x000E
#define PARAM_READ_MASK           0x1000

// Parameters
#define PARAM_VIRT_SENSOR_PRESENT 0x011F
#define PARAM_SENSOR_INFO_0       0x0300
#define PARAM_SENSOR_CONF_0       0x0500

// Virtual sensors (and FIFO frames)
#define ID_ACC     4
#define ID_GYRO    13
#define ID_MAG     22
#define ID_GRA     28
#define ID_LACC    31
#define ID_ORI     43
#define ID_TEMP    128
#define ID_BARO    129
#define ID_HUM     130
#define ID_GAS     131
#define ID_TS_FULL 253 // Full time stamp: 40 bits

#define PRODUCT_ID     0x89
#define CHIP_ID_BHI360 0x7A
#define CHIP_ID_BHI260 0x70
#define FW_MAGIC       0x662B
#define KERNEL_VERSION 6001

// The simulated Earth's field (µT): horizontal towards magnetic north, and
// downwards, as in Europe
#define SIM_FIELD_NORTH 20.0
#define SIM_FIELD_DOWN  40.0

///////////////////////////////////////////////////////////////////////////////
// Little endian
//

static void
put16(std::vector<uint8_t> &v, double value)
{
  long n = lround(value);
  n      = (n > 32767) ? 32767 : ((n < -32768) ? -32768 : n);
  v.push_back(static_cast<uint8_t>(n & 0xFF));
  v.push_back(static_cast<uint8_t>((n >> 8) & 0xFF));
}

static void
putU(std::vector<uint8_t> &v, uint64_t value, int bytes)
{
  for (int i = 0; i < bytes; i++) {
    v.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xFF));
  }
}

static void
putFloat(std::vector<uint8_t> &v, float value)
{
  uint32_t u;
  memcpy(&u, &value, sizeof(u));
  putU(v, u, 4);
}

///////////////////////////////////////////////////////////////////////////////
// CBhiSim
//

CBhiSim::CBhiSim(const bhi_sim_t &sim)
  : m_sim(sim)
{
  reset();
}

///////////////////////////////////////////////////////////////////////////////
// parse
//

bool
CBhiSim::parse(const std::string &str, bhi_sim_t &sim)
{
  std::vector<std::string> parts;
  size_t start = 0;
  while (true) {
    size_t pos = str.find(',', start);
    parts.push_back(str.substr(start, (std::string::npos == pos) ? std::string::npos : pos - start));
    if (std::string::npos == pos) {
      break;
    }
    start = pos + 1;
  }
  if (parts.size() < 6) {
    return false;
  }

  sim             = bhi_sim_t();
  sim.temperature = 25;
  sim.bGravity    = true;
  auto number     = [](const std::string &s, double &v) {
    char *pend = NULL;
    v          = strtod(s.c_str(), &pend);
    return !s.empty() && (NULL != pend) && (0 == *pend) && std::isfinite(v);
  };
  double v[6];
  for (int i = 0; i < 6; i++) {
    if (!number(parts[i], v[i])) {
      return false;
    }
  }
  for (int i = 0; i < 3; i++) {
    if ((fabs(v[i]) > 16) || (fabs(v[3 + i]) > 2000)) {
      return false;
    }
    sim.accel[i] = v[i];
    sim.gyro[i]  = v[3 + i];
  }

  for (size_t i = 6; i < parts.size(); i++) {
    const std::string &p = parts[i];
    if ("bhi360" == p) {
      sim.bBhi360 = true;
      continue;
    }
    if ("nogravity" == p) {
      sim.bGravity = false;
      continue;
    }
    size_t eq = p.find('=');
    double value;
    if ((std::string::npos == eq) || !number(p.substr(eq + 1), value)) {
      return false;
    }
    std::string name = p.substr(0, eq);
    if (("temperature" == name) && (value >= -40) && (value <= 85)) {
      sim.bTemperature = true;
      sim.temperature  = value;
    }
    else if (("heading" == name) && (value >= 0) && (value < 360)) {
      sim.bHeading = true;
      sim.heading  = value;
    }
    else if (("pressure" == name) && (value >= 30000) && (value <= 125000)) {
      sim.bPressure = true;
      sim.pressure  = value;
    }
    else if (("humidity" == name) && (value >= 0) && (value <= 100)) {
      sim.bHumidity = true;
      sim.humidity  = value;
    }
    else if (("gas" == name) && (value >= 1) && (value <= 1e9)) {
      sim.bGas = true;
      sim.gas  = value;
    }
    else {
      return false;
    }
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// reset
//

void
CBhiSim::reset(void)
{
  memset(m_regs, 0, sizeof(m_regs));
  m_regs[REG_PRODUCT_ID]      = PRODUCT_ID;
  m_regs[REG_REVISION_ID]     = 0x03;
  m_regs[REG_ROM_VERSION]     = 0x2E; // 5166
  m_regs[REG_ROM_VERSION + 1] = 0x14;
  m_regs[REG_CHIP_ID]         = m_sim.bBhi360 ? CHIP_ID_BHI360 : CHIP_ID_BHI260;
  m_regs[REG_BOOT_STATUS]     = BST_HOST_INTERFACE_READY;
  m_cmd.clear();
  m_firmware.clear();
  m_bVerified = false;
  m_bBooted   = false;
  for (int i = 0; i < 256; i++) {
    m_rate[i]  = 0;
    m_range[i] = defaultRange(static_cast<uint8_t>(i));
  }
  m_fifo.clear();
  m_status.clear();
  for (int i = 0; i < 4; i++) {
    m_out[i].clear();
    m_outPos[i] = 0;
  }
  m_time = 0;
}

///////////////////////////////////////////////////////////////////////////////
// read
//

bool
CBhiSim::read(uint8_t reg, uint8_t *pdata, uint32_t len)
{
  if ((REG_CHAN_FIFO_W == reg) || (REG_CHAN_FIFO_NW == reg) || (REG_CHAN_STATUS == reg)) {
    // A channel is read as a stream: its length (and status code) first,
    // then its bytes, in as many reads as the host wants
    std::vector<uint8_t> &out = m_out[reg];
    size_t &pos               = m_outPos[reg];
    if (pos >= out.size()) {
      out.clear();
      pos = 0;
      if (REG_CHAN_FIFO_NW == reg) {
        putU(out, m_fifo.size(), 2);
        out.insert(out.end(), m_fifo.begin(), m_fifo.end());
        m_fifo.clear();
      }
      else if (REG_CHAN_STATUS == reg) {
        if (m_status.empty()) {
          putU(out, 0, 4);
        }
        else {
          out = m_status.front();
          m_status.pop_front();
        }
      }
      else {
        putU(out, 0, 2); // Nothing in the wake-up FIFO
      }
    }
    for (uint32_t i = 0; i < len; i++) {
      pdata[i] = (pos < out.size()) ? out[pos] : 0;
      pos++;
    }
    return true;
  }

  if (REG_INT_STATUS == reg) {
    sample();
    m_regs[REG_INT_STATUS] = 0;
    if (!m_fifo.empty()) {
      m_regs[REG_INT_STATUS] |= IST_ASSERTED | IST_FIFO_NW;
    }
    if (!m_status.empty()) {
      m_regs[REG_INT_STATUS] |= IST_ASSERTED | IST_STATUS;
    }
  }
  for (uint32_t i = 0; i < len; i++) {
    pdata[i] = (reg + i < 256) ? m_regs[reg + i] : 0;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// write
//

bool
CBhiSim::write(uint8_t reg, const uint8_t *pdata, uint32_t len)
{
  if (REG_CHAN_CMD == reg) {
    // Commands: a 16-bit command and a 16-bit length (in bytes, or in words
    // for the firmware upload), and then the payload, over as many writes as
    // it takes
    m_cmd.insert(m_cmd.end(), pdata, pdata + len);
    while (m_cmd.size() >= 4) {
      uint16_t cmd  = static_cast<uint16_t>(m_cmd[0] | (m_cmd[1] << 8));
      size_t length = static_cast<size_t>(m_cmd[2] | (m_cmd[3] << 8));
      if (CMD_UPLOAD_TO_PROGRAM_RAM == cmd) {
        length *= 4;
      }
      if (m_cmd.size() < 4 + length) {
        break;
      }
      std::vector<uint8_t> payload(m_cmd.begin() + 4, m_cmd.begin() + 4 + static_cast<long>(length));
      m_cmd.erase(m_cmd.begin(), m_cmd.begin() + 4 + static_cast<long>(length));
      command(cmd, payload);
    }
    return true;
  }
  if ((REG_RESET_REQ == reg) && (len > 0)) {
    if (pdata[0] & 0x01) {
      reset();
    }
    return true;
  }
  // Host interface, interrupt and chip control: kept
  for (uint32_t i = 0; (i < len) && (reg + i < 256); i++) {
    if ((reg + i >= 0x05) && (reg + i <= 0x16)) {
      m_regs[reg + i] = pdata[i];
    }
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// command
//

void
CBhiSim::command(uint16_t cmd, const std::vector<uint8_t> &payload)
{
  if (CMD_UPLOAD_TO_PROGRAM_RAM == cmd) {
    // The chip checks the image (its header and CRCs): here the magic
    // number and that there is more than the header
    m_firmware  = payload;
    m_bVerified = (payload.size() > 64) && (FW_MAGIC == (payload[0] | (payload[1] << 8)));
    m_regs[REG_BOOT_STATUS] |= m_bVerified ? BST_HOST_FW_VERIFY_DONE : BST_HOST_FW_VERIFY_ERROR;
    return;
  }
  if (CMD_BOOT_PROGRAM_RAM == cmd) {
    if (m_bVerified) {
      m_bBooted                      = true;
      m_regs[REG_KERNEL_VERSION]     = KERNEL_VERSION & 0xFF;
      m_regs[REG_KERNEL_VERSION + 1] = KERNEL_VERSION >> 8;
    }
    return;
  }
  if (!m_bBooted) {
    return; // The boot ROM does the upload and the boot only
  }
  if (cmd & PARAM_READ_MASK) {
    parameter(cmd & ~PARAM_READ_MASK);
    return;
  }
  if ((CMD_CONFIG_SENSOR == cmd) && (payload.size() >= 8)) {
    uint8_t id = payload[0];
    float rate;
    uint32_t u = static_cast<uint32_t>(payload[1] | (payload[2] << 8) | (payload[3] << 16)) |
                 (static_cast<uint32_t>(payload[4]) << 24);
    memcpy(&rate, &u, sizeof(rate));
    if (isVirtual(id)) {
      m_rate[id] = (rate > 0) ? rate : 0;
    }
    return;
  }
  if ((CMD_CHANGE_RANGE == cmd) && (payload.size() >= 3)) {
    uint8_t id = payload[0];
    if (isVirtual(id)) {
      m_range[id] = static_cast<uint16_t>(payload[1] | (payload[2] << 8));
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// parameter
//
// The answer goes to the status channel: the parameter, the length and
// the value
//

void
CBhiSim::parameter(uint16_t param)
{
  std::vector<uint8_t> value;
  if (PARAM_VIRT_SENSOR_PRESENT == param) {
    value.resize(32, 0);
    for (int id = 0; id < 256; id++) {
      if (isVirtual(static_cast<uint8_t>(id))) {
        value[id / 8] |= static_cast<uint8_t>(1 << (id % 8));
      }
    }
  }
  else if ((param >= PARAM_SENSOR_INFO_0) && (param < PARAM_SENSOR_INFO_0 + 256)) {
    uint8_t id = static_cast<uint8_t>(param - PARAM_SENSOR_INFO_0);
    if (isVirtual(id)) {
      value.push_back(id);   // Sensor type
      value.push_back(0x01); // Driver id
      value.push_back(0x01); // Driver version
      value.push_back(0x00); // Power (mA / 10)
      putU(value, defaultRange(id), 2);
      putU(value, 16, 2); // Resolution (bits)
      putFloat(value, 400);
      putU(value, 0, 4); // FIFO reserved
      putU(value, 0, 4); // FIFO max
      value.push_back(eventSize(id));
      putFloat(value, 1.5625f);
      putU(value, 0, 3);
    }
    else {
      value.resize(28, 0);
    }
  }
  else if ((param >= PARAM_SENSOR_CONF_0) && (param < PARAM_SENSOR_CONF_0 + 256)) {
    uint8_t id = static_cast<uint8_t>(param - PARAM_SENSOR_CONF_0);
    putFloat(value, m_rate[id]);
    putU(value, 0, 4); // Latency
    putU(value, 0, 2); // Sensitivity
    putU(value, m_range[id], 2);
  }

  std::vector<uint8_t> answer;
  putU(answer, param, 2);
  putU(answer, value.size(), 2);
  answer.insert(answer.end(), value.begin(), value.end());
  m_status.push_back(answer);
}

///////////////////////////////////////////////////////////////////////////////
// sample
//
// A sample of each virtual sensor that is on, after a full time stamp, when
// the host has read the last ones
//

void
CBhiSim::sample(void)
{
  if (!m_bBooted || !m_fifo.empty()) {
    return;
  }
  bool bOn = false;
  for (int id = 0; id < 256; id++) {
    bOn = bOn || (m_rate[id] > 0);
  }
  if (!bOn) {
    return;
  }

  m_time += 64000 / 25;
  m_fifo.push_back(ID_TS_FULL);
  putU(m_fifo, m_time, 5);

  const double *a = m_sim.accel;
  double g        = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

  for (int n = 0; n < 256; n++) {
    uint8_t id = static_cast<uint8_t>(n);
    if (m_rate[id] <= 0) {
      continue;
    }
    double range = (m_range[id] > 0) ? m_range[id] : 1;
    m_fifo.push_back(id);
    switch (id) {
      case ID_ACC:
      case ID_GRA: // A still chip: all of the acceleration is the gravity
        for (int i = 0; i < 3; i++) {
          put16(m_fifo, a[i] * 32768 / range);
        }
        break;
      case ID_LACC:
        for (int i = 0; i < 3; i++) {
          put16(m_fifo, 0);
        }
        break;
      case ID_GYRO:
        for (int i = 0; i < 3; i++) {
          put16(m_fifo, m_sim.gyro[i] * 32768 / range);
        }
        break;
      case ID_MAG: {
        // The field in the chip's axes: d is down, f the direction of x
        // along the ground (of y if x is vertical), r to its right, and
        // north is at the heading (clockwise from north) from f
        double d[3] = { 0, 0, -1 };
        if (g > 0.1) {
          for (int i = 0; i < 3; i++) {
            d[i] = -a[i] / g;
          }
        }
        double f[3]  = { 1 - d[0] * d[0], -d[0] * d[1], -d[0] * d[2] };
        double fnorm = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
        if (fnorm < 1e-6) {
          f[0]  = -d[1] * d[0];
          f[1]  = 1 - d[1] * d[1];
          f[2]  = -d[1] * d[2];
          fnorm = sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
        }
        for (int i = 0; i < 3; i++) {
          f[i] /= fnorm;
        }
        double r[3] = { d[1] * f[2] - d[2] * f[1], d[2] * f[0] - d[0] * f[2], d[0] * f[1] - d[1] * f[0] };
        double h    = m_sim.heading * M_PI / 180;
        for (int i = 0; i < 3; i++) {
          double north = cos(h) * f[i] - sin(h) * r[i];
          put16(m_fifo, (SIM_FIELD_NORTH * north + SIM_FIELD_DOWN * d[i]) * 32768 / range);
        }
        break;
      }
      case ID_ORI: {
        // Heading, pitch and roll: 360° is 32768
        double pitch = atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])) * 180 / M_PI;
        double roll  = atan2(a[1], a[2]) * 180 / M_PI;
        put16(m_fifo, m_sim.heading * 32768 / 360);
        put16(m_fifo, pitch * 32768 / 360);
        put16(m_fifo, roll * 32768 / 360);
        break;
      }
      case ID_TEMP:
        put16(m_fifo, m_sim.temperature * 100);
        break;
      case ID_BARO:
        putU(m_fifo, static_cast<uint64_t>(llround(m_sim.pressure * 128)), 3);
        break;
      case ID_HUM:
        m_fifo.push_back(static_cast<uint8_t>(lround(m_sim.humidity)));
        break;
      case ID_GAS:
        putU(m_fifo, static_cast<uint64_t>(llround(m_sim.gas)), 4);
        break;
      default:
        m_fifo.resize(m_fifo.size() + eventSize(id) - 1, 0);
        break;
    }
  }
}

///////////////////////////////////////////////////////////////////////////////
// isVirtual
//
// The virtual sensors of the simulated firmware
//

bool
CBhiSim::isVirtual(uint8_t id) const
{
  switch (id) {
    case ID_ACC:
    case ID_GYRO:
    case ID_LACC:
      return true;
    case ID_GRA:
      return m_sim.bGravity;
    case ID_MAG:
    case ID_ORI:
      return m_sim.bHeading;
    case ID_TEMP:
      return m_sim.bTemperature;
    case ID_BARO:
      return m_sim.bPressure;
    case ID_HUM:
      return m_sim.bHumidity;
    case ID_GAS:
      return m_sim.bGas;
    default:
      return false;
  }
}

///////////////////////////////////////////////////////////////////////////////
// defaultRange
//

uint16_t
CBhiSim::defaultRange(uint8_t id) const
{
  switch (id) {
    case ID_ACC:
    case ID_GRA:
    case ID_LACC:
      return 8; // g
    case ID_GYRO:
      return 2000; // °/s
    case ID_MAG:
      return 2500; // µT
    default:
      return 0;
  }
}

///////////////////////////////////////////////////////////////////////////////
// eventSize
//
// The size of a sample, with its sensor id
//

uint8_t
CBhiSim::eventSize(uint8_t id) const
{
  switch (id) {
    case ID_TEMP:
      return 3;
    case ID_BARO:
      return 4;
    case ID_HUM:
      return 2;
    case ID_GAS:
      return 5;
    default:
      return 7;
  }
}
