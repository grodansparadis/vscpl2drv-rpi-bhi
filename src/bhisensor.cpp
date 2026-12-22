// bhisensor.cpp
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
//  The chip layer of the BHI driver (see bhisensor.h).
//

#include <math.h>
#include <string.h>
#include <unistd.h>

#include <fstream>
#include <iterator>

#include "bhisensor.h"
#include "bhisim.h"

#if !defined(BHI_FIRMWARE_DIR)
#define BHI_FIRMWARE_DIR "/usr/local/share/vscpl2drv-rpi-bhi/firmware"
#endif

// Host interface registers read without the Bosch API (probe)
#define REG_PRODUCT_ID 0x1C
#define REG_CHIP_ID    0x2B

#define BHI_PRODUCT_ID     0x89 // BHI260AP, BHI260AB, BHA260AB and BHI360
#define BHI_CHIP_ID_BHI360 0x7A

// Boot status: the host interface is ready (for the firmware upload)
#define BST_HOST_INTERFACE_READY 0x10

// The most bytes in one bus transfer (the APIs split longer ones)
#define BHI_RW_LEN 256

// The FIFO buffer of the Bosch API
#define BHI_WORK_BUFFER_SIZE 4096

// The largest firmware file read (they are 100-200 KB)
#define BHI_MAX_FIRMWARE_SIZE (2 * 1024 * 1024)

///////////////////////////////////////////////////////////////////////////////
// Little endian
//

static double
getS16(const uint8_t *p)
{
  return static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8)));
}

///////////////////////////////////////////////////////////////////////////////
// CBhi
//

CBhi::CBhi(void)
  : m_chip(IMU_CHIP_AUTO)
  , m_bus(BUS_I2C)
  , m_psim(NULL)
  , m_bSimPresent(false)
  , m_bOpen(false)
  , m_bInitialized(false)
  , m_papi(NULL)
  , m_settings()
  , m_accelId(BHI_ID_ACC)
  , m_gravityId(BHI_ID_GRA)
  , m_work(BHI_WORK_BUFFER_SIZE)
{
  m_where.address = 0;
  for (double &s : m_scale) {
    s = 0;
  }
  clearSums();
}

CBhi::~CBhi(void)
{
  close();
}

///////////////////////////////////////////////////////////////////////////////
// chipFromName
//

bool
CBhi::chipFromName(const std::string &name, int &chip)
{
  if ("auto" == name) {
    chip = IMU_CHIP_AUTO;
    return true;
  }
  if ("bhi260ap" == name) {
    chip = BHI_CHIP_BHI260AP;
    return true;
  }
  if ("bhi360" == name) {
    chip = BHI_CHIP_BHI360;
    return true;
  }
  return false;
}

///////////////////////////////////////////////////////////////////////////////
// chipName
//

const char *
CBhi::chipName(int chip)
{
  switch (chip) {
    case BHI_CHIP_BHI260AP:
      return "BHI260AP";
    case BHI_CHIP_BHI360:
      return "BHI360";
    default:
      return "BHI";
  }
}

///////////////////////////////////////////////////////////////////////////////
// autodetectAddresses
//

std::vector<uint8_t>
CBhi::autodetectAddresses(void)
{
  return { 0x28, 0x29 };
}

///////////////////////////////////////////////////////////////////////////////
// defaultFirmware
//
// Bosch's firmware for the chip alone (no auxiliary sensors)
//

const char *
CBhi::defaultFirmware(int chip)
{
  return (BHI_CHIP_BHI360 == chip) ? "Bosch_Shuttle3_BHI360_bsxsam.fw" : "BHI260AP.fw";
}

///////////////////////////////////////////////////////////////////////////////
// firmwarePath
//

std::string
CBhi::firmwarePath(const std::string &firmware, const std::string &folder, int chip)
{
  std::string name = firmware.empty() ? defaultFirmware(chip) : firmware;
  if (std::string::npos != name.find('/')) {
    return name;
  }
  std::string dir = folder.empty() ? std::string(BHI_FIRMWARE_DIR) : folder;
  while ((dir.size() > 1) && ('/' == dir.back())) {
    dir.pop_back();
  }
  return dir + ((BHI_CHIP_BHI360 == chip) ? "/bhi360/" : "/bhi260ap/") + name;
}

///////////////////////////////////////////////////////////////////////////////
// create
//

CBhi *
CBhi::create(const imu_where_t &where, int chip, uint32_t spiSpeed, std::string &errmsg)
{
  // Simulated sensor (see CBhiSim::parse). It answers at 0x28.
  // "simulate:none" is no sensor: it does not answer.
  if (0 == where.device.rfind(IMU_SIMULATE, 0)) {
    std::string what = where.device.substr(strlen(IMU_SIMULATE));
    bhi_sim_t sim    = bhi_sim_t();
    bool bPresent    = false;
    if ("none" != what) {
      if (!CBhiSim::parse(what, sim)) {
        errmsg = "'" + where.device +
                 "' is not a simulated sensor (simulate:<x g>,<y g>,<z g>,<x °/s>,<y °/s>,<z °/s> and maybe "
                 "temperature=<°C>, heading=<°>, pressure=<Pa>, humidity=<%RH>, gas=<Ω>, bhi360, nogravity; "
                 "-16-16 g, -2000-2000 °/s; or simulate:none)";
        return NULL;
      }
      bPresent = (0x28 == where.address);
    }
    if (IMU_CHIP_AUTO == chip) {
      if (!bPresent) {
        errmsg = IMU_NO_ANSWER;
        return NULL;
      }
      chip = sim.bBhi360 ? BHI_CHIP_BHI360 : BHI_CHIP_BHI260AP;
    }
    CBhi *p = new CBhi();
    if (!p->openBus(where, spiSpeed, errmsg)) {
      delete p;
      return NULL;
    }
    p->m_chip        = chip;
    p->m_psim        = new CBhiSim(sim);
    p->m_bSimPresent = bPresent;
    return p;
  }

  // The product id tells if it is a BHI, the chip id which
  if (IMU_CHIP_AUTO == chip) {
    uint8_t productId = 0;
    uint8_t chipId    = 0;
    if (!probe(where, spiSpeed, productId, chipId, errmsg)) {
      return NULL;
    }
    if (BHI_PRODUCT_ID != productId) {
      char buf[80];
      snprintf(buf, sizeof(buf), "is not a BHI260AP or BHI360 (product id 0x%02X)", productId);
      errmsg = buf;
      return NULL;
    }
    chip = (BHI_CHIP_ID_BHI360 == chipId) ? BHI_CHIP_BHI360 : BHI_CHIP_BHI260AP;
  }

  CBhi *p = new CBhi();
  if (!p->openBus(where, spiSpeed, errmsg)) {
    delete p;
    return NULL;
  }
  p->m_chip = chip;
  return p;
}

///////////////////////////////////////////////////////////////////////////////
// probe
//

bool
CBhi::probe(const imu_where_t &where, uint32_t spiSpeed, uint8_t &productId, uint8_t &chipId, std::string &errmsg)
{
  CBhi chip;
  if (!chip.openBus(where, spiSpeed, errmsg)) {
    return false;
  }
  if ((0 != apiRead(REG_PRODUCT_ID, &productId, 1, &chip)) || (0 != apiRead(REG_CHIP_ID, &chipId, 1, &chip))) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  // With nothing on SPI the bits read are all 0 or all 1
  if ((BUS_SPI == chip.m_bus) && ((0x00 == productId) || (0xFF == productId))) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// openBus
//

bool
CBhi::openBus(const imu_where_t &where, uint32_t spiSpeed, std::string &errmsg)
{
  close();
  m_where        = where;
  m_bInitialized = false;

  if (0 == where.device.rfind(IMU_SIMULATE, 0)) {
    m_bus   = BUS_SIM;
    m_bOpen = true;
    return true;
  }

  if (0 == where.device.rfind(IMU_SPIDEV, 0)) {
    m_bus = BUS_SPI;
    // SPI mode 0 (the chip also takes mode 3)
    if (!m_spi.open(where.device, spiSpeed, 0, errmsg)) {
      return false;
    }
    m_bOpen = true;
    return true;
  }

  m_bus = BUS_I2C;
  if (!m_i2c.open(where.device, where.address, errmsg)) {
    return false;
  }
  m_bOpen = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// close
//

void
CBhi::close(void)
{
  m_i2c.close();
  m_spi.close();
  delete m_psim;
  m_psim = NULL;
  delete m_papi;
  m_papi         = NULL;
  m_bOpen        = false;
  m_bInitialized = false;
}

///////////////////////////////////////////////////////////////////////////////
// apiRead
//
// With SPI the API has set the read bit of the register
//

int8_t
CBhi::apiRead(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf)
{
  CBhi *p = static_cast<CBhi *>(intf);
  if ((NULL == p) || !p->m_bOpen || (NULL == pdata) || (0 == len)) {
    return -1;
  }
  switch (p->m_bus) {
    case BUS_SIM:
      if (!p->m_bSimPresent || (NULL == p->m_psim)) {
        return -1;
      }
      return p->m_psim->read(reg, pdata, len) ? 0 : -1;
    case BUS_SPI: {
      std::vector<uint8_t> tx(len + 1, 0);
      std::vector<uint8_t> rx(len + 1, 0);
      tx[0] = reg;
      if (!p->m_spi.transfer(tx.data(), rx.data(), len + 1)) {
        return -1;
      }
      memcpy(pdata, rx.data() + 1, len);
      return 0;
    }
    default:
      return p->m_i2c.writeRead(&reg, 1, pdata, len) ? 0 : -1;
  }
}

///////////////////////////////////////////////////////////////////////////////
// apiWrite
//

int8_t
CBhi::apiWrite(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf)
{
  CBhi *p = static_cast<CBhi *>(intf);
  if ((NULL == p) || !p->m_bOpen || (NULL == pdata) || (0 == len)) {
    return -1;
  }
  if (BUS_SIM == p->m_bus) {
    if (!p->m_bSimPresent || (NULL == p->m_psim)) {
      return -1;
    }
    return p->m_psim->write(reg, pdata, len) ? 0 : -1;
  }

  std::vector<uint8_t> buf(len + 1);
  buf[0] = reg;
  memcpy(buf.data() + 1, pdata, len);
  if (BUS_SPI == p->m_bus) {
    std::vector<uint8_t> rx(len + 1, 0);
    return p->m_spi.transfer(buf.data(), rx.data(), len + 1) ? 0 : -1;
  }
  return p->m_i2c.write(buf.data(), len + 1) ? 0 : -1;
}

///////////////////////////////////////////////////////////////////////////////
// apiDelay
//
// The simulated chip is never busy
//

void
CBhi::apiDelay(uint32_t us, void *intf)
{
  const CBhi *p = static_cast<const CBhi *>(intf);
  if ((NULL != p) && (BUS_SIM == p->m_bus)) {
    return;
  }
  usleep(us);
}

///////////////////////////////////////////////////////////////////////////////
// apiError
//

std::string
CBhi::apiError(int8_t rslt)
{
  static const char *texts[] = { "",
                                 "null pointer",
                                 "invalid parameter",
                                 "bus error (the chip does not answer)",
                                 "not a firmware image (wrong magic number)",
                                 "timeout",
                                 "buffer too small",
                                 "invalid FIFO type",
                                 "invalid event size",
                                 "parameter not set",
                                 "too many sensors" };
  std::string text;
  if ((rslt < 0) && (rslt >= -10)) {
    text = texts[-rslt];
  }
  else {
    text = "error " + std::to_string(rslt);
  }
  // The chip's own error value
  uint8_t error = 0;
  if ((NULL != m_papi) && (0 == m_papi->getErrorValue(error)) && (0 != error)) {
    char buf[40];
    snprintf(buf, sizeof(buf), "; chip error 0x%02X", error);
    text += buf;
  }
  return text;
}

///////////////////////////////////////////////////////////////////////////////
// init
//

bool
CBhi::init(const bhi_settings_t &settings, std::string &errmsg)
{
  m_bInitialized = false;
  m_settings     = settings;
  m_description.clear();
  delete m_papi;
  m_papi = (BHI_CHIP_BHI360 == m_chip) ? CBhiApi::createBhi360() : CBhiApi::createBhy2();

  int8_t rslt = m_papi->init(BUS_SPI == m_bus, apiRead, apiWrite, apiDelay, BHI_RW_LEN, this);
  if (0 != rslt) {
    errmsg = "the Bosch API does not start: " + apiError(rslt);
    return false;
  }

  // Reset, and check that it is the chip
  rslt = m_papi->softReset();
  if (0 != rslt) {
    errmsg = (-3 == rslt) ? IMU_NO_ANSWER : "does not reset: " + apiError(rslt);
    return false;
  }
  uint8_t productId = 0;
  uint8_t chipId    = 0;
  if ((0 != m_papi->getProductId(productId)) || (0 != m_papi->getChipId(chipId))) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (BHI_PRODUCT_ID != productId) {
    char buf[80];
    snprintf(buf, sizeof(buf), "is not a %s (product id 0x%02X)", chipName(), productId);
    errmsg = buf;
    return false;
  }
  if ((BHI_CHIP_ID_BHI360 == chipId) != (BHI_CHIP_BHI360 == m_chip)) {
    char buf[80];
    snprintf(buf,
             sizeof(buf),
             "is not a %s (chip id 0x%02X: a %s)",
             chipName(),
             chipId,
             (BHI_CHIP_ID_BHI360 == chipId) ? "BHI360" : "BHI260");
    errmsg = buf;
    return false;
  }

  rslt = m_papi->setupHostInterface();
  if (0 != rslt) {
    errmsg = "host interface setup failed: " + apiError(rslt);
    return false;
  }
  uint8_t bootStatus = 0;
  rslt               = m_papi->getBootStatus(bootStatus);
  if ((0 != rslt) || !(bootStatus & BST_HOST_INTERFACE_READY)) {
    errmsg = "is not ready for its firmware" + ((0 != rslt) ? ": " + apiError(rslt) : std::string());
    return false;
  }

  // The firmware: upload and boot
  std::string path = firmwarePath(settings.firmware, settings.folder, m_chip);
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    errmsg = "cannot read its firmware " + path;
    return false;
  }
  std::vector<uint8_t> image((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  if (image.empty() || (image.size() > BHI_MAX_FIRMWARE_SIZE)) {
    errmsg = "the firmware " + path + " is " + (image.empty() ? "empty" : "too large");
    return false;
  }
  rslt = m_papi->uploadFirmware(image.data(), static_cast<uint32_t>(image.size()));
  if (0 != rslt) {
    errmsg = "the firmware upload of " + path + " failed: " + apiError(rslt);
    return false;
  }
  rslt = m_papi->bootFromRam();
  if (0 != rslt) {
    errmsg = "does not boot the firmware " + path + ": " + apiError(rslt);
    return false;
  }
  uint16_t kernel = 0;
  rslt            = m_papi->getKernelVersion(kernel);
  if ((0 != rslt) || (0 == kernel)) {
    errmsg = "does not run the firmware " + path + ((0 != rslt) ? ": " + apiError(rslt) : std::string());
    return false;
  }

  // The virtual sensors of the firmware. The FIFO is read once first: it
  // has the firmware's start messages.
  static const uint8_t ids[] = { BHI_ID_ACC, BHI_ID_LACC, BHI_ID_GRA,  BHI_ID_GYRO, BHI_ID_MAG,
                                 BHI_ID_ORI, BHI_ID_TEMP, BHI_ID_BARO, BHI_ID_HUM,  BHI_ID_GAS };
  for (uint8_t id : ids) {
    rslt = m_papi->registerCallback(id, onSample, this);
    if (0 != rslt) {
      errmsg = "API setup failed: " + apiError(rslt);
      return false;
    }
  }
  rslt = m_papi->processFifo(m_work.data(), static_cast<uint32_t>(m_work.size()));
  if (0 == rslt) {
    rslt = m_papi->updateVirtualSensorList();
  }
  if (0 != rslt) {
    errmsg = "does not list its virtual sensors: " + apiError(rslt);
    return false;
  }

  // The acceleration (total or linear), and the gravity for the angles (the
  // acceleration if the firmware has no gravity sensor)
  m_accelId   = settings.bLinear ? BHI_ID_LACC : BHI_ID_ACC;
  m_gravityId = m_papi->isPresent(BHI_ID_GRA) ? BHI_ID_GRA : BHI_ID_ACC;
  if (!m_papi->isPresent(m_accelId)) {
    errmsg =
      std::string("the firmware ") + path + " has no " + (settings.bLinear ? "linear acceleration" : "accelerometer");
    return false;
  }

  struct {
    uint8_t id;
    const char *name;
  } sensors[] = { { BHI_ID_ACC, "acceleration" },   { BHI_ID_LACC, "linear acceleration" },
                  { BHI_ID_GRA, "gravity" },        { BHI_ID_GYRO, "angular rate" },
                  { BHI_ID_MAG, "magnetic field" }, { BHI_ID_ORI, "orientation" },
                  { BHI_ID_TEMP, "temperature" },   { BHI_ID_BARO, "pressure" },
                  { BHI_ID_HUM, "humidity" },       { BHI_ID_GAS, "gas resistance" } };
  std::string list;
  m_on.clear();
  for (const auto &s : sensors) {
    bool bWanted = (s.id == m_accelId) || (s.id == m_gravityId) ||
                   ((BHI_ID_ACC != s.id) && (BHI_ID_LACC != s.id) && (BHI_ID_GRA != s.id));
    if (!bWanted || !m_papi->isPresent(s.id)) {
      continue;
    }

    // The ranges of the accelerometer and the gyroscope
    int range = 0;
    if ((BHI_ID_ACC == s.id) || (BHI_ID_LACC == s.id) || (BHI_ID_GRA == s.id)) {
      range = settings.accelRange;
    }
    else if (BHI_ID_GYRO == s.id) {
      range = settings.gyroRange;
    }
    if (range > 0) {
      rslt = m_papi->setSensorRange(s.id, static_cast<uint16_t>(range));
      if (0 != rslt) {
        errmsg = std::string("does not set the range of the ") + s.name + ": " + apiError(rslt);
        return false;
      }
    }

    rslt = m_papi->setSensorConfig(s.id, static_cast<float>(settings.rate), 0);
    if (0 != rslt) {
      errmsg = std::string("does not turn on the ") + s.name + ": " + apiError(rslt);
      return false;
    }
    m_on.push_back(s.id);

    // A vector is in steps of its range / 32768 (g, °/s or µT); the
    // firmware's defaults if it does not tell
    if ((BHI_ID_ACC == s.id) || (BHI_ID_LACC == s.id) || (BHI_ID_GRA == s.id) || (BHI_ID_GYRO == s.id) ||
        (BHI_ID_MAG == s.id)) {
      uint16_t actual = 0;
      rslt            = m_papi->getSensorRange(s.id, actual);
      if (0 != rslt) {
        errmsg = std::string("does not tell the range of the ") + s.name + ": " + apiError(rslt);
        return false;
      }
      if (0 == actual) {
        actual = (BHI_ID_GYRO == s.id) ? 2000 : ((BHI_ID_MAG == s.id) ? 2500 : 8);
      }
      m_scale[s.id] = actual / 32768.0;
      list += std::string(list.empty() ? "" : ", ") + s.name + " (range " + std::to_string(actual) +
              ((BHI_ID_GYRO == s.id) ? " °/s)" : ((BHI_ID_MAG == s.id) ? " µT)" : " g)"));
    }
    else {
      list += std::string(list.empty() ? "" : ", ") + s.name;
    }
  }

  m_description = "kernel " + std::to_string(kernel) + ", firmware " + path + ": " + list;
  clearSums();
  m_bInitialized = true;
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// process
//

bool
CBhi::process(std::string &errmsg)
{
  if (!m_bInitialized || (NULL == m_papi)) {
    errmsg = "is not set up";
    return false;
  }

  // A chip that has lost its power has no firmware
  uint16_t kernel = 0;
  int8_t rslt     = m_papi->getKernelVersion(kernel);
  if (0 != rslt) {
    errmsg = IMU_NO_ANSWER;
    return false;
  }
  if (0 == kernel) {
    errmsg         = "has been reset (no firmware)";
    m_bInitialized = false;
    return false;
  }

  rslt = m_papi->processFifo(m_work.data(), static_cast<uint32_t>(m_work.size()));
  if (0 != rslt) {
    errmsg = (-3 == rslt) ? IMU_NO_ANSWER : "FIFO read failed: " + apiError(rslt);
    return false;
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// onSample
//

void
CBhi::onSample(uint8_t sensorId, const uint8_t *pdata, uint8_t size, void *ref)
{
  CBhi *p = static_cast<CBhi *>(ref);
  if ((NULL == p) || (NULL == pdata)) {
    return;
  }

  p->m_count[sensorId]++;

  auto addVector = [&](vector_sum_t &s) {
    if (size >= 6) {
      for (int i = 0; i < 3; i++) {
        s.sum[i] += getS16(pdata + 2 * i) * p->m_scale[sensorId];
      }
      s.n++;
    }
  };

  // Acceleration and gravity: the acceleration may be both (with no gravity
  // sensor)
  if (sensorId == p->m_accelId) {
    addVector(p->m_accel);
  }
  if (sensorId == p->m_gravityId) {
    addVector(p->m_gravity);
  }

  switch (sensorId) {
    case BHI_ID_GYRO:
      addVector(p->m_gyro);
      break;
    case BHI_ID_MAG:
      addVector(p->m_mag);
      break;
    case BHI_ID_ORI:
      // Heading, pitch, roll: 360° is 32768. The heading is averaged as a
      // direction (the average of 359° and 1° is 0°).
      if (size >= 6) {
        double heading = getS16(pdata) * 360.0 / 32768;
        p->m_headingSin += sin(heading * M_PI / 180);
        p->m_headingCos += cos(heading * M_PI / 180);
        p->m_headingN++;
      }
      break;
    case BHI_ID_TEMP: // 1/100 °C
      if (size >= 2) {
        p->m_temperature.sum += getS16(pdata) / 100.0;
        p->m_temperature.n++;
      }
      break;
    case BHI_ID_BARO: // 1/128 Pa
      if (size >= 3) {
        p->m_pressure.sum += (pdata[0] | (pdata[1] << 8) | (pdata[2] << 16)) / 128.0;
        p->m_pressure.n++;
      }
      break;
    case BHI_ID_HUM: // %RH
      if (size >= 1) {
        p->m_humidity.sum += pdata[0];
        p->m_humidity.n++;
      }
      break;
    case BHI_ID_GAS: // Ω
      if (size >= 4) {
        p->m_gas.sum += static_cast<double>(static_cast<uint32_t>(pdata[0] | (pdata[1] << 8) | (pdata[2] << 16)) |
                                            (static_cast<uint32_t>(pdata[3]) << 24));
        p->m_gas.n++;
      }
      break;
    default:
      break;
  }
}

///////////////////////////////////////////////////////////////////////////////
// clearSums
//

void
CBhi::clearSums(void)
{
  for (vector_sum_t *s : { &m_accel, &m_gravity, &m_gyro, &m_mag }) {
    s->sum[0] = s->sum[1] = s->sum[2] = 0;
    s->n                              = 0;
  }
  m_headingSin = m_headingCos = 0;
  m_headingN                  = 0;
  memset(m_count, 0, sizeof(m_count));
  for (value_sum_t *s : { &m_temperature, &m_pressure, &m_humidity, &m_gas }) {
    s->sum = 0;
    s->n   = 0;
  }
}

///////////////////////////////////////////////////////////////////////////////
// hasAllSamples
//

bool
CBhi::hasAllSamples(void) const
{
  for (uint8_t id : m_on) {
    if (0 == m_count[id]) {
      return false;
    }
  }
  return true;
}

///////////////////////////////////////////////////////////////////////////////
// takeAverage
//

bool
CBhi::takeAverage(bhi_data_t &data)
{
  data = bhi_data_t();

  auto average = [](const vector_sum_t &s, double unit, double &x, double &y, double &z) {
    if (0 == s.n) {
      return false;
    }
    x = s.sum[0] / s.n * unit;
    y = s.sum[1] / s.n * unit;
    z = s.sum[2] / s.n * unit;
    return true;
  };
  data.bAccel = average(m_accel, IMU_G, data.ax, data.ay, data.az);
  data.bGyro  = average(m_gyro, 1, data.gx, data.gy, data.gz);
  data.bMag   = average(m_mag, 1, data.mx, data.my, data.mz);

  // Pitch and roll of the gravity, as the IMU drivers: none if it is too
  // small to have a direction (falling, or no samples). + 0.0 turns -0 into
  // 0.
  double gx, gy, gz;
  if (average(m_gravity, 1, gx, gy, gz) && (sqrt(gx * gx + gy * gy + gz * gz) >= 0.1)) {
    data.bAngles = true;
    data.pitch   = atan2(-gx, sqrt(gy * gy + gz * gz)) * 180 / M_PI + 0.0;
    data.roll    = atan2(gy, gz) * 180 / M_PI + 0.0;
  }

  if (m_headingN > 0) {
    data.bHeading = true;
    data.heading  = atan2(m_headingSin, m_headingCos) * 180 / M_PI;
    if (data.heading < 0) {
      data.heading += 360;
    }
    if (data.heading >= 360) {
      data.heading -= 360;
    }
  }

  auto value = [](const value_sum_t &s, double &v) {
    if (0 == s.n) {
      return false;
    }
    v = s.sum / s.n;
    return true;
  };
  data.bTemperature = value(m_temperature, data.temperature);
  data.bPressure    = value(m_pressure, data.pressure);
  data.bHumidity    = value(m_humidity, data.humidity);
  data.bGas         = value(m_gas, data.gas);

  bool bAny = data.bAccel || data.bAngles || data.bGyro || data.bMag || data.bHeading || data.bTemperature ||
              data.bPressure || data.bHumidity || data.bGas;
  clearSums();
  return bAny;
}
