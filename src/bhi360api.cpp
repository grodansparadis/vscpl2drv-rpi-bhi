// bhi360api.cpp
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
//  CBhiApi on Bosch's BHI360_SensorAPI
//  (github.com/boschsensortec/BHI360_SensorAPI), through the C layer in
//  bhi360c.c: the API's headers are C only. bhy2api.cpp does the same on
//  BHI2xy_SensorAPI.
//

#include <cstddef>

#include "bhiapi.h"
#include "bhi360c.h"

namespace {

class CBhi360Api : public CBhiApi {

public:
  CBhi360Api(void) { m_p = bhi360c_create(); }
  ~CBhi360Api(void) { bhi360c_destroy(m_p); }

  int8_t init(bool bSpi, bhi_read_t read, bhi_write_t write, bhi_delay_t delay, uint32_t rwLen, void *intf) override
  {
    if (NULL == m_p) {
      return -1; // BHI360_E_NULL_PTR
    }
    return bhi360c_init(m_p, bSpi, read, write, delay, rwLen, intf);
  }

  int8_t softReset(void) override { return bhi360c_soft_reset(m_p); }
  int8_t getProductId(uint8_t &id) override { return bhi360c_get_product_id(m_p, &id); }
  int8_t getChipId(uint8_t &id) override { return bhi360c_get_chip_id(m_p, &id); }
  int8_t getKernelVersion(uint16_t &version) override { return bhi360c_get_kernel_version(m_p, &version); }
  int8_t getBootStatus(uint8_t &status) override { return bhi360c_get_boot_status(m_p, &status); }
  int8_t getErrorValue(uint8_t &error) override { return bhi360c_get_error_value(m_p, &error); }
  int8_t setupHostInterface(void) override { return bhi360c_setup_host_interface(m_p); }

  int8_t uploadFirmware(const uint8_t *pfw, uint32_t len) override { return bhi360c_upload_firmware(m_p, pfw, len); }

  int8_t bootFromRam(void) override { return bhi360c_boot_from_ram(m_p); }

  int8_t registerCallback(uint8_t sensorId, bhi_callback_t callback, void *ref) override
  {
    return bhi360c_register_callback(m_p, sensorId, callback, ref);
  }

  int8_t updateVirtualSensorList(void) override { return bhi360c_update_virtual_sensor_list(m_p); }
  bool isPresent(uint8_t sensorId) override { return bhi360c_is_present(m_p, sensorId); }

  int8_t setSensorConfig(uint8_t sensorId, float rate, uint32_t latency) override
  {
    return bhi360c_set_sensor_config(m_p, sensorId, rate, latency);
  }

  int8_t setSensorRange(uint8_t sensorId, uint16_t range) override
  {
    return bhi360c_set_sensor_range(m_p, sensorId, range);
  }

  int8_t getSensorRange(uint8_t sensorId, uint16_t &range) override
  {
    return bhi360c_get_sensor_range(m_p, sensorId, &range);
  }

  int8_t processFifo(uint8_t *pbuf, uint32_t size) override { return bhi360c_process_fifo(m_p, pbuf, size); }

private:
  bhi360c_t *m_p;
};

} // namespace

CBhiApi *
CBhiApi::createBhi360(void)
{
  return new CBhi360Api();
}
