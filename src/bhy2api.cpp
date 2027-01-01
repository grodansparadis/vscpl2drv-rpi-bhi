// bhy2api.cpp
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
//  CBhiApi on Bosch's BHI2xy_SensorAPI
//  (github.com/boschsensortec/BHI2xy_SensorAPI). bhi360api.cpp does the same
//  on BHI360_SensorAPI, through a C layer.
//

#include <string.h>

#include "bhiapi.h"

extern "C" {
#include "bhy2.h"
}

// The virtual sensor ids the driver uses are the same in both APIs
static_assert(BHY2_SENSOR_ID_ACC == 4 && BHY2_SENSOR_ID_GYRO == 13 && BHY2_SENSOR_ID_MAG == 22 &&
                BHY2_SENSOR_ID_GRA == 28 && BHY2_SENSOR_ID_LACC == 31 && BHY2_SENSOR_ID_ORI == 43 &&
                BHY2_SENSOR_ID_TEMP == 128 && BHY2_SENSOR_ID_BARO == 129 && BHY2_SENSOR_ID_HUM == 130 &&
                BHY2_SENSOR_ID_GAS == 131,
              "BHy2 virtual sensor ids");
static_assert(BHY2_OK == 0 && BHY2_E_NULL_PTR == -1 && BHY2_E_IO == -3 && BHY2_E_MAGIC == -4 && BHY2_E_TIMEOUT == -5,
              "BHy2 error codes");

namespace {

class CBhy2Api : public CBhiApi {

public:
  CBhy2Api(void)
  {
    memset(&m_dev, 0, sizeof(m_dev));
    memset(m_callbacks, 0, sizeof(m_callbacks));
  }

  int8_t init(bool bSpi, bhi_read_t read, bhi_write_t write, bhi_delay_t delay, uint32_t rwLen, void *intf) override
  {
    return bhy2_init(bSpi ? BHY2_SPI_INTERFACE : BHY2_I2C_INTERFACE, read, write, delay, rwLen, intf, &m_dev);
  }

  int8_t softReset(void) override { return bhy2_soft_reset(&m_dev); }
  int8_t getProductId(uint8_t &id) override { return bhy2_get_product_id(&id, &m_dev); }
  int8_t getChipId(uint8_t &id) override { return bhy2_get_chip_id(&id, &m_dev); }
  int8_t getKernelVersion(uint16_t &version) override { return bhy2_get_kernel_version(&version, &m_dev); }
  int8_t getBootStatus(uint8_t &status) override { return bhy2_get_boot_status(&status, &m_dev); }
  int8_t getErrorValue(uint8_t &error) override { return bhy2_get_error_value(&error, &m_dev); }

  int8_t setupHostInterface(void) override
  {
    int8_t rslt = bhy2_set_host_interrupt_ctrl(BHY2_ICTL_DISABLE_STATUS_FIFO | BHY2_ICTL_DISABLE_DEBUG, &m_dev);
    if (BHY2_OK == rslt) {
      rslt = bhy2_set_host_intf_ctrl(0, &m_dev);
    }
    return rslt;
  }

  int8_t uploadFirmware(const uint8_t *pfw, uint32_t len) override
  {
    return bhy2_upload_firmware_to_ram(pfw, len, &m_dev);
  }

  int8_t bootFromRam(void) override { return bhy2_boot_from_ram(&m_dev); }

  int8_t registerCallback(uint8_t sensorId, bhi_callback_t callback, void *ref) override
  {
    m_callbacks[sensorId].callback = callback;
    m_callbacks[sensorId].ref      = ref;
    return bhy2_register_fifo_parse_callback(sensorId, trampoline, &m_callbacks[sensorId], &m_dev);
  }

  int8_t updateVirtualSensorList(void) override { return bhy2_update_virtual_sensor_list(&m_dev); }

  bool isPresent(uint8_t sensorId) override { return 0 != (m_dev.present_buff[sensorId / 8] & (1 << (sensorId % 8))); }

  int8_t setSensorConfig(uint8_t sensorId, float rate, uint32_t latency) override
  {
    return bhy2_set_virt_sensor_cfg(sensorId, rate, latency, &m_dev);
  }

  int8_t setSensorRange(uint8_t sensorId, uint16_t range) override
  {
    return bhy2_set_virt_sensor_range(sensorId, range, &m_dev);
  }

  int8_t getSensorRange(uint8_t sensorId, uint16_t &range) override
  {
    struct bhy2_virt_sensor_conf conf;
    memset(&conf, 0, sizeof(conf));
    int8_t rslt = bhy2_get_virt_sensor_cfg(sensorId, &conf, &m_dev);
    range       = conf.range;
    return rslt;
  }

  int8_t processFifo(uint8_t *pbuf, uint32_t size) override { return bhy2_get_and_process_fifo(pbuf, size, &m_dev); }

private:
  struct callback_t {
    bhi_callback_t callback;
    void *ref;
  };

  static void trampoline(const struct bhy2_fifo_parse_data_info *pinfo, void *ref)
  {
    const callback_t *pcb = static_cast<const callback_t *>(ref);
    // data_size counts the sensor id before the payload
    if ((NULL != pinfo) && (NULL != pcb) && (NULL != pcb->callback) && (pinfo->data_size > 0)) {
      pcb->callback(pinfo->sensor_id, pinfo->data_ptr, static_cast<uint8_t>(pinfo->data_size - 1), pcb->ref);
    }
  }

  struct bhy2_dev m_dev;
  callback_t m_callbacks[256];
};

} // namespace

CBhiApi *
CBhiApi::createBhy2(void)
{
  return new CBhy2Api();
}
