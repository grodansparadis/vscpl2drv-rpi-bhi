// bhi360c.c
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
//  A C layer on Bosch's BHI360_SensorAPI, see bhi360c.h.
//

#include <stdlib.h>
#include <string.h>

#include "bhi360.h"
#include "bhi360_virtual_sensor_conf_param.h"

#include "bhi360c.h"

struct callback {
  bhi360c_callback_t callback;
  void *ref;
};

struct bhi360c {
  struct bhi360_dev dev;
  struct callback callbacks[256];
};

bhi360c_t *
bhi360c_create(void)
{
  return (bhi360c_t *) calloc(1, sizeof(bhi360c_t));
}

void
bhi360c_destroy(bhi360c_t *p)
{
  free(p);
}

int8_t
bhi360c_init(bhi360c_t *p,
             bool bSpi,
             bhi360c_read_t read,
             bhi360c_write_t write,
             bhi360c_delay_t delay,
             uint32_t rwLen,
             void *intf)
{
  return bhi360_init(bSpi ? BHI360_SPI_INTERFACE : BHI360_I2C_INTERFACE, read, write, delay, rwLen, intf, &p->dev);
}

int8_t
bhi360c_soft_reset(bhi360c_t *p)
{
  return bhi360_soft_reset(&p->dev);
}

int8_t
bhi360c_get_product_id(bhi360c_t *p, uint8_t *id)
{
  return bhi360_get_product_id(id, &p->dev);
}

int8_t
bhi360c_get_chip_id(bhi360c_t *p, uint8_t *id)
{
  return bhi360_get_chip_id(id, &p->dev);
}

int8_t
bhi360c_get_kernel_version(bhi360c_t *p, uint16_t *version)
{
  return bhi360_get_kernel_version(version, &p->dev);
}

int8_t
bhi360c_get_boot_status(bhi360c_t *p, uint8_t *status)
{
  return bhi360_get_boot_status(status, &p->dev);
}

int8_t
bhi360c_get_error_value(bhi360c_t *p, uint8_t *error)
{
  return bhi360_get_error_value(error, &p->dev);
}

int8_t
bhi360c_setup_host_interface(bhi360c_t *p)
{
  int8_t rslt = bhi360_set_host_interrupt_ctrl(BHI360_ICTL_DISABLE_STATUS_FIFO | BHI360_ICTL_DISABLE_DEBUG, &p->dev);
  if (BHI360_OK == rslt) {
    rslt = bhi360_set_host_intf_ctrl(0, &p->dev);
  }
  return rslt;
}

int8_t
bhi360c_upload_firmware(bhi360c_t *p, const uint8_t *pfw, uint32_t len)
{
  return bhi360_upload_firmware_to_ram(pfw, len, &p->dev);
}

int8_t
bhi360c_boot_from_ram(bhi360c_t *p)
{
  return bhi360_boot_from_ram(&p->dev);
}

static void
trampoline(const struct bhi360_fifo_parse_data_info *pinfo, void *ref)
{
  const struct callback *pcb = (const struct callback *) ref;
  // data_size counts the sensor id before the payload
  if ((NULL != pinfo) && (NULL != pcb) && (NULL != pcb->callback) && (pinfo->data_size > 0)) {
    pcb->callback(pinfo->sensor_id, pinfo->data_ptr, (uint8_t) (pinfo->data_size - 1), pcb->ref);
  }
}

int8_t
bhi360c_register_callback(bhi360c_t *p, uint8_t sensorId, bhi360c_callback_t callback, void *ref)
{
  p->callbacks[sensorId].callback = callback;
  p->callbacks[sensorId].ref      = ref;
  return bhi360_register_fifo_parse_callback(sensorId, trampoline, &p->callbacks[sensorId], &p->dev);
}

int8_t
bhi360c_update_virtual_sensor_list(bhi360c_t *p)
{
  return bhi360_update_virtual_sensor_list(&p->dev);
}

bool
bhi360c_is_present(bhi360c_t *p, uint8_t sensorId)
{
  return 0 != (p->dev.present_buff[sensorId / 8] & (1 << (sensorId % 8)));
}

int8_t
bhi360c_set_sensor_config(bhi360c_t *p, uint8_t sensorId, float rate, uint32_t latency)
{
  struct bhi360_virtual_sensor_conf_param_conf conf;
  memset(&conf, 0, sizeof(conf));
  conf.sample_rate = rate;
  conf.latency     = latency;
  return bhi360_virtual_sensor_conf_param_set_cfg(sensorId, &conf, &p->dev);
}

int8_t
bhi360c_set_sensor_range(bhi360c_t *p, uint8_t sensorId, uint16_t range)
{
  return bhi360_set_virt_sensor_range(sensorId, range, &p->dev);
}

int8_t
bhi360c_get_sensor_range(bhi360c_t *p, uint8_t sensorId, uint16_t *range)
{
  struct bhi360_virtual_sensor_conf_param_conf conf;
  memset(&conf, 0, sizeof(conf));
  int8_t rslt = bhi360_virtual_sensor_conf_param_get_cfg(sensorId, &conf, &p->dev);
  *range      = conf.range;
  return rslt;
}

int8_t
bhi360c_process_fifo(bhi360c_t *p, uint8_t *pbuf, uint32_t size)
{
  return bhi360_get_and_process_fifo(pbuf, size, &p->dev);
}

// The virtual sensor ids and error codes the driver uses are the same in both APIs
_Static_assert(BHI360_SENSOR_ID_ACC == 4 && BHI360_SENSOR_ID_GYRO == 13 && BHI360_SENSOR_ID_MAG == 22 &&
                 BHI360_SENSOR_ID_GRA == 28 && BHI360_SENSOR_ID_LACC == 31 && BHI360_SENSOR_ID_ORI == 43 &&
                 BHI360_SENSOR_ID_TEMP == 128 && BHI360_SENSOR_ID_BARO == 129 && BHI360_SENSOR_ID_HUM == 130 &&
                 BHI360_SENSOR_ID_GAS == 131,
               "BHI360 virtual sensor ids");
_Static_assert(BHI360_OK == 0 && BHI360_E_NULL_PTR == -1 && BHI360_E_IO == -3 && BHI360_E_MAGIC == -4 &&
                 BHI360_E_TIMEOUT == -5,
               "BHI360 error codes");
