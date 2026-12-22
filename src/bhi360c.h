// bhi360c.h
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
//  A C layer on Bosch's BHI360_SensorAPI
//  (github.com/boschsensortec/BHI360_SensorAPI). Its headers have C99
//  designated array initializers, which C++ does not take, so bhi360api.cpp
//  reaches the API through these functions.
//

#ifndef BHI360C_H
#define BHI360C_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef int8_t (*bhi360c_read_t)(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf);
typedef int8_t (*bhi360c_write_t)(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf);
typedef void (*bhi360c_delay_t)(uint32_t us, void *intf);
// pdata is the sample after the sensor id, size its length
typedef void (*bhi360c_callback_t)(uint8_t sensorId, const uint8_t *pdata, uint8_t size, void *ref);

typedef struct bhi360c bhi360c_t;

bhi360c_t *
bhi360c_create(void);
void
bhi360c_destroy(bhi360c_t *p);

int8_t
bhi360c_init(bhi360c_t *p,
             bool bSpi,
             bhi360c_read_t read,
             bhi360c_write_t write,
             bhi360c_delay_t delay,
             uint32_t rwLen,
             void *intf);
int8_t
bhi360c_soft_reset(bhi360c_t *p);
int8_t
bhi360c_get_product_id(bhi360c_t *p, uint8_t *id);
int8_t
bhi360c_get_chip_id(bhi360c_t *p, uint8_t *id);
int8_t
bhi360c_get_kernel_version(bhi360c_t *p, uint16_t *version);
int8_t
bhi360c_get_boot_status(bhi360c_t *p, uint8_t *status);
int8_t
bhi360c_get_error_value(bhi360c_t *p, uint8_t *error);
int8_t
bhi360c_setup_host_interface(bhi360c_t *p);
int8_t
bhi360c_upload_firmware(bhi360c_t *p, const uint8_t *pfw, uint32_t len);
int8_t
bhi360c_boot_from_ram(bhi360c_t *p);
int8_t
bhi360c_register_callback(bhi360c_t *p, uint8_t sensorId, bhi360c_callback_t callback, void *ref);
int8_t
bhi360c_update_virtual_sensor_list(bhi360c_t *p);
bool
bhi360c_is_present(bhi360c_t *p, uint8_t sensorId);
int8_t
bhi360c_set_sensor_config(bhi360c_t *p, uint8_t sensorId, float rate, uint32_t latency);
int8_t
bhi360c_set_sensor_range(bhi360c_t *p, uint8_t sensorId, uint16_t range);
int8_t
bhi360c_get_sensor_range(bhi360c_t *p, uint8_t sensorId, uint16_t *range);
int8_t
bhi360c_process_fifo(bhi360c_t *p, uint8_t *pbuf, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif
