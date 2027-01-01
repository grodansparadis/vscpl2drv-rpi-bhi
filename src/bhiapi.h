// bhiapi.h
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
//  The two Bosch Sensor APIs behind one interface: BHI2xy_SensorAPI (BHy2:
//  the BHI260AP, and the BHI260AB and BHA260AB) and BHI360_SensorAPI. They
//  speak the same host interface, with their own names; bhy2api.cpp and
//  bhi360api.cpp adapt them.
//

#if !defined(VSCP_BHIAPI_H__INCLUDED_)
#define VSCP_BHIAPI_H__INCLUDED_

#include <stdint.h>

// The bus functions the APIs call (intf is the CBhi of the chip)
typedef int8_t (*bhi_read_t)(uint8_t reg, uint8_t *pdata, uint32_t len, void *intf);
typedef int8_t (*bhi_write_t)(uint8_t reg, const uint8_t *pdata, uint32_t len, void *intf);
typedef void (*bhi_delay_t)(uint32_t us, void *intf);

// A sample of a virtual sensor out of the FIFO: data and size are its
// payload, after the sensor id
typedef void (*bhi_callback_t)(uint8_t sensorId, const uint8_t *pdata, uint8_t size, void *ref);

class CBhiApi {

public:
  virtual ~CBhiApi(void) {}

  /*!
    @brief The API for the BHI260AP (and BHI260AB, BHA260AB)
  */
  static CBhiApi *createBhy2(void);

  /*!
    @brief The API for the BHI360
  */
  static CBhiApi *createBhi360(void);

  // Each returns the API's result: 0 on success, a negative error code
  // (the same in both APIs) on failure

  virtual int8_t init(bool bSpi, bhi_read_t read, bhi_write_t write, bhi_delay_t delay, uint32_t rwLen, void *intf) = 0;
  virtual int8_t softReset(void)                                                                                    = 0;
  virtual int8_t getProductId(uint8_t &id)                                                                          = 0;
  virtual int8_t getChipId(uint8_t &id)                                                                             = 0;
  virtual int8_t getKernelVersion(uint16_t &version)                                                                = 0;
  virtual int8_t getBootStatus(uint8_t &status)                                                                     = 0;
  virtual int8_t getErrorValue(uint8_t &error)                                                                      = 0;

  /*!
    @brief The FIFOs of the host interface: the wake-up and non-wake-up
      FIFOs on, the status FIFO (asynchronous status) and debug off, the
      interrupt pin active high, level triggered, push-pull (not used)
  */
  virtual int8_t setupHostInterface(void) = 0;

  virtual int8_t uploadFirmware(const uint8_t *pfw, uint32_t len)                       = 0;
  virtual int8_t bootFromRam(void)                                                      = 0;
  virtual int8_t registerCallback(uint8_t sensorId, bhi_callback_t callback, void *ref) = 0;

  /*!
    @brief Read which virtual sensors the firmware has, and their sample
      sizes (needed to parse the FIFO)
  */
  virtual int8_t updateVirtualSensorList(void) = 0;

  /*!
    @brief True if the firmware has the virtual sensor (after
      updateVirtualSensorList)
  */
  virtual bool isPresent(uint8_t sensorId) = 0;

  virtual int8_t setSensorConfig(uint8_t sensorId, float rate, uint32_t latency) = 0;
  virtual int8_t setSensorRange(uint8_t sensorId, uint16_t range)                = 0;
  virtual int8_t getSensorRange(uint8_t sensorId, uint16_t &range)               = 0;

  /*!
    @brief Read the FIFOs and call the callbacks of the samples in them
  */
  virtual int8_t processFifo(uint8_t *pbuf, uint32_t size) = 0;
};

#endif
