
/*
 * This file is part of VL53L1 Platform
 *
 * Copyright (c) 2016, STMicroelectronics - All Rights Reserved
 *
 * License terms: BSD 3-clause "New" or "Revised" License.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */

#include "vl53l1_platform.h"
#include "FreeRTOS.h"
#include "task.h"

// Only the range task uses I2C2. The HAL timeout argument is in milliseconds.
#define TOF_I2C_TIMEOUT_MS 4U

int8_t VL53L1_WriteMulti(uint16_t dev, uint16_t reg, uint8_t *buf, uint32_t n)
{
    if (!buf || !n || n > 65535U) return -1;
    return HAL_I2C_Mem_Write(&hi2c2, dev, reg, I2C_MEMADD_SIZE_16BIT,
                             buf, (uint16_t)n, TOF_I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

int8_t VL53L1_ReadMulti(uint16_t dev, uint16_t reg, uint8_t *buf, uint32_t n)
{
    if (!buf || !n || n > 65535U) return -1;
    return HAL_I2C_Mem_Read(&hi2c2, dev, reg, I2C_MEMADD_SIZE_16BIT,
                            buf, (uint16_t)n, TOF_I2C_TIMEOUT_MS) == HAL_OK ? 0 : -1;
}

int8_t VL53L1_WrByte(uint16_t dev, uint16_t reg, uint8_t value)
{
    return VL53L1_WriteMulti(dev, reg, &value, 1);
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t reg, uint16_t value)
{
    uint8_t b[2] = {(uint8_t)(value >> 8), (uint8_t)value};
    return VL53L1_WriteMulti(dev, reg, b, 2);
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t reg, uint32_t value)
{
    uint8_t b[4] = {(uint8_t)(value >> 24), (uint8_t)(value >> 16),
                    (uint8_t)(value >> 8), (uint8_t)value};
    return VL53L1_WriteMulti(dev, reg, b, 4);
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t reg, uint8_t *value)
{
    if (!value) return -1;
    *value = 0;
    return VL53L1_ReadMulti(dev, reg, value, 1);
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t reg, uint16_t *value)
{
    uint8_t b[2];
    if (!value) return -1;
    *value = 0;
    if (VL53L1_ReadMulti(dev, reg, b, 2)) return -1;
    *value = ((uint16_t)b[0] << 8) | b[1];
    return 0;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t reg, uint32_t *value)
{
    uint8_t b[4];
    if (!value) return -1;
    *value = 0;
    if (VL53L1_ReadMulti(dev, reg, b, 4)) return -1;
    *value = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
             ((uint32_t)b[2] << 8) | b[3];
    return 0;
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms)
{
    (void)dev;
    if (wait_ms > 0) vTaskDelay(pdMS_TO_TICKS(wait_ms));
    return 0;
}
