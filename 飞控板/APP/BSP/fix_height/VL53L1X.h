#ifndef __INT_VL53L1X__
#define __INT_VL53L1X__

#include "vl53l1_platform.h"
#include "VL53L1X_api.h"
#include "VL53L1X_calibration.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gpiopin.h"
#define VX_XSHUT_Pin GPIO_PIN_12
#define VX_XSHUT_GPIO_Port GPIOB
#define VL53L1X_PERIOD_MS 24U

// Only TOF_VALID supplies a new height. TOF_WAIT means no new frame yet.
typedef enum { TOF_WAIT, TOF_VALID, TOF_INVALID, TOF_IO_ERROR } ToF_Status;
uint8_t VL53L1X_Init(void);
ToF_Status Int_VL53L1X_TryRead(uint16_t *mm);

#endif // __INT_VL53L1X__
