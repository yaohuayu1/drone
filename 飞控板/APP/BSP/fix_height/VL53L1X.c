#include "VL53L1X.h"

static const uint16_t dev = 0x52;
// Application limits for the bench setup, measured from the sensor in mm.
// 40 mm is the VL53L1X minimum. New altitude locks still require >= 220 mm.
#define HEIGHT_MIN_MM 40U
#define HEIGHT_MAX_MM 2000U

uint8_t VL53L1X_Init(void)
{
    uint8_t booted = 0;
    uint16_t i;
    gpio_init(VX_XSHUT_GPIO_Port, VX_XSHUT_Pin, GPIO_MODE_OUTPUT_PP);
    HAL_GPIO_WritePin(VX_XSHUT_GPIO_Port, VX_XSHUT_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(2));
    HAL_GPIO_WritePin(VX_XSHUT_GPIO_Port, VX_XSHUT_Pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(5));

    for (i = 0; i < 50; ++i)
    {
        if (VL53L1X_BootState(dev, &booted) == 0 && (booted & 1U)) break;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    if (i == 50 || VL53L1X_SensorInit(dev) ||
        VL53L1X_SetDistanceMode(dev, 2) ||
        VL53L1X_SetTimingBudgetInMs(dev, 20) ||
        VL53L1X_SetInterMeasurementInMs(dev, VL53L1X_PERIOD_MS) ||
        VL53L1X_StartRanging(dev)) return 0;
    return 1;
}

ToF_Status Int_VL53L1X_TryRead(uint16_t *mm)
{
    VL53L1X_Result_t result;
    uint8_t ready = 0;
    int8_t status;
    if (!mm) return TOF_IO_ERROR;
    *mm = 0;
    if (VL53L1X_CheckForDataReady(dev, &ready)) return TOF_IO_ERROR;
    if (!ready) return TOF_WAIT;

    // Read status and distance in a single burst. Acknowledge even a bad frame.
    status = VL53L1X_GetResult(dev, &result);
    if (VL53L1X_ClearInterrupt(dev) || status) return TOF_IO_ERROR;
    if (result.Status != 0 || result.Distance < HEIGHT_MIN_MM ||
        result.Distance > HEIGHT_MAX_MM) return TOF_INVALID;
    *mm = result.Distance;
    return TOF_VALID;
}
