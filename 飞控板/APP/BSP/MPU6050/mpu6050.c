#include "i2c.h"
#include "mpu6050.h"
#include <stdlib.h>

#define CAL_SAMPLES 100
#define STILL_DELTA 400
#define ACCEL_ONE_G 16384
#define IMU_IO_MS   3U

static int32_t acc_x_offset, acc_y_offset, acc_z_offset;
static int32_t gyro_x_offset, gyro_y_offset, gyro_z_offset;

static uint8_t read_bytes(uint8_t reg, uint8_t *dst, uint16_t size)
{
    return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR << 1, reg,
                           I2C_MEMADD_SIZE_8BIT, dst, size, IMU_IO_MS) == HAL_OK;
}

static uint8_t write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR << 1, reg,
                            I2C_MEMADD_SIZE_8BIT, &value, 1, IMU_IO_MS) == HAL_OK;
}

// 先还原有符号原始读数，再减零偏。饱和时不能从正最大值回绕到负值。
static int16_t axis(const uint8_t *p, int32_t offset)
{
    int32_t value = (int16_t)(((uint16_t)p[0] << 8) | p[1]) - offset;
    if (value > INT16_MAX) return INT16_MAX;
    if (value < INT16_MIN) return INT16_MIN;
    return (int16_t)value;
}

uint8_t mpu6050_Get_Data(Groy_Accel_struct *data)
{
    // 0x3B 到 0x48 连读一帧，加速度、温度（跳过）、角速度。
    uint8_t raw[14];
    if (!read_bytes(MPU_ACCEL_XOUTH_REG, raw, sizeof raw)) return 0;
    data->accel.accel_x = axis(raw, acc_x_offset);
    data->accel.accel_y = axis(raw + 2, acc_y_offset);
    data->accel.accel_z = axis(raw + 4, acc_z_offset);
    data->gyro.gyro_x = axis(raw + 8, gyro_x_offset);
    data->gyro.gyro_y = axis(raw + 10, gyro_y_offset);
    data->gyro.gyro_z = axis(raw + 12, gyro_z_offset);
    return 1;
}

static uint8_t calibrate(void)
{
    Groy_Accel_struct sample;
    Accel_struct last;
    int32_t ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    unsigned count = 0;

    if (!mpu6050_Get_Data(&sample)) return 0;
    last = sample.accel;
    // 先连续静止 100 次，再取 100 次均值。采样期间移动也必须从头开始。
    while (count < 2 * CAL_SAMPLES)
    {
        vTaskDelay(pdMS_TO_TICKS(6));
        if (!mpu6050_Get_Data(&sample)) return 0;
        if (abs(sample.accel.accel_x - last.accel_x) >= STILL_DELTA ||
            abs(sample.accel.accel_y - last.accel_y) >= STILL_DELTA ||
            abs(sample.accel.accel_z - last.accel_z) >= STILL_DELTA)
        {
            count = 0;
            ax = ay = az = gx = gy = gz = 0;
        }
        else if (++count > CAL_SAMPLES)
        {
            ax += sample.accel.accel_x;
            ay += sample.accel.accel_y;
            az += sample.accel.accel_z - ACCEL_ONE_G;
            gx += sample.gyro.gyro_x;
            gy += sample.gyro.gyro_y;
            gz += sample.gyro.gyro_z;
        }
        last = sample.accel;
    }
    // 平放时 Z 轴约为 +1g。拒绝倒置、数据全零等明显错误的校准结果。
    if (abs(az / CAL_SAMPLES) > ACCEL_ONE_G / 2) return 0;
    acc_x_offset = ax / CAL_SAMPLES;
    acc_y_offset = ay / CAL_SAMPLES;
    acc_z_offset = az / CAL_SAMPLES;
    gyro_x_offset = gx / CAL_SAMPLES;
    gyro_y_offset = gy / CAL_SAMPLES;
    gyro_z_offset = gz / CAL_SAMPLES;
    return 1;
}

uint8_t mpu6050_sleep(void)
{
    // PWR_MGMT_1 bit 6 = SLEEP，保留 I2C 接口用于唤醒。
    return write_reg(MPU_PWR_MGMT1_REG, 0x40);
}

uint8_t mpu6050_init(void)
{
    I2C1_Init();
    return mpu6050_restart();
}

// 由飞控任务独占 I2C1。唤醒时复用上电的复位、身份检查和静止校准。
uint8_t mpu6050_restart(void)
{
    uint8_t value = 0;
    static const uint8_t config[][2] = {
        {MPU_PWR_MGMT1_REG, 0x01},  // 唤醒并使用 PLL
        {MPU_GYRO_CFG_REG, 3 << 3}, // 2000 度/秒
        {MPU_ACCEL_CFG_REG, 0},     // 2g
        {MPU_INT_EN_REG, 0}, {MPU_USER_CTRL_REG, 0},
        {MPU_SAMPLE_RATE_REG, 1}, {MPU_CFG_REG, 1},
        {MPU_PWR_MGMT2_REG, 0}
    };
    // 冷启动时传感器可能晚于 MCU 应答，复位写入也做有限次重试。
    for (unsigned retry = 0; ; ++retry)
    {
        if (write_reg(MPU_PWR_MGMT1_REG, 0x80)) break;
        if (retry >= 19) return 0;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    for (unsigned retry = 0; retry < 20; ++retry)
    {
        vTaskDelay(pdMS_TO_TICKS(5));
        if (read_bytes(MPU_PWR_MGMT1_REG, &value, 1) && value == 0x40) break;
    }
    if (value != 0x40 || !read_bytes(MPU_DEVICE_ID_REG, &value, 1)) return 0;
    myprintf("MPU6050 WHO_AM_I = 0x%02X\r\n", value);
    if (value != 0x68) return 0;
    for (unsigned i = 0; i < sizeof config / sizeof config[0]; ++i)
    {
        if (!write_reg(config[i][0], config[i][1])) return 0;
    }
    acc_x_offset = acc_y_offset = acc_z_offset = 0;
    gyro_x_offset = gyro_y_offset = gyro_z_offset = 0;
    return calibrate();
}
