#include "i2c.h"
#include "mpu6050.h"
int16_t groy_x_offect = 0;
int16_t groy_y_offect = 0;
int16_t groy_z_offect = 0;
int16_t acc_x_offect = 0;
int16_t acc_y_offect = 0;
int16_t acc_z_offect = 0;
// HAL库要求传入左移1位后的8位器件地址(7位地址0x68 << 1 = 0xD0)，读写方向由HAL内部处理
void mpu6050_Read_Reg(uint8_t reg,uint8_t *data)
{
    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, data, 1, 1000);
}

void mpu6050_Write_Reg(uint8_t reg,uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
}

void mpu6050_calculate_offset(void)
{
    Accel_struct last_accel = {0};
    Accel_struct current_accel = {0};
    uint8_t count = 0;
    mpu6050_Accel_Get(&last_accel);
    while(count < 100)
    {
        mpu6050_Accel_Get(&current_accel);
        if((last_accel.accel_x - current_accel.accel_x) < 400 && (last_accel.accel_y - current_accel.accel_y) < 400 && (last_accel.accel_z - current_accel.accel_z) < 400)
        {
            count++;
        }
        else
        {
            count = 0;
        }
        last_accel = current_accel;
        vTaskDelay(6);
    }
    Groy_Accel_struct gyro_accel_data = {0};
    int32_t acc_x_sum = 0;
    int32_t acc_y_sum = 0;
    int32_t acc_z_sum = 0;

    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    for (int i = 0; i < 100;i++)
    {
        mpu6050_Get_Data(&gyro_accel_data);
        acc_x_sum += (gyro_accel_data.accel.accel_x-0);
        acc_y_sum += (gyro_accel_data.accel.accel_y-0);
        acc_z_sum += (gyro_accel_data.accel.accel_z-16384);

        gyro_x_sum += gyro_accel_data.gyro.gyro_x-0;
        gyro_y_sum += gyro_accel_data.gyro.gyro_y-0;
        gyro_z_sum += gyro_accel_data.gyro.gyro_z-0;
        vTaskDelay(6);
    }
    acc_x_offect = acc_x_sum / 100;
    acc_y_offect = acc_y_sum / 100;
    acc_z_offect = acc_z_sum / 100;

    groy_x_offect = gyro_x_sum / 100;
    groy_y_offect = gyro_y_sum / 100;
    groy_z_offect = gyro_z_sum / 100;
}

void mpu6050_init(void)
{
    I2C1_Init();
    uint8_t data = 0;
    // 1. 重启芯片 重置所有寄存器的值 => 写电源管理寄存器1  => DEVICE_RESET(bit7)
    mpu6050_Write_Reg(0x6B, 0x80);
     // 重置完成之后 0x6B寄存器的值是0x40 表示当前为低功耗模式
     // 带上限等待，避免芯片无应答时死循环
    for(uint8_t retry = 0; retry < 20; retry++)
    {
        vTaskDelay(5);
        mpu6050_Read_Reg(0x6B, &data);
        if(data == 0x40)
        {
            break;
        }
    }
    // 唤醒MPU6050 并选择PLL时钟源 进入到正常工作状态
    mpu6050_Write_Reg(0x6B, 0x01);
    // 读ID用于确认I2C通信正常，正常值为0x68
    uint8_t id = 0;
    mpu6050_Read_Reg(0x75, &id);
    myprintf("MPU6050 WHO_AM_I = 0x%02X\r\n", id);
    // 2. 选择合适的量程 => 在够用的范围内 选择的越小越好 => 精度高
    // 2.1 填写角速度量程为±2000°/s
    mpu6050_Write_Reg(0x1B, 3 << 3);

    // 2.2 填写加速度量程为±2g
    mpu6050_Write_Reg(0x1C, 0x00);
    // 3. 关闭中断使能  因为用不到中断
    mpu6050_Write_Reg(0x38, 0x00);

    // 4. 用户配置寄存器 不使用FIFO队列  不使用扩展的I2C
    mpu6050_Write_Reg(0x6A, 0x00);

    // 5. 设置采样频率 => 陀螺仪监控三轴加速度和三轴角速度 => 默认频率 1000HZ => 1ms读取一次
    // 基本逻辑 => 采样率必须大于后续数据的使用频率  否则失真 => 香农定理 采样率 >= 2倍使用频率
    // 设置采样分频为2 => 填写的值就是2-1
    mpu6050_Write_Reg(0x19, 0x01);

        // 6. 设置低通滤波的值为184Hz 188Hz => 1
    mpu6050_Write_Reg(0x1A, 1);

    // 7. 配置使用的系统时钟为添加PLL的
    mpu6050_Write_Reg(0x6B, 0x01);

    // 8. 使能加速度传感器和角速度传感器
    mpu6050_Write_Reg(0x6C, 0x00);
    //进行零偏校准
    mpu6050_calculate_offset();
}



void mpu6050_Groy_Get(Gyro_struct *groy)
{
    uint8_t high = 0;
    uint8_t low = 0;
    //X轴
    mpu6050_Read_Reg(MPU_GYRO_XOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_GYRO_XOUTL_REG, &low);
    groy->gyro_x = ((high << 8) | low) - groy_x_offect;
    //Y轴
    mpu6050_Read_Reg(MPU_GYRO_YOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_GYRO_YOUTL_REG, &low);
    groy->gyro_y = ((high << 8) | low) - groy_y_offect;
    //Z轴
    mpu6050_Read_Reg(MPU_GYRO_ZOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_GYRO_ZOUTL_REG, &low);
    groy->gyro_z = ((high << 8) | low )- groy_z_offect;
}
void mpu6050_Accel_Get(Accel_struct *accel)
{
    uint8_t high = 0;
    uint8_t low = 0;
    //X轴
    mpu6050_Read_Reg(MPU_ACCEL_XOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_ACCEL_XOUTL_REG, &low);
    accel->accel_x = ((high << 8) | low) - acc_x_offect;
    //Y轴
    mpu6050_Read_Reg(MPU_ACCEL_YOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_ACCEL_YOUTL_REG, &low);
    accel->accel_y = ((high << 8) | low) - acc_y_offect;
    //Z轴
    mpu6050_Read_Reg(MPU_ACCEL_ZOUTH_REG, &high);
    mpu6050_Read_Reg(MPU_ACCEL_ZOUTL_REG, &low);
    accel->accel_z = ((high << 8) | low) - acc_z_offect;
}
void mpu6050_Get_Data(Groy_Accel_struct *data)
{
    mpu6050_Groy_Get(&data->gyro);
    mpu6050_Accel_Get(&data->accel);
}
