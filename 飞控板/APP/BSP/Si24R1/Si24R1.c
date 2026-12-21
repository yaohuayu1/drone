#include "Si24R1.h"
uint8_t TX_ADDRESS[TX_ADR_WIDTH] = {0x0A, 0x01, 0x06, 0x1E, 0x01}; // 定义一个静态发送地址
// SPI读写一个字节 => 写入的字节是传入的参数  读取的字节是返回值
static uint8_t SPI_RW(uint8_t byte)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi1, &byte, &rx_data, 1, 1000);
    return rx_data;
}
/********************************************************
函数功能：写寄存器的值（单字节）
入口参数：reg:寄存器映射地址（格式：SI24R1_WRITE_REG｜reg）
					value:寄存器的值
返回  值：状态寄存器的值
*********************************************************/

uint8_t Si24R1_Write_Reg(uint8_t reg,uint8_t value)
{
    uint8_t state = 0;
    CS_LOW();
    state = SPI_RW(reg); //发送寄存器号，并读取状态寄存器的值
    SPI_RW(value); //写入寄存器的值
    CS_HIGH();
    return state; //返回状态寄存器的值
}

/********************************************************
函数功能：写寄存器的值（多字节）
入口参数：reg:寄存器映射地址（格式：SI24R1_WRITE_REG｜reg）
					pBuf:写数据首地址
					bytes:写数据字节数
返回  值：状态寄存器的值
*********************************************************/
uint8_t Si24R1_Write_Buf(uint8_t reg,uint8_t* pbuf,uint8_t size)
{
    uint8_t state, len;
    CS_LOW();
    state = SPI_RW(reg); //发送寄存器号，并读取状态寄存器的值
    for(len = 0; len < size; len++)
    {
        SPI_RW(*pbuf++); //写入寄存器的值
    }
    CS_HIGH();
    return state; //返回状态寄存器的值
}
/********************************************************
函数功能：读取寄存器的值（单字节）
入口参数：reg:寄存器映射地址（格式：SI24R1_READ_REG｜reg）
返回  值：寄存器值
*********************************************************/
uint8_t Si24R1_Read_Reg(uint8_t reg)
{
    uint8_t value = 0;
    CS_LOW();
    SPI_RW(reg); //发送寄存器号，并读取状态寄存器的值
    value = SPI_RW(0); //读取寄存器的值
    CS_HIGH();
    return value; //返回寄存器的值
}
/********************************************************
函数功能：读取寄存器的值（多字节）
入口参数：reg:寄存器映射地址（SI24R1_READ_REG｜reg）
					pBuf:接收缓冲区的首地址
					bytes:读取字节数
返回  值：状态寄存器的值
*********************************************************/
uint8_t Si24R1_Read_Buf(uint8_t reg,uint8_t* pbuf,uint8_t size)
{
    uint8_t state, len;
    CS_LOW();
    state = SPI_RW(reg); //发送寄存器号，并读取状态寄存器的值
    for(len = 0; len < size; len++)
    {
        pbuf[len] = SPI_RW(0); //读取寄存器的值
    }
    CS_HIGH();
    return state; //返回状态寄存器的值
}
/********************************************************
函数功能：SI24R1接收模式初始化
入口参数：无
返回  值：无
*********************************************************/
void Si24R1_RX_Mode(void)
{
    CE_LOW();
	Si24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 接收设备接收通道0使用和发送设备相同的发送地址
	Si24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // 使能接收通道0自动应答
	Si24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // 使能接收通道0
	Si24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // 选择射频通道40
	Si24R1_Write_Reg(SI24R1_WRITE_REG + RX_PW_P0, TX_PLOAD_WIDTH);			   // 接收通道0选择和发送通道相同有效数据宽度
	Si24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Si24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0f);						   // CRC使能，16位CRC校验，上电，接收模式
	Si24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, 0xff);						   // 清除所有的中断标志位
	CE_HIGH();
}

/********************************************************
函数功能：SI24R1发送模式初始化
入口参数：无
返回  值：无
*********************************************************/
void Si24R1_TX_Mode(void)
{
	CE_LOW();
	Si24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);	   // 写入发送地址
	Si24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 为了应答接收设备，接收通道0地址和发送地址相同
	Si24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // 使能接收通道0自动应答
	Si24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // 使能接收通道0
	Si24R1_Write_Reg(SI24R1_WRITE_REG + SETUP_RETR, 0x0a);					   // 自动重发延时等待250us+86us，自动重发10次
	Si24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // 选择射频通道0x40
	Si24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Si24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0e);						   // CRC使能，16位CRC校验，上电
	CE_HIGH();	
}

/********************************************************
函数功能：读取接收数据   硬件直接接收数据保存到 FIFO队列中 => 通过状态标志位判断队列中是否有数据
入口参数：rxbuf:接收数据存放首地址
返回  值：0:接收到数据
		  1:没有接收到数据
*********************************************************/

uint8_t Si24R1_RXPacket(uint8_t* rxbuf)
{
    uint8_t state;
    state = Si24R1_Read_Reg(STATUS);
    Si24R1_Write_Reg(SI24R1_WRITE_REG + STATUS,state);

    if(state & RX_DR)
    {
        Si24R1_Read_Buf(RD_RX_PLOAD, rxbuf, TX_PLOAD_WIDTH); //读取数据
        Si24R1_Write_Reg(FLUSH_RX, 0xff);
        return 0;
    }
    return 1;
}

/********************************************************
函数功能：发送一个数据包
入口参数：txbuf:要发送的数据
返回  值: 0: 发送成功 1: 发送失败
*********************************************************/

uint8_t Si24R1_TXPacket(uint8_t* txbuf)
{
    uint8_t state;
    CE_LOW();
    Si24R1_Write_Buf(WR_TX_PLOAD, txbuf, TX_PLOAD_WIDTH); //写数据到TX BUF  32字节
    CE_HIGH();

    state = Si24R1_Read_Reg(STATUS); //读取状态寄存器的值
    while(((state & TX_DS) == 0) && ((state & MAX_RT) == 0))
    {
        state = Si24R1_Read_Reg(STATUS);
    }
    Si24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, state);
    if(state & MAX_RT)
    {
        Si24R1_Write_Reg(FLUSH_TX, 0xff);
        return 1;
    }
    if(state & TX_DS)
    {
        return 0;
    }
    return 1;
}

uint8_t si24r1_buf[TX_ADR_WIDTH];
uint8_t Si24R1_Check(void)
{
    // 1.0 先读一次  保证SPI时钟正常之后再写入
    Si24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_buf, TX_ADR_WIDTH);

    // 1.1 写入发送地址
    Si24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH); // 写入发送地址

    // 1.2 读回同样的数据  和期望值比较
    Si24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_buf, TX_ADR_WIDTH);

    for(int i = 0; i < TX_ADR_WIDTH; i++)
    {
        if(TX_ADDRESS[i] != si24r1_buf[i])
        {
            return 1;
        }
    }
    return 0;
}


void Si24R1_init(void)
{
    uint8_t retry = 0;

    // 上电之后芯片需要延迟 >100ms
    vTaskDelay(200);

    // CS/CE 必须先预置电平, 再配置成推挽输出
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);   // CS 默认拉高(不选中)
    HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_RESET); // CE 默认拉低(待机)

    // 注意: 这里必须传 HAL 的模式值, 不能传 PIN_MODE_OUTPUT(0x00 == GPIO_MODE_INPUT)
    gpio_init(CS_PORT, CS_PIN, GPIO_MODE_OUTPUT_PP); // CS
    gpio_init(CE_PORT, CE_PIN, GPIO_MODE_OUTPUT_PP); // CE

    // 校验SPI通信 => 最多重试20次(200ms), 不要死循环, 否则出错时查不到原因
    while(Si24R1_Check() == 1)
    {
        myprintf("SI24R1 Init error!\r\n");
        if(++retry > 20)
        {
            myprintf("SI24R1 Init Failed! Check SPI/CS/CE wiring.\r\n");
            return;
        }
        vTaskDelay(10);
    }

    // 设置默认的状态为接收模式  => 每次发送数据的时候  切换到发送状态 
    Si24R1_RX_Mode();

    myprintf("SI24R1 Init Success!\r\n");
    myprintf("STATUS = %02X, CONFIG = %02X, RF_CH = %02X, RF_SETUP = %02X\r\n",
             Si24R1_Read_Reg(STATUS), Si24R1_Read_Reg(CONFIG),
             Si24R1_Read_Reg(RF_CH), Si24R1_Read_Reg(RF_SETUP));

    Si24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_buf, TX_ADR_WIDTH);
    myprintf("TX_ADDR = %02X %02X %02X %02X %02X\r\n",
             si24r1_buf[0], si24r1_buf[1], si24r1_buf[2], si24r1_buf[3], si24r1_buf[4]);
}

uint8_t rx_buff[TX_PLOAD_WIDTH] = {0};
//重发次数
uint8_t retry_count = 0;
Remote_State remote_state = REMOTE_DISCONNECTED;
extern Flight_State flight_state;
Thr_state thr_state = FREE;
extern Remote_Data remote_data;
uint32_t max_enter_time = 0;
uint32_t min_enter_time = 0;
/**
 * @brief 接收遥控器发送的遥控数据 => 解析为结构体
 *
 * @return uint8_t 0:校验通过 是正常的数据 1:没收到数据 或者 校验失败
 */
uint8_t receive_data(void)
{
    memset(rx_buff, 0, TX_PLOAD_WIDTH);
    Si24R1_RXPacket(rx_buff);
        // 1. 帧头校验
    if (rx_buff[0] != FRAME_HEAD_CHECK_1 || rx_buff[1] != FRAME_HEAD_CHECK_2 || rx_buff[2] != FRAME_HEAD_CHECK_3)
    {
        return 1;
    }
    uint32_t sum = 0;
    uint32_t sum_receive = 0;
    for (int i = 0; i < 13;i++)
    {
        sum += rx_buff[i];
    }
    sum_receive = (rx_buff[13] << 24) | (rx_buff[14] << 16) | (rx_buff[15] << 8) | (rx_buff[16]);

    if(sum != sum_receive)
    {
        return 1;
    }
    // 3. 保存数据
    remote_data.thr = (rx_buff[3] << 8) | rx_buff[4];
    remote_data.yaw = (rx_buff[5] << 8) | rx_buff[6];
    remote_data.pit = (rx_buff[7] << 8) | rx_buff[8];
    remote_data.rol = (rx_buff[9] << 8) | rx_buff[10];
    remote_data.shutdown = rx_buff[11];
    remote_data.fix_height = rx_buff[12];

    //myprintf(":%d,%d,%d,%d,%d,%d\n", remote_data.thr, remote_data.yaw, remote_data.pit, remote_data.rol, remote_data.shutdown, remote_data.fix_height);

    return 0;
}

void connect_state(uint8_t res)
{
    if (res == 0)
    {
        // 接收数据成功一次 即为连接成功
        // 此处使用的全局变量 只有当前一个地方会修改 LED灯控任务当中是读取使用
        remote_state = REMOTE_CONNECTED;
        retry_count = 0;
    }
    else if (res == 1)
    {
        // 接收数据失败 即为
        retry_count++;
        if (retry_count >= MAX_RETRY_TIMES)
        {
            // 只在"连接->失联"跳变时打印一次，用于区分失联路径还是整机复位
            if(remote_state == REMOTE_CONNECTED)
            {
                myprintf("!! remote lost, thr=%d pit=%d rol=%d\r\n", remote_data.thr, remote_data.pit, remote_data.rol);
            }
            remote_state = REMOTE_DISCONNECTED;

            retry_count = 0;

        }
//        myprintf("%s\r\n",__func__);
    }
}
static uint8_t process_unlock(void)
{
    //考虑安全性    最终状态应该为油门为0
    switch (thr_state)
    {
    case FREE:
        if(remote_data.thr >= 900)
        {
            thr_state = MAX;
            max_enter_time = xTaskGetTickCount();
        }
        break;
    case MAX:
        if(remote_data.thr < 900)
        {
            if(xTaskGetTickCount() - max_enter_time >= 1000)
            {
                thr_state = LEAVE_MAX;

            }
            else
            {
                thr_state = FREE;
            }
        }
        break;
    case LEAVE_MAX:
        if(remote_data.thr <= 100)
        {
            thr_state = MIN;
            min_enter_time = xTaskGetTickCount();
        }
        break;
    case MIN:
        if(xTaskGetTickCount() - min_enter_time <= 1000)
        {
            if(remote_data.thr > 100)
            {
                thr_state = FREE;
            }
        }
        else
        {
            thr_state = UNLOCK;
        }
        break;
    case UNLOCK:
        break;
    default:
        break;
    }
    if(thr_state == UNLOCK)
    {
        return 0;
    }
    return 1;
}

void process_flight_state(void)
{
    switch(flight_state)
    {
        case IDLE:
            remote_data.fix_height = 0;     // 未解锁前忽略定高键，同时清掉残留标志
            if(process_unlock() == 0)
            {
                flight_state = NORMAL;
                thr_state = FREE;
            } 
            break;
        case NORMAL:
            //判断进入定高
            if(remote_data.fix_height == 1)
            {
                flight_state = FIX_HEIGHT;
                remote_data.fix_height = 0;
            }
            if(remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FAIL;
            }
            break;
        case FIX_HEIGHT:
            //取消定高
            if(remote_data.fix_height == 1)
            {
                flight_state = NORMAL;
                remote_data.fix_height = 0;
            }
            if(remote_state == REMOTE_DISCONNECTED)
            {
                flight_state = FAIL;
            }
            break;        
        case FAIL:
            //处理失联，缓慢停止电机
            //TODO....
            flight_state = IDLE;
            break;
        default:
            break;
    }
}

