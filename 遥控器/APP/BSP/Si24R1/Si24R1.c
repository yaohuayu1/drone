#include "Si24R1.h"
uint8_t TX_ADDRESS[TX_ADR_WIDTH] = {0x0A, 0x01, 0x06, 0x1E, 0x01}; // 定义一个静态发送地址
// SPI读写一个字节 => 写入的字节是传入的参数  读取的字节是返回值
static uint8_t SPI_RW(uint8_t byte)
{
    uint8_t rx_data = 0;
    if (HAL_SPI_TransmitReceive(&hspi1, &byte, &rx_data, 1, 2) != HAL_OK)
        return 0;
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

    TickType_t start = xTaskGetTickCount();
    state = Si24R1_Read_Reg(STATUS);
    while((state & TX_DS) == 0 && (state & MAX_RT) == 0)
    {
        if (xTaskGetTickCount() - start >= pdMS_TO_TICKS(10))
        {
            CE_LOW();
            Si24R1_Write_Reg(FLUSH_TX, 0xff);
            Si24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, TX_DS | MAX_RT);
            return 1;
        }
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
    HAL_GPIO_WritePin(CE_PORT, CE_PIN,  GPIO_PIN_RESET); // CE 默认拉低(待机)

    // 注意: 这里必须传 HAL 的模式值, 不能传 PIN_MODE_OUTPUT(0x00 == GPIO_MODE_INPUT)
    gpio_init(CS_PORT, CS_PIN, GPIO_MODE_OUTPUT_PP); // CS
    gpio_init(CE_PORT, CE_PIN,  GPIO_MODE_OUTPUT_PP); // CE

    // 校验SPI通信 => 最多重试20次(200ms), 不要死循环, 否则出错时查不到原因
    while(Si24R1_Check() == 1)
    {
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
    myprintf("CONFIG = %02X, RF_CH = %02X, RF_SETUP = %02X\r\n",
             Si24R1_Read_Reg(CONFIG), Si24R1_Read_Reg(RF_CH), Si24R1_Read_Reg(RF_SETUP));
}
uint8_t transmit[TX_PLOAD_WIDTH] = {0};
void connect_task(void)
{
    static uint8_t mode_frames;
    uint8_t stop = Key_emergency();
    uint32_t sum = 0;
    // 调用SI24R1的接口 发送数据
    // 1. 进入TX模式
    Si24R1_TX_Mode();
    // 2. 发送数据
    // 帧头校验
    transmit[0] = FRAME_HEAD_CHECK_1;
    transmit[1] = FRAME_HEAD_CHECK_2;
    transmit[2] = FRAME_HEAD_CHECK_3;

    transmit[3] = (romote.thr >> 8) & 0xFF;
    transmit[4] = romote.thr & 0xFF;
    transmit[5] = (romote.yaw >> 8) & 0xFF;
    transmit[6] = romote.yaw & 0xFF;
    transmit[7] = (romote.pit >> 8) & 0xFF;
    transmit[8] = romote.pit & 0xFF;
    transmit[9] = (romote.rol >> 8) & 0xFF;
    transmit[10] = romote.rol & 0xFF;

    taskENTER_CRITICAL();
    if (romote.fix_height) mode_frames = 12;
    if (stop || romote.shutdown) mode_frames = 0;
    transmit[11] = stop ? RADIO_ESTOP : romote.shutdown;
    transmit[12] = mode_frames != 0;
    if (mode_frames) --mode_frames;
    romote.shutdown = romote.fix_height = 0;
    taskEXIT_CRITICAL();

    for (int i = 0; i < 13;i++)
    {
        sum += transmit[i];
    }
    transmit[13] = (sum >> 24) & 0xFF;
    transmit[14] = (sum >> 16) & 0xFF;
    transmit[15] = (sum >> 8) & 0xFF;
    transmit[16] = sum  & 0xFF;

    // 急停帧优先，跳过可能阻塞的串口输出。
    if (!stop)
        myprintf(":%d,%d,%d,%d,%d,%d\n", romote.thr, romote.yaw, romote.pit,
                 romote.rol, transmit[11], transmit[12]);
    Si24R1_TXPacket(transmit);
    // 3. 恢复到RX模式
    Si24R1_RX_Mode();
}
