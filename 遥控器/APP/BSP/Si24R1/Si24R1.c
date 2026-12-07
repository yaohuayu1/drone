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
    for(len=0; len<size; len++)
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
    for(len=0; len<size; len++)
    {
        buf[len] = SPI_RW(0); //读取寄存器的值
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
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 接收设备接收通道0使用和发送设备相同的发送地址
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // 使能接收通道0自动应答
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // 使能接收通道0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // 选择射频通道40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RX_PW_P0, TX_PLOAD_WIDTH);			   // 接收通道0选择和发送通道相同有效数据宽度
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0f);						   // CRC使能，16位CRC校验，上电，接收模式
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, 0xff);						   // 清除所有的中断标志位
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
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + TX_ADDR, TX_ADDRESS, TX_ADR_WIDTH);	   // 写入发送地址
	Int_SI24R1_Write_Buf(SI24R1_WRITE_REG + RX_ADDR_P0, TX_ADDRESS, TX_ADR_WIDTH); // 为了应答接收设备，接收通道0地址和发送地址相同
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_AA, 0x01);						   // 使能接收通道0自动应答
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + EN_RXADDR, 0x01);					   // 使能接收通道0
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + SETUP_RETR, 0x0a);					   // 自动重发延时等待250us+86us，自动重发10次
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_CH, CHANNEL);					   // 选择射频通道0x40
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + RF_SETUP, 0x06);					   // 数据传输率1Mbps，发射功率4dBm
	Int_SI24R1_Write_Reg(SI24R1_WRITE_REG + CONFIG, 0x0e);						   // CRC使能，16位CRC校验，上电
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
    Si24R1_Read_Reg(SI24R1_WRITE_REG + STATUS, state);

    if(state & RX_DR)
    {
        Si24R1_Read_Buf(RD_RX_PLOAD, rxbuf, TX_PLOAD_WIDTH); //读取数据
        Si24R1_Write_Reg(FLUSH_RX, 0xff);
        return 0;
    }
    return 1;
}