#include "Si24R1.h"
uint8_t TX_ADDRESS[TX_ADR_WIDTH] = {0x0A, 0x01, 0x06, 0x1E, 0x01}; // 定义一个静态发送地址
// SPI读写一个字节 => 写入的字节是传入的参数  读取的字节是返回值
static uint8_t spi_error;
static uint8_t SPI_RW(uint8_t byte)
{
    uint8_t rx_data = 0;
    if (HAL_SPI_TransmitReceive(&hspi1, &byte, &rx_data, 1, 2) != HAL_OK)
    {
        spi_error = 1;
        return 0;
    }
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
    // 读完一帧后保留排队的按键帧。RX_DR 清除后仍须检查 FIFO。
    spi_error = 0;
    if ((Si24R1_Read_Reg(FIFO_STATUS) & 0x01) || spi_error) return 1;
    Si24R1_Read_Buf(RD_RX_PLOAD, rxbuf, TX_PLOAD_WIDTH);
    Si24R1_Write_Reg(SI24R1_WRITE_REG + STATUS, RX_DR);
    return spi_error;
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
    Si24R1_Write_Reg(FLUSH_RX, 0xff);
    Si24R1_RX_Mode();

    myprintf("SI24R1 Init Success!\r\n");
    myprintf("STATUS = %02X, CONFIG = %02X, RF_CH = %02X, RF_SETUP = %02X\r\n",
             Si24R1_Read_Reg(STATUS), Si24R1_Read_Reg(CONFIG),
             Si24R1_Read_Reg(RF_CH), Si24R1_Read_Reg(RF_SETUP));

    Si24R1_Read_Buf(SI24R1_READ_REG + TX_ADDR, si24r1_buf, TX_ADR_WIDTH);
    myprintf("TX_ADDR = %02X %02X %02X %02X %02X\r\n",
             si24r1_buf[0], si24r1_buf[1], si24r1_buf[2], si24r1_buf[3], si24r1_buf[4]);
}

Remote_State remote_state = REMOTE_DISCONNECTED;
extern Flight_State flight_state;
extern Remote_Data remote_data;
static Remote_Data packet;
static Thr_state thr_state = FREE;
static TickType_t phase_start;
static TickType_t last_rx;
static volatile int16_t hold_stick;

// Latch once on the first valid mode edge, not on its radio repeats.
int16_t remote_hold_stick(void)
{
    return hold_stick;
}

uint8_t remote_link_fresh(void)
{
    return remote_state == REMOTE_CONNECTED &&
           xTaskGetTickCount() - last_rx < pdMS_TO_TICKS(REMOTE_TIMEOUT_MS);
}

// 只发布通过帧头、校验和、通道范围检查的完整数据。
uint8_t receive_data(void)
{
    uint8_t buf[TX_PLOAD_WIDTH];
    uint32_t sum = 0;
    if (Si24R1_RXPacket(buf) != 0) return 1;
    if (buf[0] != FRAME_HEAD_CHECK_1 || buf[1] != FRAME_HEAD_CHECK_2 ||
        buf[2] != FRAME_HEAD_CHECK_3) return 1;
    for (unsigned i = 0; i < 13; ++i) sum += buf[i];
    if (sum != (((uint32_t)buf[13] << 24) | ((uint32_t)buf[14] << 16) |
                ((uint32_t)buf[15] << 8) | buf[16])) return 1;

    packet.thr = (buf[3] << 8) | buf[4];
    packet.yaw = (buf[5] << 8) | buf[6];
    packet.pit = (buf[7] << 8) | buf[8];
    packet.rol = (buf[9] << 8) | buf[10];
    packet.shutdown = buf[11];
    packet.fix_height = buf[12];
    if ((uint16_t)packet.thr > 1000 || (uint16_t)packet.yaw > 1000 ||
        (uint16_t)packet.pit > 1000 || (uint16_t)packet.rol > 1000 ||
        packet.shutdown > RADIO_ESTOP || packet.fix_height > 1) return 1;
    return 0;
}

// 只有新帧才能推进解锁，最后一帧也必须仍处在停桨区。
static void process_unlock(TickType_t now)
{
    switch (thr_state)
    {
    case FREE:
        if (remote_data.thr >= 900)
        {
            thr_state = MAX;
            phase_start = now;
        }
        break;
    case MAX:
        if (remote_data.thr < 900)
            thr_state = now - phase_start >= pdMS_TO_TICKS(1000) ? LEAVE_MAX : FREE;
        break;
    case LEAVE_MAX:
        if (now - phase_start >= pdMS_TO_TICKS(5000)) thr_state = FREE;
        else if (remote_data.thr < THR_MOTOR_START)
        {
            thr_state = MIN;
            phase_start = now;
        }
        break;
    case MIN:
        if (remote_data.thr >= THR_MOTOR_START)
            thr_state = FREE;
        else if (now - phase_start >= pdMS_TO_TICKS(1000))
        {
            flight_state = NORMAL;
            thr_state = FREE;
        }
        break;
    default:
        thr_state = FREE;
        break;
    }
}

// 通信任务在短临界区内调用，SPI 和打印均放在临界区外。
void process_flight_state(uint8_t receive_result)
{
    TickType_t now = xTaskGetTickCount();
    static uint8_t key_down, require_low;
    uint8_t mode_event;
    TickType_t gap = now - last_rx;
    if (gap >= pdMS_TO_TICKS(UNLOCK_FRAME_GAP_MS))
        thr_state = FREE;
    if (remote_state == REMOTE_CONNECTED && gap >= pdMS_TO_TICKS(REMOTE_TIMEOUT_MS))
    {
        remote_state = REMOTE_DISCONNECTED;
        remote_data.thr = 0;
        remote_data.pit = remote_data.rol = remote_data.yaw = 500;
        remote_data.fix_height = remote_data.shutdown = 0;
        flight_state = FAIL;
        thr_state = FREE;
        return;
    }
    if (flight_state == FAIL)
        flight_state = IDLE;
    if (!flight_imu_ready())
    {
        flight_state = IDLE;
        thr_state = FREE;
    }
    if (receive_result != 0) return;

    last_rx = now;
    remote_state = REMOTE_CONNECTED;
    remote_data = packet;
    // 将多帧重复的定高键转换成单次事件。
    mode_event = packet.fix_height && !key_down;
    key_down = packet.fix_height;
    remote_data.fix_height = 0;
    if (packet.shutdown == RADIO_ESTOP || require_low)
    {
        // 优先级高于油门、模式、唤醒和电源按键。急停不切断飞控供电。
        require_low = packet.shutdown == RADIO_ESTOP || packet.thr >= THR_MOTOR_START;
        flight_state = IDLE;
        thr_state = FREE;
        remote_data.thr = 0;
        remote_data.shutdown = 0;
        return;
    }
    // 离地后低杆是下降指令，单按电源键不能把电源关掉。
    if (vertical.airborne || vertical.pwm > 0.0f || flight_state == FIX_HEIGHT)
        remote_data.shutdown = 0;
    if (standby_state != FC_ACTIVE)
    {
        // 只接受校验通过的新帧。保留低油门关机事件，禁止任何解锁进度。
        flight_state = IDLE;
        thr_state = FREE;
        if (!packet.shutdown && packet.thr < THR_MOTOR_START)
        {
            if (standby_state == FC_SLEEP && mode_event)
                standby_state = FC_WAKING;
            else if (standby_state == FC_WAIT_LOW && !packet.fix_height && flight_imu_ready())
                standby_state = FC_ACTIVE;
        }
        // 唤醒键到此为止，不得传给定高逻辑或解锁状态机。
        remote_data.fix_height = 0;
        return;
    }
    if (remote_data.shutdown && remote_data.thr < THR_MOTOR_START)
    {
        flight_state = IDLE;
        thr_state = FREE;
    }
    else if (flight_state == IDLE)
    {
        if (flight_imu_ready()) process_unlock(now);
    }
    else if (mode_event && (vertical.phase == V_MANUAL || vertical.phase == V_ACQUIRE ||
                            vertical.phase == V_HOLD ||
                            (vertical.phase == V_RETURN && !vertical.bottom_latched &&
                             vertical.rundown_s == 0.0f && remote_data.thr >= V_ABORT_STICK)))
    {
        if (flight_state == FIX_HEIGHT) flight_state = NORMAL;
        else if (remote_data.thr >= THR_MOTOR_START)
        {
            hold_stick = remote_data.thr;
            flight_state = FIX_HEIGHT;
        }
    }
    remote_data.fix_height = 0;
}
