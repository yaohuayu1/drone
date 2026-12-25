#ifndef __SI24R1_H__
#define __SI24R1_H__
#include "sys.h"
#include "spi.h"
#include "taskall.h"
#define CS_PORT     GPIOA
#define CS_PIN      GPIO_PIN_4
#define CE_PORT     GPIOA
#define CE_PIN      GPIO_PIN_8
#define CS_LOW()   do { HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET); } while(0)
#define CS_HIGH()  do { HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);   } while(0)
// 拉低使能
#define CE_LOW()   do { HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_RESET); } while(0)
// 拉高使能
#define CE_HIGH()  do { HAL_GPIO_WritePin(CE_PORT, CE_PIN, GPIO_PIN_SET);   } while(0)
// 选择使用的射频通道
#define CHANNEL 40
#define TX_ADR_WIDTH 5    // 5字节宽度的发送/接收地址
// 辅助升降版使用独立的帧头，防止误配到底停桨的旧固件。
#define RADIO_ESTOP 2U
// 仅选择两端一致的长度，17 字节版也使用新版帧头。
#ifndef USE_LESSON09_RADIO
#define USE_LESSON09_RADIO 0
#endif
#if USE_LESSON09_RADIO
#define TX_PLOAD_WIDTH 17
#define FRAME_HEAD_CHECK_1 's'
#define FRAME_HEAD_CHECK_2 'g'
#define FRAME_HEAD_CHECK_3 'v'
#else
#define TX_PLOAD_WIDTH 32
#define FRAME_HEAD_CHECK_1 'c'
#define FRAME_HEAD_CHECK_2 'l'
#define FRAME_HEAD_CHECK_3 'v'
#endif

//********************************************************************************************************************//
// SPI(SI24R1) commands
#define SI24R1_READ_REG 0x00  // Define read command to register
#define SI24R1_WRITE_REG 0x20 // Define write command to register
#define RD_RX_PLOAD 0x61      // Define RX payload register address
#define WR_TX_PLOAD 0xA0      // Define TX payload register address
#define FLUSH_TX 0xE1         // Define flush TX register command
#define FLUSH_RX 0xE2         // Define flush RX register command
#define REUSE_TX_PL 0xE3      // Define reuse TX payload register command
#define NOP 0xFF              // Define No Operation, might be used to read status register

//********************************************************************************************************************//
// SPI(SI24R1) registers(addresses)
#define CONFIG 0x00      // 'Config' register address
#define EN_AA 0x01       // 'Enable Auto Acknowledgment' register address
#define EN_RXADDR 0x02   // 'Enabled RX addresses' register address
#define SETUP_AW 0x03    // 'Setup address width' register address
#define SETUP_RETR 0x04  // 'Setup Auto. Retrans' register address
#define RF_CH 0x05       // 'RF channel' register address
#define RF_SETUP 0x06    // 'RF setup' register address
#define STATUS 0x07      // 'Status' register address
#define OBSERVE_TX 0x08  // 'Observe TX' register address
#define RSSI 0x09        // 'Received Signal Strength Indecator' register address
#define RX_ADDR_P0 0x0A  // 'RX address pipe0' register address
#define RX_ADDR_P1 0x0B  // 'RX address pipe1' register address
#define RX_ADDR_P2 0x0C  // 'RX address pipe2' register address
#define RX_ADDR_P3 0x0D  // 'RX address pipe3' register address
#define RX_ADDR_P4 0x0E  // 'RX address pipe4' register address
#define RX_ADDR_P5 0x0F  // 'RX address pipe5' register address
#define TX_ADDR 0x10     // 'TX address' register address
#define RX_PW_P0 0x11    // 'RX payload width, pipe0' register address
#define RX_PW_P1 0x12    // 'RX payload width, pipe1' register address
#define RX_PW_P2 0x13    // 'RX payload width, pipe2' register address
#define RX_PW_P3 0x14    // 'RX payload width, pipe3' register address
#define RX_PW_P4 0x15    // 'RX payload width, pipe4' register address
#define RX_PW_P5 0x16    // 'RX payload width, pipe5' register address
#define FIFO_STATUS 0x17 // 'FIFO Status Register' register address

//********************************************************************************************************************//
// STATUS Register
#define RX_DR 0x40 /**/
#define TX_DS 0x20
#define MAX_RT 0x10
// 本板保留原来的抗干扰时限。教程格式采用原版 10 个周期的失联时限。
#if USE_LESSON09_RADIO
#define REMOTE_TIMEOUT_MS 60U
#else
#define REMOTE_TIMEOUT_MS 600U
#endif
#define UNLOCK_FRAME_GAP_MS 60U
#define THR_MOTOR_START 50

uint8_t Si24R1_Write_Reg(uint8_t reg, uint8_t value);
uint8_t Si24R1_Write_Buf(uint8_t reg, uint8_t *pbuf, uint8_t size);
uint8_t Si24R1_Read_Reg(uint8_t reg);
uint8_t Si24R1_Read_Buf(uint8_t reg, uint8_t *pbuf, uint8_t size);
void Si24R1_RX_Mode(void);
void Si24R1_TX_Mode(void);
uint8_t Si24R1_RXPacket(uint8_t *rxbuf);
uint8_t Si24R1_TXPacket(uint8_t *txbuf);

void Si24R1_init(void);
uint8_t receive_data(void);
uint8_t remote_link_fresh(void);
int16_t remote_hold_stick(void);
void process_flight_state(uint8_t receive_result);
#endif
