#ifndef __NRF24L01P_H__
#define __NRF24L01P_H__

#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>


/* User Configurations */
#ifndef NRF24L01P_SPI
extern SPI_HandleTypeDef hspi2;
#define NRF24L01P_SPI (&hspi2)
#endif

#ifndef NRF24L01P_SPI_CS_PIN_PORT
#define NRF24L01P_SPI_CS_PIN_PORT GPIOB
#define NRF24L01P_SPI_CS_PIN_NUMBER GPIO_PIN_12
#endif


#ifndef NRF24L01P_CE_PIN_PORT
#define NRF24L01P_CE_PIN_PORT GPIOA
#define NRF24L01P_CE_PIN_NUMBER GPIO_PIN_8
#endif


#ifndef NRF24L01P_IRQ_PIN_PORT
#define NRF24L01P_IRQ_PIN_PORT GPIOA
#define NRF24L01P_IRQ_PIN_NUMBER GPIO_PIN_9
#endif

#define NRF24L01P_MAX_PAYLOAD_LENGTH 32


/* default static payload length (when not using dynamic payloads) */
#ifndef NRF24L01P_PAYLOAD_LENGTH
#define NRF24L01P_PAYLOAD_LENGTH 8
#endif


/* nRF24L01+ typedefs */
typedef uint8_t count;
typedef uint8_t widths;
typedef uint8_t length;
typedef uint16_t delay;
typedef uint16_t channel;

typedef enum
{
_250kbps = 2,
_1Mbps = 0,
_2Mbps = 1
} air_data_rate;


typedef enum
{
_0dBm = 3,
_6dBm = 2,
_12dBm = 1,
_18dBm = 0
} output_power;

/* Main Functions */
void nrf24l01p_rx_init(channel MHz, air_data_rate bps);
void nrf24l01p_tx_init(channel MHz, air_data_rate bps);


/* Blocking transmit (will pulse CE) - returns STATUS */
uint8_t nrf24l01p_ptx_transmit(uint8_t* tx_payload, uint8_t length);


/* Transmit without CE pulse (enqueue into TX FIFO) - returns STATUS */
uint8_t nrf24l01p_write_tx_payload(uint8_t* tx_payload, uint8_t length, bool no_ack);


/* Receive: reads dynamic or fixed-length payload and returns payload length (0 on error) */
uint8_t nrf24l01p_rx_receive(uint8_t* rx_payload);


/* Check TX DS or MAX_RT and clear appropriately */
void nrf24l01p_tx_irq_handler(void);
/* Sub Functions */
void nrf24l01p_reset(void);


void nrf24l01p_prx_mode(void);
void nrf24l01p_ptx_mode(void);


void nrf24l01p_power_up(void);
void nrf24l01p_power_down(void);


uint8_t nrf24l01p_get_status(void);
uint8_t nrf24l01p_get_fifo_status(void);
/* Static payload lengths */
void nrf24l01p_rx_set_payload_widths(widths bytes);


/* multi-byte register helpers */
uint8_t nrf24l01p_read_register(uint8_t reg, uint8_t* buf, uint8_t len);
uint8_t nrf24l01p_write_register(uint8_t reg, const uint8_t* buf, uint8_t len);


/* single byte helpers kept for convenience */
static inline uint8_t nrf24l01p_read_reg(uint8_t reg, uint8_t* val) { return nrf24l01p_read_register(reg, val, 1); }
static inline uint8_t nrf24l01p_write_reg(uint8_t reg, uint8_t val) { return nrf24l01p_write_register(reg, &val, 1); }


void nrf24l01p_flush_rx_fifo(void);
void nrf24l01p_flush_tx_fifo(void);
/* Clear IRQ flags */
void nrf24l01p_clear_rx_dr(void);
void nrf24l01p_clear_tx_ds(void);
void nrf24l01p_clear_max_rt(void);


/* RF settings */
void nrf24l01p_set_rf_channel(channel MHz);
void nrf24l01p_set_rf_tx_output_power(output_power dBm);
void nrf24l01p_set_rf_air_data_rate(air_data_rate bps);


void nrf24l01p_set_crc_length(length bytes);
void nrf24l01p_set_address_widths(widths bytes);
void nrf24l01p_auto_retransmit_count(count cnt);
void nrf24l01p_auto_retransmit_delay(delay us);

/* Address helpers */
void nrf24l01p_set_tx_address(const uint8_t* addr, uint8_t len);
void nrf24l01p_set_rx_address(uint8_t pipe, const uint8_t* addr, uint8_t len);


/* ACK payload and dynamic payload helpers */
void nrf24l01p_activate_features(void); /* run ACTIVATE 0x73 */
void nrf24l01p_enable_ack_payload(void);
uint8_t nrf24l01p_write_ack_payload(uint8_t pipe, const uint8_t* data, uint8_t length);


/* Read dynamic payload width */
uint8_t nrf24l01p_read_rx_payload_width(void);


/* utilities */
uint8_t nrf24l01p_get_rx_payload_pipe(void);

/* Send buffer split into multiple packets if needed */
uint8_t nrf24l01p_send_buffer(const uint8_t* buf, uint16_t size);


/* Commands */
#define NRF24L01P_CMD_R_REGISTER 0b00000000
#define NRF24L01P_CMD_W_REGISTER 0b00100000
#define NRF24L01P_CMD_R_RX_PAYLOAD 0b01100001
#define NRF24L01P_CMD_W_TX_PAYLOAD 0b10100000
#define NRF24L01P_CMD_FLUSH_TX 0b11100001
#define NRF24L01P_CMD_FLUSH_RX 0b11100010
#define NRF24L01P_CMD_REUSE_TX_PL 0b11100011
#define NRF24L01P_CMD_R_RX_PL_WID 0b01100000
#define NRF24L01P_CMD_W_ACK_PAYLOAD 0b10101000
#define NRF24L01P_CMD_W_TX_PAYLOAD_NOACK 0b10110000
#define NRF24L01P_CMD_NOP 0b11111111
#define NRF24L01P_CMD_ACTIVATE 0x50
/* Registers */
#define NRF24L01P_REG_CONFIG 0x00
#define NRF24L01P_REG_EN_AA 0x01
#define NRF24L01P_REG_EN_RXADDR 0x02
#define NRF24L01P_REG_SETUP_AW 0x03
#define NRF24L01P_REG_SETUP_RETR 0x04
#define NRF24L01P_REG_RF_CH 0x05
#define NRF24L01P_REG_RF_SETUP 0x06
#define NRF24L01P_REG_STATUS 0x07
#define NRF24L01P_REG_OBSERVE_TX 0x08
#define NRF24L01P_REG_RPD 0x09
#define NRF24L01P_REG_RX_ADDR_P0 0x0A
#define NRF24L01P_REG_RX_ADDR_P1 0x0B
#define NRF24L01P_REG_RX_ADDR_P2 0x0C
#define NRF24L01P_REG_RX_ADDR_P3 0x0D
#define NRF24L01P_REG_RX_ADDR_P4 0x0E
#define NRF24L01P_REG_RX_ADDR_P5 0x0F
#define NRF24L01P_REG_TX_ADDR 0x10
#define NRF24L01P_REG_RX_PW_P0 0x11
#define NRF24L01P_REG_RX_PW_P1 0x12
#define NRF24L01P_REG_RX_PW_P2 0x13
#define NRF24L01P_REG_RX_PW_P3 0x14
#define NRF24L01P_REG_RX_PW_P4 0x15
#define NRF24L01P_REG_RX_PW_P5 0x16
#define NRF24L01P_REG_FIFO_STATUS 0x17
#define NRF24L01P_REG_DYNPD 0x1C
#define NRF24L01P_REG_FEATURE 0x1D


#endif /* __NRF24L01P_H__ */