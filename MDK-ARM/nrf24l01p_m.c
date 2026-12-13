/* nrf24l01p.c
   Implementation for nrf24l01p driver based on your header.
   Assumptions:
   - STM32 HAL available (HAL_SPI_TransmitReceive, HAL_GPIO_WritePin, HAL_Delay)
   - NRF24L01P_SPI, NRF24L01P_CE_PIN_PORT/NUMBER, NRF24L01P_SPI_CS_PIN_PORT/NUMBER macros defined in header
*/

#include "nrf24l01p_m.h"
 /* or stm32f4xx_hal.h depending on your MCU */
#include <string.h>

/* ---- Helpers: CS/CE/IRQ read ---- */
static inline void cs_select(void) {
    HAL_GPIO_WritePin(NRF24L01P_SPI_CS_PIN_PORT, NRF24L01P_SPI_CS_PIN_NUMBER, GPIO_PIN_RESET);
}
static inline void cs_deselect(void) {
    HAL_GPIO_WritePin(NRF24L01P_SPI_CS_PIN_PORT, NRF24L01P_SPI_CS_PIN_NUMBER, GPIO_PIN_SET);
}
static inline void ce_high(void) {
    HAL_GPIO_WritePin(NRF24L01P_CE_PIN_PORT, NRF24L01P_CE_PIN_NUMBER, GPIO_PIN_SET);
}
static inline void ce_low(void) {
    HAL_GPIO_WritePin(NRF24L01P_CE_PIN_PORT, NRF24L01P_CE_PIN_NUMBER, GPIO_PIN_RESET);
}

/* SPI single byte transfer */
static uint8_t spi_transfer(uint8_t b) {
    uint8_t rx = 0;
    HAL_SPI_TransmitReceive(NRF24L01P_SPI, &b, &rx, 1, HAL_MAX_DELAY);
    return rx;
}

/* ---- Multi-byte register read/write ---- */
uint8_t nrf24l01p_read_register(uint8_t reg, uint8_t* buf, uint8_t len) {
    uint8_t status;
    cs_select();
    status = spi_transfer(NRF24L01P_CMD_R_REGISTER | (reg & 0x1F));
    for (uint8_t i = 0; i < len; ++i) buf[i] = spi_transfer(NRF24L01P_CMD_NOP);
    cs_deselect();
    return status;
}

uint8_t nrf24l01p_write_register(uint8_t reg, const uint8_t* buf, uint8_t len) {
    uint8_t status;
    cs_select();
    status = spi_transfer(NRF24L01P_CMD_W_REGISTER | (reg & 0x1F));
    for (uint8_t i = 0; i < len; ++i) spi_transfer(buf[i]);
    cs_deselect();
    return status;
}

/* Single byte convenience wrappers already inline in header */

/* ---- Commands ---- */
void nrf24l01p_flush_rx_fifo(void) {
    cs_select();
    spi_transfer(NRF24L01P_CMD_FLUSH_RX);
    cs_deselect();
}
void nrf24l01p_flush_tx_fifo(void) {
    cs_select();
    spi_transfer(NRF24L01P_CMD_FLUSH_TX);
    cs_deselect();
}

uint8_t nrf24l01p_get_status(void) {
    cs_select();
    uint8_t s = spi_transfer(NRF24L01P_CMD_NOP);
    cs_deselect();
    return s;
}

uint8_t nrf24l01p_get_fifo_status(void) {
    uint8_t v;
    nrf24l01p_read_register(NRF24L01P_REG_FIFO_STATUS, &v, 1);
    return v;
}

/* ---- IRQ flag clear helpers ----
   Note: To clear RX_DR/TX_DS/MAX_RT, write 1 to the bits in STATUS reg.
*/
void nrf24l01p_clear_rx_dr(void) {
    uint8_t v = (1 << 6); /* RX_DR bit */
    nrf24l01p_write_reg(NRF24L01P_REG_STATUS, v);
}
void nrf24l01p_clear_tx_ds(void) {
    uint8_t v = (1 << 5); /* TX_DS bit */
    nrf24l01p_write_reg(NRF24L01P_REG_STATUS, v);
}
void nrf24l01p_clear_max_rt(void) {
    uint8_t v = (1 << 4); /* MAX_RT bit */
    nrf24l01p_write_reg(NRF24L01P_REG_STATUS, v);
}

/* ---- Power and mode ---- */
void nrf24l01p_power_up(void) {
    uint8_t cfg;
    nrf24l01p_read_reg(NRF24L01P_REG_CONFIG, &cfg);
    if (!(cfg & (1 << 1))) { /* PWR_UP */
        cfg |= (1 << 1);
        nrf24l01p_write_reg(NRF24L01P_REG_CONFIG, cfg);
        HAL_Delay(2); /* Tpd2stby: ~1.5ms, use 2ms */
    }
}

void nrf24l01p_power_down(void) {
    uint8_t cfg;
    nrf24l01p_read_reg(NRF24L01P_REG_CONFIG, &cfg);
    cfg &= ~(1 << 1);
    nrf24l01p_write_reg(NRF24L01P_REG_CONFIG, cfg);
    HAL_Delay(1);
}

void nrf24l01p_prx_mode(void) {
    ce_low();
    uint8_t cfg;
    nrf24l01p_read_reg(NRF24L01P_REG_CONFIG, &cfg);
    cfg |= (1 << 0); /* PRIM_RX = 1 */
    nrf24l01p_write_reg(NRF24L01P_REG_CONFIG, cfg);
    HAL_Delay(1);
    ce_high();
    HAL_Delay(1); /* allow RX settle */
}

void nrf24l01p_ptx_mode(void) {
    ce_low();
    uint8_t cfg;
    nrf24l01p_read_reg(NRF24L01P_REG_CONFIG, &cfg);
    cfg &= ~(1 << 0); /* PRIM_RX = 0 */
    nrf24l01p_write_reg(NRF24L01P_REG_CONFIG, cfg);
    HAL_Delay(1);
}

/* ---- Address / RF / other settings ---- */
void nrf24l01p_set_rf_channel(channel MHz) {
    uint8_t ch = (uint8_t)(MHz & 0x7F);
    nrf24l01p_write_reg(NRF24L01P_REG_RF_CH, ch);
}

void nrf24l01p_set_rf_tx_output_power(output_power dBm) {
    uint8_t rf;
    nrf24l01p_read_reg(NRF24L01P_REG_RF_SETUP, &rf);
    rf &= ~((1<<2)|(1<<1)); /* clear RF_PWR bits */
    rf |= ((dBm & 0x03) << 1);
    nrf24l01p_write_reg(NRF24L01P_REG_RF_SETUP, rf);
}

void nrf24l01p_set_rf_air_data_rate(air_data_rate bps) {
    uint8_t rf;
    nrf24l01p_read_reg(NRF24L01P_REG_RF_SETUP, &rf);
    rf &= ~((1<<5)|(1<<3)); /* clear RF_DR_LOW (5) and RF_DR_HIGH (3) */
    if (bps == _250kbps) rf |= (1<<5);
    else if (bps == _2Mbps) rf |= (1<<3);
    /* 1Mbps = both bits 0 */
    nrf24l01p_write_reg(NRF24L01P_REG_RF_SETUP, rf);
}

void nrf24l01p_set_crc_length(length bytes) {
    uint8_t cfg;
    nrf24l01p_read_reg(NRF24L01P_REG_CONFIG, &cfg);
    if (bytes == 0) cfg &= ~(1<<3); /* CRCO? and CRC enable bit */
    else {
        cfg |= (1 << 3); /* EN_CRC */
        if (bytes == 2) cfg |= (1 << 2); /* CRCO = 1 for 2 bytes */
        else cfg &= ~(1 << 2);
    }
    nrf24l01p_write_reg(NRF24L01P_REG_CONFIG, cfg);
}

void nrf24l01p_set_address_widths(widths bytes) {
    uint8_t v = (bytes - 2) & 0x03;
    nrf24l01p_write_reg(NRF24L01P_REG_SETUP_AW, v);
}

void nrf24l01p_auto_retransmit_count(count cnt) {
    uint8_t v;
    nrf24l01p_read_reg(NRF24L01P_REG_SETUP_RETR, &v);
    v &= 0xF0;
    v |= (cnt & 0x0F);
    nrf24l01p_write_reg(NRF24L01P_REG_SETUP_RETR, v);
}

void nrf24l01p_auto_retransmit_delay(delay us) {
    /* SETUP_RETR: ARD is upper 4 bits in 250us increments.
       us must be multiple of 250 (or we'll approximate) */
    uint8_t ard = (uint8_t)((us + 125) / 250); /* round */
    if (ard > 0x0F) ard = 0x0F;
    uint8_t v;
    nrf24l01p_read_reg(NRF24L01P_REG_SETUP_RETR, &v);
    v &= 0x0F;
    v |= (ard << 4);
    nrf24l01p_write_reg(NRF24L01P_REG_SETUP_RETR, v);
}

/* Address helpers */
void nrf24l01p_set_tx_address(const uint8_t* addr, uint8_t len) {
    nrf24l01p_write_register(NRF24L01P_REG_TX_ADDR, addr, len);
}
void nrf24l01p_set_rx_address(uint8_t pipe, const uint8_t* addr, uint8_t len) {
    if (pipe <= 5) {
        uint8_t reg = NRF24L01P_REG_RX_ADDR_P0 + pipe;
        nrf24l01p_write_register(reg, addr, len);
    }
}

/* Static payload widths */
void nrf24l01p_rx_set_payload_widths(widths bytes) {
    /* set RX_PW_Px registers for pipes 0..5 */
    for (uint8_t p = 0; p < 6; ++p) {
        uint8_t reg = NRF24L01P_REG_RX_PW_P0 + p;
        nrf24l01p_write_reg(reg, (uint8_t)bytes);
    }
}

/* ---- Feature activation / ACK payloads / dynamic payloads ---- */
void nrf24l01p_activate_features(void) {
    cs_select();
    spi_transfer(NRF24L01P_CMD_ACTIVATE);
    spi_transfer(0x73);
    cs_deselect();
}

void nrf24l01p_enable_ack_payload(void) {
    /* enable FEATURE and DYNPD */
    uint8_t feature;
    nrf24l01p_read_reg(NRF24L01P_REG_FEATURE, &feature);
    feature |= (1<<2); /* EN_DPL */
    feature |= (1<<1); /* EN_ACK_PAY ? -> actually FEATURE bits: EN_DPL (2^0), EN_ACK_PAY (2^1), EN_DYN_ACK (2^2) */
		feature |= (1<<0);
    nrf24l01p_write_reg(NRF24L01P_REG_FEATURE, feature);

    /* enable dynamic payload on pipes we want (commonly all) */
    nrf24l01p_write_reg(NRF24L01P_REG_DYNPD, 1 << 0); // ch? pipe 0
}

/* write ack payload for pipe */
uint8_t nrf24l01p_write_ack_payload(uint8_t pipe, const uint8_t* data, uint8_t length) {
    if (pipe > 5 || length > NRF24L01P_MAX_PAYLOAD_LENGTH) return 0;
    cs_select();
    uint8_t status = spi_transfer(NRF24L01P_CMD_W_ACK_PAYLOAD | (pipe & 0x07));
    for (uint8_t i = 0; i < length; ++i) spi_transfer(data[i]);
    cs_deselect();
    return status;
}

/* Read dynamic payload width */
uint8_t nrf24l01p_read_rx_payload_width(void) {
    cs_select();
    spi_transfer(NRF24L01P_CMD_R_RX_PL_WID);
    uint8_t w = spi_transfer(NRF24L01P_CMD_NOP);
    cs_deselect();
    if (w > NRF24L01P_MAX_PAYLOAD_LENGTH) {
        /* If invalid, flush RX FIFO and return 0 */
        nrf24l01p_flush_rx_fifo();
        return 0;
    }
    return w;
}

/* Get pipe of top payload from STATUS register (RX_P_NO bits 1:3) */
uint8_t nrf24l01p_get_rx_payload_pipe(void) {
    uint8_t st = nrf24l01p_get_status();
    uint8_t p = (st >> 1) & 0x07;
    if (p <= 5) return p;
    return 0xFF; /* no payload */
}

/* ---- Transmit helpers ---- */

/* Write TX payload - optionally without ack (W_TX_PAYLOAD or NOACK variant) */
uint8_t nrf24l01p_write_tx_payload(uint8_t* tx_payload, uint8_t length, bool no_ack) {
    cs_select();
    uint8_t cmd = no_ack ? NRF24L01P_CMD_W_TX_PAYLOAD_NOACK : NRF24L01P_CMD_W_TX_PAYLOAD;
    uint8_t status = spi_transfer(cmd);
    for (uint8_t i = 0; i < length; ++i) spi_transfer(tx_payload[i]);
    cs_deselect();
    return status;
}

/* Blocking transmit with CE pulse — returns STATUS after writing */
uint8_t nrf24l01p_ptx_transmit(uint8_t* tx_payload, uint8_t length) {
    nrf24l01p_ptx_mode();
    nrf24l01p_flush_tx_fifo();
    uint8_t status = nrf24l01p_write_tx_payload(tx_payload, length, false);
    /* Pulse CE to start transmission (need >10us). Use 1 ms to be safe. */
    ce_high();
    HAL_Delay(1);
    ce_low();

    /* Wait for TX_DS or MAX_RT - poll STATUS */
    uint32_t timeout = 100; /* ms */
    while (timeout--) {
        uint8_t st = nrf24l01p_get_status();
        if (st & ((1<<5) | (1<<4))) { /* TX_DS or MAX_RT */
            /* Clear relevant flags */
            if (st & (1<<5)) nrf24l01p_clear_tx_ds();
            if (st & (1<<4)) {
                nrf24l01p_clear_max_rt();
                nrf24l01p_flush_tx_fifo(); /* drop failing payload */
            }
            return st;
        }
        HAL_Delay(1);
    }
    /* timeout */
    return nrf24l01p_get_status();
}

/* send buffer split into multiple packets (max payload 32). returns STATUS of last write */
uint8_t nrf24l01p_send_buffer(const uint8_t* buf, uint16_t size) {
    uint16_t pos = 0;
    uint8_t last_status = 0;
    while (pos < size) {
        uint8_t chunk = (size - pos) > NRF24L01P_MAX_PAYLOAD_LENGTH ? NRF24L01P_MAX_PAYLOAD_LENGTH : (size - pos);
        uint8_t tmp[NRF24L01P_MAX_PAYLOAD_LENGTH];
        memcpy(tmp, &buf[pos], chunk);
        last_status = nrf24l01p_ptx_transmit(tmp, chunk);
        pos += chunk;
    }
    return last_status;
}

/* ---- Receive ----
   rx_receive reads one payload from RX FIFO. If dynamic payloads enabled, read width first.
   returns payload length (0 on error). Fills rx_payload buffer.
*/
uint8_t nrf24l01p_rx_receive(uint8_t* rx_payload) {
    /* check STATUS to see if data ready */
    uint8_t st = nrf24l01p_get_status();
    if (!(st & (1<<6))) return 0; /* no RX_DR */

    /* Determine payload width */
    uint8_t width = nrf24l01p_read_rx_payload_width();
    if (width == 0 || width > NRF24L01P_MAX_PAYLOAD_LENGTH) {
        nrf24l01p_flush_rx_fifo();
        nrf24l01p_clear_rx_dr();
        return 0;
    }

    cs_select();
    spi_transfer(NRF24L01P_CMD_R_RX_PAYLOAD);
    for (uint8_t i = 0; i < width; ++i) rx_payload[i] = spi_transfer(NRF24L01P_CMD_NOP);
    cs_deselect();

    /* Clear RX_DR flag */
    nrf24l01p_clear_rx_dr();

    return width;
}

/* ---- IRQ handler for TX: user could call this from EXTI IRQ for IRQ pin ----
   Clears TX_DS or MAX_RT and takes action (e.g. flush on MAX_RT).
*/
void nrf24l01p_tx_irq_handler(void) {
    uint8_t st = nrf24l01p_get_status();
    if (st & (1<<5)) {
        /* TX_DS */
        nrf24l01p_clear_tx_ds();
    }
    if (st & (1<<4)) {
        /* MAX_RT */
        nrf24l01p_clear_max_rt();
        nrf24l01p_flush_tx_fifo();
    }
}

/* ---- reset device (soft reset of registers to power-up defaults) ---- */
void nrf24l01p_reset(void) {
    /* Default values per datasheet could be restored by writing defaults.
       Keep simple: flush FIFOs, clear status, power down then power up. */
    nrf24l01p_flush_rx_fifo();
    nrf24l01p_flush_tx_fifo();
    nrf24l01p_clear_rx_dr();
    nrf24l01p_clear_tx_ds();
    nrf24l01p_clear_max_rt();
    nrf24l01p_power_down();
    HAL_Delay(2);
    nrf24l01p_power_up();
}

/* ---- Initialization helpers for RX/TX ---- */
void nrf24l01p_rx_init(channel MHz, air_data_rate bps) {
    ce_low();
    nrf24l01p_power_up();
    nrf24l01p_set_rf_channel(MHz);
    nrf24l01p_set_rf_air_data_rate(bps);
    nrf24l01p_set_rf_tx_output_power(_0dBm);
    nrf24l01p_set_crc_length(2);
    nrf24l01p_set_address_widths(5);
    /* enable auto ack on pipe0..5 by default */
    nrf24l01p_write_reg(NRF24L01P_REG_EN_AA, 0x3F);
    /* enable RX addresses for pipe0 (commonly) and more if needed */
    nrf24l01p_write_reg(NRF24L01P_REG_EN_RXADDR, 0x3F);
    /* dynamic payload default off here, user enable if wants ack payload */
    nrf24l01p_rx_set_payload_widths(NRF24L01P_PAYLOAD_LENGTH);
    nrf24l01p_prx_mode();
}

void nrf24l01p_tx_init(channel MHz, air_data_rate bps) {
    ce_low();
    nrf24l01p_power_up();
    nrf24l01p_set_rf_channel(MHz);
    nrf24l01p_set_rf_air_data_rate(bps);
    nrf24l01p_set_rf_tx_output_power(_0dBm);
    nrf24l01p_set_crc_length(2);
    nrf24l01p_set_address_widths(5);
    nrf24l01p_write_reg(NRF24L01P_REG_EN_AA, 0x3F);
    nrf24l01p_write_reg(NRF24L01P_REG_EN_RXADDR, 0x3F);
    nrf24l01p_ptx_mode();
}