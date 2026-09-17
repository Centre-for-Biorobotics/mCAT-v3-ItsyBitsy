#ifndef SPI_COM_H
#define SPI_COM_H

#include <Arduino.h>
#include "wiring_private.h"

// Buffer configuration sizes
#define RX_BUFFER_SIZE 64
#define TX_BUFFER_SIZE 64

// Configuration Enums
enum spi_transfer_mode
{
  SERCOM_SPI_TRANSFER_MODE_0 = 0,
  SERCOM_SPI_TRANSFER_MODE_1 = SERCOM_SPI_CTRLA_CPHA,
  SERCOM_SPI_TRANSFER_MODE_2 = SERCOM_SPI_CTRLA_CPOL,
  SERCOM_SPI_TRANSFER_MODE_3 = SERCOM_SPI_CTRLA_CPHA | SERCOM_SPI_CTRLA_CPOL,
};

enum spi_frame_format
{
  SERCOM_SPI_FRAME_FORMAT_SPI_FRAME      = SERCOM_SPI_CTRLA_FORM(0),
  SERCOM_SPI_FRAME_FORMAT_SPI_FRAME_ADDR = SERCOM_SPI_CTRLA_FORM(2),
};

enum spi_character_size
{
  SERCOM_SPI_CHARACTER_SIZE_8BIT = SERCOM_SPI_CTRLB_CHSIZE(0),
  SERCOM_SPI_CHARACTER_SIZE_9BIT = SERCOM_SPI_CTRLB_CHSIZE(1),
};

enum spi_data_order
{
  SERCOM_SPI_DATA_ORDER_LSB = SERCOM_SPI_CTRLA_DORD,
  SERCOM_SPI_DATA_ORDER_MSB   = 0,
};

// Global volatile state flags & buffers (shared with .cpp file)
extern volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
extern volatile uint8_t rx_head;
extern volatile uint8_t rx_tail;

extern volatile uint8_t tx_buffer[TX_BUFFER_SIZE];
extern volatile uint8_t tx_head;
extern volatile uint8_t tx_tail;

extern volatile bool cs_selected;

// Function Prototypes
void SPI_Slave_Setup(void);
bool send_spi_byte(uint8_t byte);
void handleSpiCom();
void OnTransmissionStart(void);

#endif // SPI_COM_H