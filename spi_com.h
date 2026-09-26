#ifndef SPI_COM_H
#define SPI_COM_H

#include <Arduino.h>
#include "wiring_private.h"
#include "imu_pressure.h"

// Buffer configuration sizes
#define RX_BUFFER_SIZE 128
#define TX_BUFFER_SIZE 128

// Packet type definitions
#define TYPE_IMU 0x01
#define TYPE_PRESSURE 0x02
#define START_BYTE 0xAA

// This will enable the raspberry to differentiate the data sent
struct __attribute__((__packed__)) ImuPacket {  
    uint8_t start = START_BYTE;
    uint8_t type = TYPE_IMU;
    imuData payload;
    uint8_t checksum;
};

struct __attribute__((__packed__)) PressurePacket {
    uint8_t start = START_BYTE;
    uint8_t type  = TYPE_PRESSURE;
    pressureData payload;
    uint8_t checksum;
};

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
uint8_t calcChecksum(const uint8_t* data, size_t len);
bool sendImuPacket(const imuData& data);
bool sendPressurePacket(const pressureData& data);

#endif // SPI_COM_H