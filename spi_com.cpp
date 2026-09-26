#include "spi_com.h"

// TX state counters
volatile uint8_t data = 0;
volatile uint8_t dataCount = 52;

// Safe volatile ring buffer for passing received RX data to loop()
volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_head = 0;
volatile uint8_t rx_tail = 0;

// Similar buffer for sending RX data to master
volatile uint8_t tx_buffer[TX_BUFFER_SIZE];
volatile uint8_t tx_head = 0;
volatile uint8_t tx_tail = 0;

// Status flags
volatile bool cs_selected = false;

uint8_t calcChecksum(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
    }
    return crc;
}

void handleSpiCom()
{
  // 1. Print CS event notification
  if (cs_selected) {
    Serial.println("\n[CS LOW] SPI Master selected this device");
    cs_selected = false;
  }

  // 2. Empty the ring buffer and print received SPI bytes
  while (rx_head != rx_tail) {
    uint8_t rx_byte = rx_buffer[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUFFER_SIZE;

    //Serial.print("Received: 0x");
    if (rx_byte < 0x10) Serial.print("0");
    //Serial.print(rx_byte, HEX);
    
    // Print ASCII character if printable
    if (rx_byte >= 32 && rx_byte <= 126) {
      Serial.print(" ('");
      Serial.print((char)rx_byte);
      Serial.print("')");
    }
    Serial.println();
  }
}

void SPI_Slave_Setup()
{
  // Set pin modes
  pinPeripheral(MISO, PIO_SERCOM_ALT);
  pinPeripheral(MOSI, PIO_SERCOM_ALT);
  pinPeripheral(SCK,  PIO_SERCOM_ALT);
  pinPeripheral(A2,   PIO_SERCOM_ALT); // CS on PB09
  
  sercom4.disableSPI();
  sercom4.resetSPI();

  // Setting up NVIC
  NVIC_EnableIRQ(SERCOM4_IRQn);
  NVIC_SetPriority(SERCOM4_IRQn, (1 << __NVIC_PRIO_BITS) - 1);
  
  // Setting the CTRLA register
  SERCOM4->SPI.CTRLA.reg = SERCOM_SPI_CTRLA_MODE_SPI_SLAVE        |   // Set as slave
               SERCOM_SPI_CTRLA_DIPO(SERCOM_RX_PAD_2) |   // Set input register (MOSI)
               SERCOM_SPI_CTRLA_DOPO(SPI_PAD_0_SCK_3) |   // Set output register (MISO)
               SERCOM_SPI_TRANSFER_MODE_0             |   // SPI Mode 0
               SERCOM_SPI_FRAME_FORMAT_SPI_FRAME      |   
               SERCOM_SPI_DATA_ORDER_MSB              ;   // MSB first
  
  // Setting the CTRLB register 
  SERCOM4->SPI.CTRLB.reg = SERCOM_SPI_CTRLB_CHSIZE(SPI_CHAR_SIZE_8_BITS) | 
               SERCOM_SPI_CTRLB_SSDE               |   // CS Low Detection Enable
               SERCOM_SPI_CTRLB_RXEN               |   // Activate SPI receiver
               SERCOM_SPI_CHARACTER_SIZE_8BIT      ;   

  // Set up SPI interrupts
  SERCOM4->SPI.INTENSET.reg = SERCOM_SPI_INTFLAG_SSL   |   // CS low interrupt
                  SERCOM_SPI_INTFLAG_RXC   |   // Receive complete interrupt
                  SERCOM_SPI_INTFLAG_TXC   |
                  SERCOM_SPI_INTFLAG_ERROR |
                  SERCOM_SPI_INTFLAG_DRE   ;
  
  // Enable SPI
  sercom4.enableSPI();
}

bool send_spi_byte(uint8_t byte) {
  uint8_t next_head = (tx_head + 1) % TX_BUFFER_SIZE;
  if (next_head == tx_tail) {
    return false; // Buffer full
  }

  if (tx_head == tx_tail && SERCOM4->SPI.INTFLAG.bit.DRE) {
    SERCOM4->SPI.DATA.reg = byte;
  }

  tx_buffer[tx_head] = byte;
  tx_head = next_head;
  return true;
}

// Serializes and queues an IMU packet into the TX ring buffer
bool sendImuPacket(const imuData& data) {
    ImuPacket pkt;
    pkt.start = START_BYTE;
    pkt.type = TYPE_IMU;
    pkt.payload = data;
    
    // Calculate CRC over everything except the checksum field itself
    pkt.checksum = calcChecksum((const uint8_t*)&pkt, sizeof(ImuPacket) - 1);

    // Verify if there is enough space in tx_buffer for the entire packet (27 bytes)
    uint8_t bytes_in_buffer = (tx_head >= tx_tail) ? 
                              (tx_head - tx_tail) : 
                              (TX_BUFFER_SIZE - (tx_tail - tx_head));
    uint8_t free_space = (TX_BUFFER_SIZE - 1) - bytes_in_buffer;

    if (free_space < sizeof(ImuPacket)) {
        return false; // Not enough buffer space
    }

    // Push each byte of the packed struct into tx_buffer
    const uint8_t* bytePtr = (const uint8_t*)&pkt;
    for (size_t i = 0; i < sizeof(ImuPacket); i++) {
        send_spi_byte(bytePtr[i]);
    }

    return true;
}

// Serializes and queues a Pressure packet into the TX ring buffer
bool sendPressurePacket(const pressureData& data) {
    PressurePacket pkt;
    pkt.start = START_BYTE;
    pkt.type = TYPE_PRESSURE;
    pkt.payload = data;

    // Calculate CRC over everything except the checksum field itself
    pkt.checksum = calcChecksum((const uint8_t*)&pkt, sizeof(PressurePacket) - 1);

    // Verify buffer space (11 bytes)
    uint8_t bytes_in_buffer = (tx_head >= tx_tail) ? 
                              (tx_head - tx_tail) : 
                              (TX_BUFFER_SIZE - (tx_tail - tx_head));
    uint8_t free_space = (TX_BUFFER_SIZE - 1) - bytes_in_buffer;

    if (free_space < sizeof(PressurePacket)) {
        return false; // Not enough buffer space
    }

    // Push each byte into tx_buffer
    const uint8_t* bytePtr = (const uint8_t*)&pkt;
    for (size_t i = 0; i < sizeof(PressurePacket); i++) {
        send_spi_byte(bytePtr[i]);
    }

    return true;
}

void SERCOM4_Handler(void)
{
  /*
  *  1. ERROR
  */
  if (SERCOM4->SPI.INTFLAG.bit.ERROR)
  {
    SERCOM4->SPI.INTFLAG.bit.ERROR = 1;
  }
  
  /*
  *  2. SSL: Slave Select Low
  */
  if (SERCOM4->SPI.INTFLAG.bit.SSL)
  {
    OnTransmissionStart();
    cs_selected = true;
    SERCOM4->SPI.INTFLAG.bit.SSL = 1;
  }

  /*
  *  3. TXC: Transmission Complete
  */
  if (SERCOM4->SPI.INTFLAG.bit.TXC)
  {
    SERCOM4->SPI.INTFLAG.bit.TXC = 1;
  }
  
  /*
  *  4. RXC: Receive Complete
  */
  if (SERCOM4->SPI.INTFLAG.bit.RXC)
  {
    uint8_t readData = (uint8_t)SERCOM4->SPI.DATA.reg; // Reading DATA clears RXC automatically
    
    // Push into ring buffer
    uint8_t next_head = (rx_head + 1) % RX_BUFFER_SIZE;
    if (next_head != rx_tail) { 
      rx_buffer[rx_head] = readData;
      rx_head = next_head;
    }
  }
  
/*
*  5. DRE: Data Register Empty
*/
if (SERCOM4->SPI.INTFLAG.bit.DRE)
{
  if (tx_head != tx_tail) {
    // Transmit next byte from TX buffer
    SERCOM4->SPI.DATA.reg = tx_buffer[tx_tail];
    tx_tail = (tx_tail + 1) % TX_BUFFER_SIZE;
  } else {
    // Buffer empty: Send dummy/filler byte to master
    SERCOM4->SPI.DATA.reg = 0x00; 
  }
}
}

void OnTransmissionStart()
{
  // Pre-load the first byte into DATA register if available
  if (tx_head != tx_tail) {
    SERCOM4->SPI.DATA.reg = tx_buffer[tx_tail];
    tx_tail = (tx_tail + 1) % TX_BUFFER_SIZE;
  } else {
    SERCOM4->SPI.DATA.reg = 0x00; // Dummy default
  }
}