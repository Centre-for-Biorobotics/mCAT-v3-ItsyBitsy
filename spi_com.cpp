#include "spi_com.h"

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

// TX state counters
volatile uint8_t data = 0;
volatile uint8_t dataCount = 52;

// Safe volatile ring buffer for passing received RX data to loop()
#define RX_BUFFER_SIZE 64
volatile uint8_t rx_buffer[RX_BUFFER_SIZE];
volatile uint8_t rx_head = 0;
volatile uint8_t rx_tail = 0;

// Same buffer for sending RX data to master
#define TX_BUFFER_SIZE 64
volatile uint8_t tx_buffer[TX_BUFFER_SIZE];
volatile uint8_t tx_head = 0;
volatile uint8_t tx_tail = 0;

// Status flags
volatile bool cs_selected = false;

void SPI_Slave_Setup();
void OnTransmissionStart();

void setup()
{
  Serial.begin(115200);
  while (!Serial && millis() < 3000); // Wait up to 3s for Serial Monitor

  Serial.println("--- SAMD21 SPI Slave Starting ---");
  SPI_Slave_Setup();
  Serial.println("--- Ready! Listening on Pin A2 (CS) ---");
}

void loop()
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

    Serial.print("Received: 0x");
    if (rx_byte < 0x10) Serial.print("0");
    Serial.print(rx_byte, HEX);
    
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
  tx_buffer[tx_head] = byte;
  tx_head = next_head;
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