#include <Arduino.h>
#include "timer_init.h"
#include "config.h"
#include "flipper_motion.h"
#include "locomotion_control.h"
#include "imu_pressure.h"
#include "spi_com.h"
#include <Wire.h>

void setup() {
  SPI_Slave_Setup();
  

}

void loop() {
  handleSpiCom();

  static unsigned long lastTxTime = 0;
  if (millis() - lastTxTime >= 2000) {
    lastTxTime = millis();

    send_spi_byte('H');
    send_spi_byte('E');
    send_spi_byte('L');
    send_spi_byte('L');
    send_spi_byte('O');
  }

}