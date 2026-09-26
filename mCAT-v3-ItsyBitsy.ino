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
  imuInit();
  pressureInit();

}

void loop() {
    // 1. Process incoming commands or debug prints
    handleSpiCom();

    // 2. Example: Send IMU readings
    imuData currentImu = getImuData();
    if (!sendImuPacket(currentImu)) {
        // Handle buffer overflow if necessary
    }
    Serial.println(currentImu.accelX);

    // 3. Example: Send Pressure readings
    pressureData currentPressure = getPressureData();
    if (!sendPressurePacket(currentPressure)) {
        // Handle buffer overflow if necessary
    }
    Serial.println(currentPressure.pressure);
    delay(50); // Adjust according to sampling rate
}