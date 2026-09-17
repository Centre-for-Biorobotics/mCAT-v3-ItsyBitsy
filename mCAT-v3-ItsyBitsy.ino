#include <Arduino.h>
#include "timer_init.h"
#include "config.h"
#include "flipper_motion.h"
#include "locomotion_control.h"
#include "imu_pressure.h"
#include <Wire.h>

void setup() {
  Serial.begin(SERIAL_SPEED_USB);
  pressureInit();

}

void loop() {
  /*
  
  imuData currentData = getImuData();
  
  Serial.print("Accel X: ");
  Serial.println(currentData.accelX);
  Serial.print("Accel Y: ");
  Serial.println(currentData.accelY);
  Serial.print("Accel Z: ");
  Serial.println(currentData.accelZ);
  
  Serial.print("Gyro X: ");
  Serial.println(currentData.gyroX);
  Serial.print("Gyro Y: ");
  Serial.println(currentData.gyroY);
  Serial.print("Gyro Z: ");
  Serial.println(currentData.gyroZ);
  */

  pressureData currentData = getPressureData();

  Serial.print("pressure (mbar): ");
  Serial.println(currentData.pressure);
  Serial.print("depth (m): ");
  Serial.println(currentData.depth);

  delay(250);
}