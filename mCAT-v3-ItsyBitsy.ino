#include <Arduino.h>
#include "timer_init.h"
#include "config.h"
#include "flipper_motion.h"
#include "locomotion_control.h"
#include "imu_pressure.h"
#include <Wire.h>
FlipperMotion motor[NUM_OF_MOTORS];
void setup() {
  Serial.begin(SERIAL_SPEED_USB);
    for (int motornum = 0; motornum < NUM_OF_MOTORS; motornum++) {
    motor[motornum].initialize(motornum);
  }

}

void loop() {
  
}