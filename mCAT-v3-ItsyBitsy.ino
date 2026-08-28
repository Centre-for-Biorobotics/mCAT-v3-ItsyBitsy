#include <Arduino.h>
#include "timer_init.h"
#include "config.h"
#include "flipper_motion.h"
#include "locomotion_control.h"
#include <Wire.h>

void setup() {
  Serial.begin(SERIAL_SPEED_USB);
  pinMode(A3, OUTPUT);
  initLoopTiming();

}

void loop() {

}