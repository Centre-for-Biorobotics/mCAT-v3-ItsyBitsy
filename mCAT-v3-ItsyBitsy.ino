#include <Arduino.h>
#include "timer_init.h"
#include "config.h"

void setup() {
  Serial.begin(SERIAL_SPEED);
  pinMode(A3, OUTPUT);
  initLoopTiming();

}

void loop() {

}