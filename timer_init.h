#ifndef TIMER_INIT_H
#define TIMER_INIT_H

#include "src/Adafruit_ZeroTimer_Library/Adafruit_ZeroTimer.h"
#include "config.h"

void TC3_Handler();
void TimerCallback0();
void initLoopTiming();

#endif // TIMER_INIT_H