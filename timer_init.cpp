#include "timer_init.h"

// 100Hz timing loop

// Use timer counter 3
Adafruit_ZeroTimer zerotimer = Adafruit_ZeroTimer(3);

void TC3_Handler() {
    Adafruit_ZeroTimer::timerHandler(3);
}

// timer callback 
volatile int val = 0;
void TimerCallback0() {
    analogWrite(A3, val);
    val ^= 255;
}

// 16-bit timer on TC3
void initLoopTiming() {
    
    zerotimer.enable(false);
    
    zerotimer.configure(TC_CLOCK_PRESCALER_DIV16,
    TC_COUNTER_SIZE_16BIT,
    TC_WAVE_GENERATION_MATCH_FREQ
    );

    zerotimer.setCompare(0, (ITSYBITSY_CLOCK_FREQ/16)/MAIN_LOOP_FREQ);
    zerotimer.setCallback(true, TC_CALLBACK_CC_CHANNEL0, TimerCallback0);
    zerotimer.enable(true);
}



