#include "flipper_motion.h"
#define PID_P 1.0
#define PID_I 0.0
#define PID_D 0.0
#define MAX_SPEED 0

STS3032 servo;
const uint8_t SERVO_IDS[] = {1, 2, 3, 4};


void FlipperMotion::stop() {
    // TODO: Torque off but power is still on, soft controlled stop

}

void FlipperMotion::initialize(const int servo_id) {

}

void FlipperMotion::update() {

}

void FlipperMotion::move(int movement) {

}