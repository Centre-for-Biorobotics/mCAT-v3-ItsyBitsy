#ifndef FLIPPERMOTION_H
#define FLIPPERMOTION_H

#include <Arduino.h>
#include "src/STS3032/STS3032.h"
#include "config.h"
#include "wiring_private.h"


class FlipperMotion {
    STS3032 servo;
    STS3032::Feedback feedback;
    void move(int movement);

    public:
        float frequency;
        int zero_direction;
        int calibrated_zero;
        int reversed, reversed_sense;
        int amplitude;
        float phase_offset;
        int servo_position;
        void initialize(byte motor_num);
        void update();
        void stop();
};

#endif //FLIPPERMOTION_H