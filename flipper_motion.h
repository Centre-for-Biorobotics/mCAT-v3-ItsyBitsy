#ifndef FLIPPERMOTION_H
#define FLIPPERMOTION_H

#include <Arduino.h>
#include "STS3032.h"
#include "config.h"

class FlipperMotion {
    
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
        void initialize(const int servo_id);
        void update();
        void stop();
};

#endif //FLIPPERMOTION_H