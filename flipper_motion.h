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
        int zeroDirection;
        int calibratedZero;
        int reversed, reversedSense;
        int amplitude;
        float phaseOffset;
        int servoPosition;
        void initialize(byte motorNum);
        void update();
        void stop();
};

#endif //FLIPPERMOTION_H