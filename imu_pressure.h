#ifndef IMU_PRESSURE_H
#define IMU_PRESSURE_H

#include <Wire.h>
#include "config.h"
#include "src/BMI270/src/SparkFun_BMI270_Arduino_Library.h"
#include "src/MS5837/MS5837.h"

// This will be returned by getImuData()
struct imuData {
    float accelX, accelY, accelZ;
    float gyroX, gyroY, gyroZ;
};

// This will be returned by getPressureData()
struct pressureData {
    float pressure;
    float depth;
};

void imuInit();
void pressureInit();
imuData getImuData();
pressureData getPressureData();

#endif // IMU_PRESSURE_H