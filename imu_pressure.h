#ifndef IMU_PRESSURE_H
#define IMU_PRESSURE_H

#include <Wire.h>
#include "config.h"
#include "SparkFun_BMI270_Arduino_Library.h"
#include "MS5837.h"

struct imuData;
struct pressureData;

void imu_init();
void pressure_init();
imuData getImuData();
pressureData getPressureData();
pressureData getPressureData();

#endif // IMU_PRESSURE_H