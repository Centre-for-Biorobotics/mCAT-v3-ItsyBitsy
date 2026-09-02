#ifndef IMU_PRESSURE_H
#define IMU_PRESSURE_H

#include <Wire.h>
#include "config.h"
#include "SparkFun_BMI270_Arduino_Library.h"
#include "MS5837.h"

void imu_init();
void pressure_init();


#endif // IMU_PRESSURE_H