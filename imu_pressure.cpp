#include "imu_pressure.h"

BMI270 imu;
MS5837 pressureSensor;

uint8_t imu_address = IMU_I2C_ADDRESS; // default I2C address for BMI270
uint8_t pressure_address = PRESSURE_SENSOR_ADDRESS; // default I2C address for MS5837

bmi2_sens_config config; // configuration struct for BMI270

void imu_init() {
    Wire.begin();
    while(imu.beginI2C(imu_address, Wire) != BMI2_OK) {
        delay(1000);
    }

    // configuring accelerometer and gyroscope
    config.type = BMI2_ACCEL;
    imu.getConfig(&config);
    config.cfg.acc.range = BMI2_ACC_RANGE_2G;
    config.cfg.acc.odr = BMI2_ACC_ODR_100HZ;
    imu.setConfig(config);

    config.type = BMI2_GYRO;
    imu.getConfig(&config);        
    config.cfg.gyr.range = BMI2_GYR_RANGE_500;
    config.cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    imu.setConfig(config);

    Serial.println("IMU initialized.");
}

void pressure_init() {
    Wire.begin();
    while(!pressureSensor.init(Wire)) {
        delay(1000);
    }
    pressureSensor.setModel(MS5837::MS5837_02BA);
    pressureSensor.setFluidDensity(997); // kg/m^3 (freshwater: 997, saltwater: 1029)
    Serial.println("Pressure sensor initialized.");
}



