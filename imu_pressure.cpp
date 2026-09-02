#include "imu_pressure.h"

BMI270 imu;
MS5837 pressureSensor;

uint8_t imuAddress = IMU_I2C_ADDRESS; // I2C address for BMI270

bmi2_sens_config config; // configuration struct for BMI270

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

void imuInit() {
    Wire.begin();
    while(imu.beginI2C(imuAddress, Wire) != BMI2_OK) {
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

    // Lowpass filter for cutting out noise, cutoff at 10.25 Hz
    // At 100Hz ODR x 0.1025 (OSR4) = 10.25Hz
    // Filtering options require performance mode
    imu.setAccelPowerMode(BMI2_PERF_OPT_MODE);
    imu.setAccelFilterBandwidth(BMI2_ACC_OSR4_AVG1);
    imu.setGyroPowerMode(BMI2_PERF_OPT_MODE, BMI2_PERF_OPT_MODE);
    imu.setGyroFilterBandwidth(BMI2_GYR_OSR4_MODE);


    Serial.println("IMU initialized.");
}

void pressureInit() {
    Wire.begin();
    while(!pressureSensor.init(Wire)) {
        delay(1000);
    }
    pressureSensor.setModel(MS5837::MS5837_02BA);
    pressureSensor.setFluidDensity(997); // kg/m^3 (freshwater: 997, saltwater: 1029)
    Serial.println("Pressure sensor initialized.");
}

imuData getImuData() {
    imu.getSensorData();

    imuData currentData;

    currentData.accelX = imu.data.accelX;
    currentData.accelY = imu.data.accelY;
    currentData.accelZ = imu.data.accelZ;

    currentData.gyroX = imu.data.gyroX;
    currentData.gyroY = imu.data.gyroY;
    currentData.gyroZ = imu.data.gyroZ;

    return currentData;
}

pressureData getPressureData() {
    pressureSensor.read();

    pressureData currentData;
    currentData.pressure = pressureSensor.pressure();
    currentData.depth = pressureSensor.depth();

    return currentData;
}




