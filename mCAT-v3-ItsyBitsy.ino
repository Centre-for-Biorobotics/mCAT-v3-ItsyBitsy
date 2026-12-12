#include <Arduino.h>
#include "timer_init.h"
#include "config.h"
#include "flipper_motion.h"
#include "locomotion_control.h"
#include "imu_pressure.h"
#include "spi_com.h"
#include <Wire.h>

FlipperMotion motor[NUM_OF_MOTORS];

volatile bool ledState = LOW;
volatile bool wait = 0;
int mainLoopCounter = 0;
volatile byte commsOkFlag = 10; // for stopping motors' motion when serial communication with ROS2 has stopped

int8_t desX = 0;
int8_t desZ = 0;
int8_t desYaw = 0;

int8_t depthCm = 0;

float motorAmp[4];
float motorZd[4];

#define OUT_BUFFER_LENGTH 28  
byte data_out_buffer[OUT_BUFFER_LENGTH];

void packageOutBuffer() {
  int idx = 0;

  pressureData pressure = getPressureData();
  // pressure data
  memcpy(&data_out_buffer[idx], &pressure.pressure, 4); idx += 4;

  imuData imu = getImuData();

  memcpy(&data_out_buffer[idx], &imu.accelX, 4); idx += 4;
  memcpy(&data_out_buffer[idx], &imu.accelY, 4); idx += 4;
  memcpy(&data_out_buffer[idx], &imu.accelZ, 4); idx += 4;

  // Gyroscope data
  memcpy(&data_out_buffer[idx], &imu.gyroX, 4); idx += 4;
  memcpy(&data_out_buffer[idx], &imu.gyroY, 4); idx += 4;
  memcpy(&data_out_buffer[idx], &imu.gyroZ, 4); idx += 4;

}

void sendDataToROS() {
    
  packageOutBuffer();
  //Serial.print("sync"); // 4-byte sync header
  Serial.write(data_out_buffer, OUT_BUFFER_LENGTH); // binary data
  //Serial.println("cnys"); // 4-byte sync tail (optional but useful for delimiting packets)
}

void initMotorValues() {
    // give kinematic values to the motors. Will work with simulation and real robot.
    for (int motorNum = 0; motorNum < NUM_OF_MOTORS; motorNum++) {
        // fill out kinematic parameter values in 'motor' object for each fin
        motor[motorNum].frequency = 1.0; 
        motor[motorNum].zeroDirection = 2 * 1.57 / RADIANS_PER_TICK;
        motor[motorNum].amplitude = 1.0 / RADIANS_PER_TICK;
        motor[motorNum].phaseOffset = 0;
    }
}

void updateFlippers() {
    static const float PhaseOffsets[NUM_OF_MOTORS] = {M_PI, 0.0, 0.0, M_PI};

    for (int motorNum = 0; motorNum < NUM_OF_MOTORS; motorNum++) {

        motor[motorNum].frequency = 1.3;
        motor[motorNum].phaseOffset = PhaseOffsets[motorNum] / RADIANS_PER_TICK;

        // load values sent from ROS
        motor[motorNum].amplitude = motorAmp[motorNum] / RADIANS_PER_TICK;
        motor[motorNum].zeroDirection = motorZd[motorNum] / RADIANS_PER_TICK;
    }

    for (int motorNum = 0; motorNum < NUM_OF_MOTORS; motorNum++) {
        motor[motorNum].update(motorNum);
    }
}

void motorsInit() {
    for (int motorNum = 0; motorNum < NUM_OF_MOTORS; motorNum++) {
        motor[motorNum].initialize(motorNum);
    }
}

void stopFlippers() {
    // if no incomming packets from ros (or no valid ones), stop motors oscillation
    for (int motorNum = 0; motorNum < NUM_OF_MOTORS; motorNum++) {
        // fill out kinematic parameter values in 'motor' object for each fin
        motorAmp[motorNum] = 0.0;
        motorZd[motorNum] = 0.0;
    }
}

int batteryLevel = 700; // start with full battery
int numLowBatWarnings = 0;
bool batteryLow = false;

void checkBattery() {
    batteryLevel = analogRead(BATTERY);
    // batterylevel = int(float(batterylevel) * 0.975 + float(analogRead(BATTERY)) * 0.025);
    if (batteryLevel < LOW_BATTERY_LEVEL) {
        numLowBatWarnings ++;
    }
    else {
        numLowBatWarnings = 0;
    }
    if (numLowBatWarnings >= BATTERY_ALARM_DELAY * BATTERY_READ_FREQ) {
        batteryLow = true;
    }
}

void setup() {

    initLoopTiming();
  
    pinMode(LED_LOWBAT, OUTPUT);
    
    Serial.begin(SERIAL_SPEED_USB);

    Serial.println("Initializing motors..");
    motorsInit();
    Serial.println("Motors ready");
    // initMotorValues();

    Serial.println("Starting SPI communication..");
    SPI_Slave_Setup();
    Serial.println("SPI initialized");

    Serial.println("Initializing IMU..");
    imuInit();
    Serial.println("IMU initialized");
    
    Serial.println("Initializing pressure sensor..");
    pressureInit();
    Serial.println("Pressure sensor initialized");
    

}

void loop() {
    
    wait = 1;
    
    mainLoopCounter++;

    commsOkFlag -= 1;
    if (commsOkFlag == 0) {
        stopFlippers();
    }

    if (mainLoopCounter % (MAIN_LOOP_FREQ / MOTOR_LOOP_FREQ) == 0) {
        // these will run every 10 times the main_loop_counter gets updated, ie every 100msec
        // navigate(des_x, des_z, des_yaw);
        // navigate();
        updateFlippers();
    }

    if (mainLoopCounter % (MAIN_LOOP_FREQ / BATTERY_READ_FREQ) == 0) {
        checkBattery();
    }

    /*if (mainLoopCounter % (MAIN_LOOP_FREQ / PRESSURE_READ_FREQ) == 0) {
        pressureData currentPressure = getPressureData();
        int staticOffset = -0.103; // static offset in meters
        int depthM = currentPressure.depth - staticOffset; // depth in meters
        // Serial.print("Depth: "); Serial.print(depthM, 3); Serial.println(" m | ");

        // convert from m to cm and clamp to [0, 127]
        if (depthM < 0) depthCm = 0;
        else if (depthM > 1.27) depthCm = 127;
        else depthCm = static_cast<int>(depthM * 100);

        float pressure = currentPressure.pressure; // in mBar
        // Serial.print("Pressure: "); Serial.print(pressure, 3); Serial.println(" mBar | ");
    }
*/
    if (mainLoopCounter % (MAIN_LOOP_FREQ / ROS_PUBLISH_FREQ) == 0) {
        sendDataToROS();
        
    }

    if ((mainLoopCounter % (MAIN_LOOP_FREQ / HEARTBEAT_FREQ)) / 10 == 0) 
        analogWrite(LED_LOWBAT, !batteryLow);
    else
        analogWrite(LED_LOWBAT, batteryLow);
    
    // if there is time left over in the after everything else is done...
    
    // it will wait here until the preallocated loop time elapses
    serialEvent();
    while (wait); 
    
    }

// serial communication

#define HEADER            "sync"
#define HEADER_LEN        4    
#define END_MARKER        '\n'

#define MOTOR_COUNT       4
#define VALUES_PER_MOTOR  2   // A and zd
#define BYTES_PER_VALUE   2   // int16

#define PAYLOAD_LEN         (MOTOR_COUNT * VALUES_PER_MOTOR * BYTES_PER_VALUE)
#define SERIAL_MSG_LENGTH   (HEADER_LEN + PAYLOAD_LEN + 1)                     // "sync" 4byte + des_pose 3*4byte + "\n" 1byte

uint8_t serial_buffer[SERIAL_MSG_LENGTH];
uint8_t buffer_index = 0;

void serialEvent() {

  while (Serial.available()) {
    uint8_t byte_in = Serial.read();

    // check for header string "sync"
    if (buffer_index < HEADER_LEN) {
      if (byte_in == HEADER[buffer_index]) {
        serial_buffer[buffer_index++] = byte_in;
      }
      else {
        buffer_index = 0;
      }
      continue;
    }

    // store the remaining bytes
    serial_buffer[buffer_index++] = byte_in;

    // read the desired pose values
    if (buffer_index == SERIAL_MSG_LENGTH) {
      // find the end marker
      if (serial_buffer[SERIAL_MSG_LENGTH - 1] == END_MARKER) {
        commsOkFlag = 150;    // reset this flag every time there's a valid message from ros

        // des_x = serial_buffer[messagestart % SERIAL_BUFFER_LENGTH];
        // des_z = serial_buffer[(messagestart + 1) % SERIAL_BUFFER_LENGTH];
        // des_yaw = serial_buffer[(messagestart + 2) % SERIAL_BUFFER_LENGTH];
        uint8_t *p = serial_buffer + HEADER_LEN;

        for (int i = 0; i < 4; i++) {
            motorAmp[i] = (int16_t)(p[0] | (p[1] << 8)) / 100.0f;
            motorZd[i] = (int16_t)(p[2] | (p[3] << 8)) / 100.0f;
            p += 4;
        }
      }
      buffer_index = 0;
    }
  }
}