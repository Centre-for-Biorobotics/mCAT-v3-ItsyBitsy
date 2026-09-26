#include "flipper_motion.h"
#define PID_P 1.0
#define PID_I 0.0
#define PID_D 0.0
#define MAX_SPEED 0

const uint8_t SERVO_IDS[] = {1, 2, 3, 4};
Uart Serial2(&sercom1, 10, 11, SERCOM_RX_PAD_2, UART_TX_PAD_0);

void SERCOM1_Handler() {
  Serial2.IrqHandler();
}

void FlipperMotion::stop() {
    for (uint8_t i = 0; i < NUM_OF_MOTORS; i++) {
        uint8_t id = SERVO_IDS[i];

         servo.writeWord(id, STS3032::REG_GOAL_SPEED_L, 0);
         uint16_t currentPos = 0;
         servo.readPosition(id, currentPos);
         servo.setPosition(id, currentPos);
         servo.torqueOn(id);
    }
}

void FlipperMotion::initialize(byte motor_num) {

    // Turn on 6V motor power
    pinMode(7, OUTPUT);
    digitalWrite(7, HIGH);

    frequency = 0;
    zero_direction = 0;
    calibrated_zero = calibrated_zeros[motor_num];
    reversed = reversed_rotation[motor_num];
    reversed_sense = reversed_sensing[motor_num];
    amplitude = 0;
    phase_offset = 0;

    
    // 1. Initialize Serial2 directly at 1,000,000 Baud
    Serial2.begin(SERIAL_SPEED_MOTORS);

    // 2. Assign multiplexing after Serial2.begin()
    pinPeripheral(10, PIO_SERCOM);
    pinPeripheral(11, PIO_SERCOM);

    // 3. Attach Serial2 as Stream
    servo.begin(static_cast<Stream&>(Serial2));
    servo.setTimeout(50); 

    delay(200);

    // Force Position Mode and Enable Torque for all 4 servos
    for (uint8_t i = 0; i < NUM_OF_MOTORS; i++) {
        uint8_t id = SERVO_IDS[i];

        servo.writeByte(id, STS3032::REG_LOCK, 0); 
        delay(10);
        servo.setMode(id, STS3032::MODE_POSITION);
        delay(10);
        servo.writeByte(id, STS3032::REG_LOCK, 1); 
        delay(10);
        servo.torqueOn(id); 
        delay(10);
    }
    #ifdef SIMULATION
        servo_position = 0;
    #else
        servo_position = reversed_sense * servo_position;
        Serial.println(motor_num);
        Serial.print(": ");
        Serial.println(feedback.position_tick);
    #endif

    #ifdef CALIBRATE MOTORS
        calibrated_zero = reversed_sense * servo_position;
    #endif

}

void FlipperMotion::update() {
    #ifndef SIMULATION
    // Non-simulated operation will use the feedback.singleRead() method to get current servo_position feedback
    servo_position = reversed_sense*feedback.position_tick;
    #endif

    // The below calculates the desired position for each motor (for the shortest path to achieve it, to avoid performing unnecessary turns)

    // calculates generalized angular position based on amplitude, frequency and phase_offset
    float temp_time = fmod( millis()/1000.0 , 1.0/frequency );
    float gen_xt = (amplitude/2) * sin(2*PI*frequency*temp_time + phase_offset*RADIANS_PER_TICK);

    // calculates the individual motor's desired_position given gen_xt, zero_direction and calibrated_zeros,
    // using the reversed_rotation matrix to correctly orient all motors
    int desired_position = reversed*(zero_direction + gen_xt) - calibrated_zero;

    desired_position %= 1024; // to avoid extra turns of the actuator

    // calculate shortest_path as the shortest distance between desired_position and servo_position.
    int shortest_path = (desired_position - servo_position) % 1024;

    // shortest path is always in the -512...511 range. ensures correct direction of rotation
    // avoid multiple turns of the motor
    while (shortest_path > 511)
        shortest_path -= 1024;
    while (shortest_path < -512)
        shortest_path += 1024;

    #ifdef SIMULATION
        servo_position = desired_position;  // current servo position feedback is set equal to desired position
    #else
        move(shortest_path);                // this moves the motors
    #endif
}

void FlipperMotion::move(int movement) {
    for (uint8_t i = 0; i < NUM_OF_MOTORS; i++) {
        uint8_t id = SERVO_IDS[i];
        movement = min(movement, MAX_SERVO_SPEED);
        movement = max(movement, -MAX_SERVO_SPEED);
        servo.setPositionSpeed(id, movement, 750); //?????
    }
}