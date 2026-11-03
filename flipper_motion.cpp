#include "flipper_motion.h"
#define PID_P 1.0
#define PID_I 0.0
#define PID_D 0.0
#define SERVO_SPEED   4000   // ticks/s, must exceed the sine's peak velocity (~2660 at 1 rad, 1.3 Hz)
#define SERVO_MIN     0
#define SERVO_MAX     4095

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

void FlipperMotion::initialize(byte motorNum) {

    // Turn on 6V motor power
    pinMode(7, OUTPUT);
    digitalWrite(7, HIGH);

    frequency = 0;
    zeroDirection = 0;
    calibratedZero = calibrated_zeros[motorNum];
    reversed = reversed_rotation[motorNum];
    reversedSense = reversed_sensing[motorNum];
    amplitude = 0;
    phaseOffset = 0;

    
    // 1. Initialize Serial2 directly at 1,000,000 Baud
    Serial2.begin(SERIAL_SPEED_MOTORS);

    // 2. Assign multiplexing after Serial2.begin()
    pinPeripheral(10, PIO_SERCOM);
    pinPeripheral(11, PIO_SERCOM);

    // 3. Attach Serial2 as Stream
    servo.begin(static_cast<Stream&>(Serial2));
    //servo.setTimeout(50); 

    delay(200);

    // Force Position Mode and Enable Torque for servos

    servo.writeByte(SERVO_IDS[motorNum], STS3032::REG_LOCK, 0); 
    delay(10);
    servo.setMode(SERVO_IDS[motorNum], STS3032::MODE_POSITION);
    delay(10);
    servo.writeByte(SERVO_IDS[motorNum], STS3032::REG_LOCK, 1); 
    delay(10);
    servo.torqueOn(SERVO_IDS[motorNum]); 
    delay(10);
    
    #ifdef SIMULATION
        servo_position = 0;
    #else
        
        servoPosition = reversedSense * servo.readPosition(SERVO_IDS[motorNum]);
        Serial.println();
        Serial.print(": ");
        Serial.println(feedback.position_tick);
    #endif

    #ifdef CALIBRATE MOTORS
        calibrated_zero = reversed_sense * servo_position;
    #endif

}

void FlipperMotion::update(byte motorNum) {
    // per-motor state, so flipper_motion.h doesn't need to change
    static float    phase[NUM_OF_MOTORS] = {0};
    static uint32_t lastMs[NUM_OF_MOTORS] = {0};

    uint32_t now = millis();
    if (lastMs[motorNum] == 0) lastMs[motorNum] = now;
    float dt = (now - lastMs[motorNum]) / 1000.0f;
    lastMs[motorNum] = now;

    // phase accumulator: continuous even if frequency changes
    phase[motorNum] = fmodf(phase[motorNum] + 2.0f * PI * frequency * dt, 2.0f * PI);

    float gen_xt = (amplitude / 2.0f) * sinf(phase[motorNum] + phaseOffset * RADIANS_PER_TICK);

    // same formula as before, but with NO modulo on the oscillating part
    float center = reversed * zeroDirection - calibratedZero;

    // put only the CENTER into 0..4095 (whole revolutions only), then add the sweep on top
    center = fmodf(center, 4096.0f);
    if (center < 0) center += 4096.0f;

    int target = (int)(center + reversed * gen_xt);

    // clamp instead of wrapping: the servo never takes the long way round
    target = constrain(target, SERVO_MIN, SERVO_MAX);

    #ifdef SIMULATION
        servoPosition = target;
    #else
        move(target, motorNum);
    #endif
}

void FlipperMotion::move(int target, byte motorNum) {
    servo.setPositionSpeed(SERVO_IDS[motorNum], target, 0, 254);
}