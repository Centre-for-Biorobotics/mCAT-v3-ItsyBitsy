#ifndef CONFIG_H
  #define CONFIG_H
  
  // #define SIMULATION                            // uncomment for simulations, comment out for real robot
  
  #define ROBOT_NUM                 1
  
  // #define LED                       13
  // #define PLACEHOLDER               1
  #define SERIAL_SPEED_USB          115200          // baud
  #define SERIAL_SPEED_MOTORS       1000000         // baud
  #define ITSYBITSY_CLOCK_FREQ      48000000        // Hz

  // #define LEFT_BEACON 5
  // #define RIGHT_BEACON 4
  
  #define USE_IMU                             // uncomment to use the robot's IMU
  #define IMU_I2C_ADDRESS 0x68
  
  // pressure sensor settings
  #define PRESSURE_SENSOR_ADDRESS 0x76
  // #define CALIBRATE_PRESSURE
  // #define AIR_PRESSURE              100400      // Pascals
  
  // motor settings
  #define CALIBRATE_MOTORS
  #define NUM_OF_MOTORS             4

  #define MAX_SERVO_SPEED           40 
  #define MOTOR_POWER_EN            A3
  #define RADIANS_PER_TICK          0.001533980f// 2pi/4096 motor encoder conversion units

  
  const int reversed_rotation[NUM_OF_MOTORS] = {-1, -1, 1, 1};    // invert positive rotation direction for left motors (3,4)
  const int reversed_sensing[NUM_OF_MOTORS] = { -1, -1, -1, -1};

  // motors mapping:
  // FRONT_RIGHT  0
  // REAR_RIGHT   1
  // REAR_LEFT    2
  // FRONT_LEFT   3
  //const byte hbridge_i2c_addresses[NUM_OF_MOTORS] = {0x61, 0x60, 0x64, 0x63};
  //const byte feedback_chipselect_pins[NUM_OF_MOTORS] = {7, 10, 9, 8};
  const int SERVO_IDS[NUM_OF_MOTORS] = {1, 2, 3, 4};
  // battery measurement settings
  #define BATTERY A5
  #define LED_LOWBAT A3
  #define LOW_BATTERY_LEVEL         645         // e-02 Volts; 1.1V on analog pin (1024) corresponds to 10.3V on power pin
  #define BATTERY_ALARM_DELAY       20          // seconds of low voltage before alarm

  #if ROBOT_NUM == 1
    // #define DESIRED_DEPTH           105         // cm
    // #define DESIRED_DEPTH_DEADZONE  5           // cm, +-
    
    // #define PRESSURE_SLOPE 0.106145
    // #define PRESSURE_OFFSET 12492.1
    const int calibrated_zeros[NUM_OF_MOTORS] = {188, 161, 726, 356};
  #else
    #error "Robot number out of range. Check config.h"
  #endif // ROBOT_NUM == ?
  
  // // loop & sampling timings
  #define MAIN_LOOP_FREQ            100         // Hz
  #define MOTOR_LOOP_FREQ           100          // Hz
  #define ROS_PUBLISH_FREQ          50          // Hz
  #define HEARTBEAT_FREQ            1           // Hz
  #define PRESSURE_READ_FREQ        10          // Hz

  #define IMU_READ_FREQ             25          // Hz
  #define BATTERY_READ_FREQ         10          // Hz

  // #define BEACON_READ_FREQ          10          // Hz

#endif //CONFIG_H