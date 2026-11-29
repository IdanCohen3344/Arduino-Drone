#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ================= Motors / ESC =================
constexpr uint8_t ESC_PINS[4]       = {2, 3, 4, 5};
constexpr bool    MOTOR_ENABLED[4]  = {true, true, true, true};

constexpr int PULSE_STOP     = 1000; 
constexpr int PULSE_IDLE     = 1100;  
constexpr int PULSE_HARD_CAP = 1800;  // test limit - raise it (e.g. 1800) only when you are ready to fly

static_assert(PULSE_IDLE <= PULSE_HARD_CAP, "PULSE_IDLE above hard cap");

constexpr unsigned long ESC_ARM_TIME_MS = 3000;  

// ================= Control scaling (app: 0..1000) =================
constexpr int   APP_CENTER           = 500;
constexpr float RATE_SCALE           = 0.15f;  // stick -> deg/s  (rate mode, and yaw in angle mode)
constexpr int   THROTTLE_CUTOFF      = 50;     
constexpr int   THROTTLE_INPUT_LIMIT = 1800;  

// ================= Flight mode =================
// true : ANGLE mode (self-levelling). Roll/pitch sticks command a tilt angle,
//        an outer P loop turns the angle error into a desired rate, the rate PID does the rest.
// false: RATE (acro) mode. Sticks command rotation rate directly.
constexpr bool  USE_ANGLE_MODE   = true;
constexpr float ANGLE_MAX_DEG    = 30.0f;                              // tilt at full stick
constexpr float ANGLE_SCALE      = ANGLE_MAX_DEG / (float)APP_CENTER;  // stick units -> degrees
constexpr float P_ANGLE_ROLL     = 2.0f;                               // (deg/s) per degree of error
constexpr float P_ANGLE_PITCH    = P_ANGLE_ROLL;
constexpr float ANGLE_RATE_LIMIT = 150.0f;                             // max deg/s requested by the angle loop
constexpr float TILT_CUTOFF_DEG  = 75.0f;                              // beyond this in angle mode -> disarm (crash / flip)
constexpr uint32_t NET_PERIOD_US = 100000;   // network service at 10 Hz

// ================= Loop =================
constexpr uint32_t LOOP_TIME_US     = 4000;   // 250Hz control loop
constexpr bool     TELEMETRY_ENABLED = false; // disable if the WiFi transmit path stalls the control loop

// ================= PID (rate mode) =================
constexpr float PID_LIMIT = 100.0f;
constexpr int   I_ACTIVE_THROTTLE = 450; 

constexpr float P_RATE_ROLL = 0.6f;
constexpr float I_RATE_ROLL = 3.5f;
constexpr float D_RATE_ROLL = 0.03f;

constexpr float P_RATE_PITCH = P_RATE_ROLL;
constexpr float I_RATE_PITCH = I_RATE_ROLL;
constexpr float D_RATE_PITCH = D_RATE_ROLL;

constexpr float P_RATE_YAW = 2.0f;
constexpr float I_RATE_YAW = 12.0f;
constexpr float D_RATE_YAW = 0.0f;

// ================= IMU (MPU6050) =================
constexpr uint8_t MPU_ADDR = 0x68;
constexpr int     CALIBRATION_SAMPLES = 2000;
constexpr int     IMU_MAX_FAILS = 5;  
constexpr uint8_t IMU_DLPF_CFG = 0x05;               // 0x05 = ~10Hz low-pass (gyro + accel)
constexpr float   IMU_CAL_MAX_RANGE_DPS = 10.0f;     // gyro moved more than this during calibration -> retry
constexpr int     IMU_CAL_ATTEMPTS = 3;

// ================= Kalman filter (roll / pitch angle) =================
constexpr float KALMAN_GYRO_STD_DPS     = 4.0f;  // gyro noise (process noise). Higher = trust accel more
constexpr float KALMAN_ACC_STD_DEG      = 3.0f;  // accel angle noise (measurement noise). Higher = trust gyro more
constexpr float KALMAN_INIT_UNCERTAINTY = 1.0f;  // deg^2, start value (angle is initialised from the accel)

// Accel readings are ignored when |a| is far from 1g (hard acceleration / vibration)
constexpr float ACC_VALID_MIN_G = 0.7f;
constexpr float ACC_VALID_MAX_G = 1.3f;

// Level trim (replaces accel calibration): put the drone on a flat surface, read the angle
// from the serial monitor (DEBUG_PRINT_ANGLES) and enter that value here.
constexpr float ANGLE_TRIM_ROLL_DEG  = 0.8f;
constexpr float ANGLE_TRIM_PITCH_DEG = 2.8f;

// ================= Motor mixer =================
constexpr int8_t MIX[4][3] = {
  //  roll  pitch  yaw
  {   -1,    -1,    -1 },   // M1
  {   -1,    +1,    +1 },   // M2
  {   +1,    -1,    +1 },   // M3
  {   +1,    +1,    -1 },   // M4
};

// ================= ESC calibration =================
// Set ESC_CALIBRATION_MODE to 1, REMOVE PROPS, upload, follow the serial instructions.
// Set it back to 0 afterwards.
#define ESC_CALIBRATION_MODE 0
constexpr int ESC_CAL_HIGH_US = 2000;
constexpr int ESC_CAL_LOW_US  = 1000;
constexpr unsigned long ESC_CAL_START_DELAY_MS = 8000;   
constexpr unsigned long ESC_CAL_HIGH_TIME_MS   = 12000;  
constexpr unsigned long ESC_CAL_LOW_TIME_MS    = 8000;   

// ================= Debug (serial, 10Hz) - set all to 0 for flight =================
#define DEBUG_PRINT_ANGLES 0   // Kalman angle + accel-only angle (Serial Plotter friendly)
#define DEBUG_PRINT_RATES  0   // gyro rates
#define DEBUG_PRINT_MOTORS 1   // the 4 ESC pulses
#define DEBUG_PRINT_TIMING 0   // longest loop time per second (shows if WiFi stalls the loop)

#endif
