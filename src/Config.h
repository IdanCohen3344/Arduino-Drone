#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ================= Motors / ESC =================
constexpr uint8_t ESC_PINS[4]       = {2, 3, 4, 5};
constexpr bool    MOTOR_ENABLED[4]  = {true, true, true, true};

constexpr int PULSE_STOP     = 1000; 
constexpr int PULSE_IDLE     = 1100; 
constexpr int PULSE_HARD_CAP = 1200;  

static_assert(PULSE_IDLE <= PULSE_HARD_CAP, "PULSE_IDLE above hard cap");

constexpr unsigned long ESC_ARM_TIME_MS = 3000;  

// ================= Control scaling (app: 0..1000) =================
constexpr int   APP_CENTER           = 500;
constexpr float RATE_SCALE           = 0.15f; 
constexpr int   THROTTLE_CUTOFF      = 50;     
constexpr int   THROTTLE_INPUT_LIMIT = 1800;   
// ================= Loop =================
constexpr uint32_t LOOP_TIME_US = 4000;  // 250Hz

// ================= PID (rate mode) =================
constexpr float PID_LIMIT = 400.0f;

constexpr float P_RATE_ROLL  = 0.6f;
constexpr float I_RATE_ROLL  = 3.5f;
constexpr float D_RATE_ROLL  = 0.03f;

constexpr float P_RATE_PITCH = P_RATE_ROLL;
constexpr float I_RATE_PITCH = I_RATE_ROLL;
constexpr float D_RATE_PITCH = D_RATE_ROLL;

constexpr float P_RATE_YAW   = 2.0f;
constexpr float I_RATE_YAW   = 12.0f;
constexpr float D_RATE_YAW   = 0.0f;

// ================= IMU (MPU6050) =================
constexpr uint8_t MPU_ADDR            = 0x68;
constexpr int     CALIBRATION_SAMPLES = 2000;
constexpr int     IMU_MAX_FAILS       = 5;  

// ================= Debug =================
#define DEBUG_PRINT_RATES 1 

#endif