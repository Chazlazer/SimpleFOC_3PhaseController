#ifndef USER_CONFIGS_H
#define USER_CONFIGS_H

#include "SimpleFOC.h"

struct MotorConfig {
  float GR;          // Gear Ratio
  float KT;          // Torque Constant
  float I_BW;        // Current Bandwidth
  float I_MAX;       // Current Limit
  float P_MAX;       // Max Position Setpoint
  float P_MIN;       // Min Position Setpoint
  float V_MAX;       // Max Velocity Setpoint
  float V_MIN;       // Min Velocity Setpoint
  float KP_MAX;      // Max Proportional Gain
  float KP_MIN;      // Min Proportional Gain
  float KD_MAX;      // Max Damping Gain
  float KD_MIN;      // Min Damping Gain
  float I_FW_MAX;    // FW Current Limit
  float I_MAX_CONT;  // Continuous Current
  float I_CAL;       // Calibration Current
  float R_PHASE;     // Phase to Phase Resistance
  float TEMP_MAX;    // Temperature Safety Limit
  float PPAIRS;      // Number of motor Pole - Pairs
  float THETA_MIN;   // Minimum position Setpoint
  float THETA_MAX;   // Maxiumum position Setpoint
  int CAN_ID;        // CAN ID
  int CAN_MASTER;    // CAN TX ID
  int CAN_TIMEOUT;   // CAN Timeout
  int MZERO;         // Zero Offset
  bool CAN_RES;
  bool CAN_ENABLE;
  MotionControlType MOTOR_MODE; // 
  Direction sensor_direction; // Optional: motor sensor direction (0=UNKNOWN,1=CCW,2=CW)
};

#endif // USER_CONFIGS_H