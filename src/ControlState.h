#ifndef CONTROL_STATE_H
#define CONTROL_STATE_H


struct ControlState {
  unsigned long seq = 0;
  int throttle = 0;    
  int yaw = 500;         
  int pitch = 500;
  int roll = 500;
  bool armed = false;          
  bool emergencyStop = false;
  bool linkConnected = false;
  unsigned long lastValidPacketMillis = 0;
};

#endif