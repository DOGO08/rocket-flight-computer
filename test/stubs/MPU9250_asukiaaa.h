#pragma once
#include "Arduino.h"
#include "Wire.h"
#define ACC_FULL_SCALE_16_G 3
// Sahte IMU: roket ekseni = accelY (firmware eslemesi: az = accelY)
struct MPU9250_asukiaaa {
  void setWire(TwoWire*) {}
  void beginAccel(uint8_t) {}
  uint8_t accelUpdate();
  float accelX(); float accelY(); float accelZ();
};
