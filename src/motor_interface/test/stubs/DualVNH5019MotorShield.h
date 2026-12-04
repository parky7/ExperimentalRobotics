#pragma once

class DualVNH5019MotorShield {
public:
  void init() {}
  void setM1Speed(int speed) { m1 = speed; }
  void setM2Speed(int speed) { m2 = speed; }
  int m1 = 0;
  int m2 = 0;
};
