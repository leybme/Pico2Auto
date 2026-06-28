#pragma once
#include "config.h"
#include <Servo.h>

class ServoMotor {
public:
  void  begin(int pin, int minUs = 544, int maxUs = 2400);
  void  moveToDeg(float targetDeg, float speed_dps = 60.0f);  // speed in deg/s
  void  setMinUs(int us) { _minUs = us; _reattach(); }  // re-attach so range takes effect
  void  setMaxUs(int us) { _maxUs = us; _reattach(); }
  void  snap(float deg);   // write angle instantly, no sweep, always sends pulse
  float getPos() const   { return _posDeg; }
  void  zeroPos()        { _posDeg = 0.0f; }

private:
  Servo  _servo;
  int    _pin   = -1;
  int    _minUs = 544;
  int    _maxUs = 2400;
  float  _posDeg = 0.0f;
  void  _reattach() { if (_pin >= 0) _servo.attach(_pin, _minUs, _maxUs); }
};

extern ServoMotor servos[NUM_SERVOS];
