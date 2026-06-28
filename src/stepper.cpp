#include "stepper.h"
#include <FreeRTOS.h>
#include <task.h>

ServoMotor servos[NUM_SERVOS];

extern volatile bool gStop;

void ServoMotor::begin(int pin, int minUs, int maxUs) {
  _pin    = pin;
  _minUs  = minUs;
  _maxUs  = maxUs;
  _posDeg = 0.0f;
  _servo.attach(pin, minUs, maxUs);
  _servo.write(0);
}

void ServoMotor::snap(float deg) {
  deg = constrain(deg, 0.0f, 180.0f);
  _servo.write((int)deg);   // always sends pulse regardless of current position
  _posDeg = deg;
}

void ServoMotor::moveToDeg(float targetDeg, float speed_dps) {
  targetDeg = constrain(targetDeg, 0.0f, 180.0f);
  float delta = targetDeg - _posDeg;
  if (fabsf(delta) < 0.5f) return;

  float dir      = (delta > 0.0f) ? 1.0f : -1.0f;
  float stepSize = 1.0f;                           // 1° per tick
  int   stepMs   = (int)(1000.0f / fabsf(speed_dps));  // ms per degree
  if (stepMs < 1) stepMs = 1;

  float pos = _posDeg;
  while (!gStop) {
    pos += dir * stepSize;
    if ((dir > 0.0f && pos >= targetDeg) || (dir < 0.0f && pos <= targetDeg)) {
      pos = targetDeg;
      _servo.write((int)pos);
      break;
    }
    _servo.write((int)pos);
    vTaskDelay(pdMS_TO_TICKS(stepMs));
  }
  _posDeg = pos;
}
