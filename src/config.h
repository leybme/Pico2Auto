#pragma once
#include <Arduino.h>

// Servo signal pins  (one PWM pin per servo)
#define S1_PIN  21
#define S2_PIN  20
#define S3_PIN  19

// Task-system limits
#define MAX_TASKS    16
#define MAX_STEPS    32
#define NAME_LEN     20
#define NUM_SERVOS    3

// Sentinel: "no return move" for STEP_MOVE back_deg
#define NO_BACK (-9999.0f)
