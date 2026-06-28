#pragma once
#include "config.h"

// ── Step types ─────────────────────────────────────────────────────────────
enum StepType : uint8_t {
  STEP_MOVE,      // move stepper to a degree, optionally back
  STEP_DIGITAL,   // set any GPIO HIGH / LOW
  STEP_DELAY,     // wait N milliseconds
  STEP_LOOP,      // repeat inner steps N times
  STEP_ENDLOOP,
  STEP_PAR,       // begin parallel block
  STEP_ENDPAR,    // end parallel block (waits for all moves to finish)
};

// ── Single step ─────────────────────────────────────────────────────────────
struct AutoStep {
  StepType type;

  // STEP_MOVE
  uint8_t sid;        // stepper index 1-3
  float   toDeg;
  float   backDeg;    // NO_BACK  → skip return move
  float   rpm;

  // STEP_DIGITAL
  uint8_t pin;
  uint8_t pinVal;     // 0 = LOW, 1 = HIGH

  // STEP_DELAY
  uint32_t delayMs;

  // STEP_LOOP
  uint8_t loopN;
};

// ── Named task (up to MAX_STEPS steps) ─────────────────────────────────────
struct AutoTask {
  char     name[NAME_LEN];
  AutoStep steps[MAX_STEPS];
  uint8_t  nSteps;
  bool     active;
};

// ── Public state ─────────────────────────────────────────────────────────────
extern AutoTask       taskReg[MAX_TASKS];
extern volatile bool  gStop;       // set true to abort current run

// ── API ───────────────────────────────────────────────────────────────────────
void      autoInit();
int       autoNew (const char* name);        // >=0 slot, -1 full, -2 duplicate
bool      autoDel (const char* name);
bool      autoClr (const char* name);
bool      autoAdd (const char* name, const AutoStep& s);
AutoTask* autoFind(const char* name);
void      autoRun (const char* name);
void      autoStop();
bool      autoRunning();
void      autoSave();
void      autoLoad();
