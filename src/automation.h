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
  STEP_CALL,      // call another named task inline
  STEP_ECHO,      // print a message to serial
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

  // STEP_LOOP / STEP_MOVE repeat
  uint8_t loopN;

  // STEP_CALL (target task name) / STEP_ECHO (message text)
  char msg[NAME_LEN];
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
void        autoInit();
int         autoNew    (const char* name);       // >=0 slot, -1 full, -2 duplicate
bool        autoDel    (const char* name);
bool        autoClr    (const char* name);
bool        autoAdd    (const char* name, const AutoStep& s);
AutoTask*   autoFind   (const char* name);
bool        autoRename (const char* oldName, const char* newName);
bool        autoCopy   (const char* src,    const char* dst);
bool        autoRemStep(const char* name,   int idx);
void        autoRun    (const char* name);
void        autoStop   ();
bool        autoRunning();
const char* autoCurrentTask();               // nullptr when idle
void        autoSave();
void        autoLoad();
