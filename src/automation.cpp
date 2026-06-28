#include "automation.h"
#include "stepper.h"
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <LittleFS.h>
#include <string.h>

AutoTask      taskReg[MAX_TASKS];
volatile bool gStop    = false;
static volatile bool  gRunning     = false;
static const char*    gCurrentTask = nullptr;

// ── Registry helpers ──────────────────────────────────────────────────────────

static void upperCase(char* s) {
  for (; *s; s++) *s = (char)toupper((unsigned char)*s);
}

void autoInit() {
  memset(taskReg, 0, sizeof(taskReg));
}

AutoTask* autoFind(const char* name) {
  char key[NAME_LEN];
  strncpy(key, name, NAME_LEN - 1); key[NAME_LEN - 1] = '\0';
  upperCase(key);
  for (auto& t : taskReg)
    if (t.active && strcmp(t.name, key) == 0) return &t;
  return nullptr;
}

int autoNew(const char* name) {
  if (autoFind(name)) return -2;
  for (int i = 0; i < MAX_TASKS; i++) {
    if (!taskReg[i].active) {
      strncpy(taskReg[i].name, name, NAME_LEN - 1);
      taskReg[i].name[NAME_LEN - 1] = '\0';
      upperCase(taskReg[i].name);   // always store uppercase
      taskReg[i].nSteps = 0;
      taskReg[i].active = true;
      return i;
    }
  }
  return -1;
}

bool autoDel(const char* name) {
  AutoTask* t = autoFind(name);
  if (!t) return false;
  memset(t, 0, sizeof(*t));
  return true;
}

bool autoClr(const char* name) {
  AutoTask* t = autoFind(name);
  if (!t) return false;
  t->nSteps = 0;
  return true;
}

bool autoRename(const char* oldName, const char* newName) {
  if (autoFind(newName)) return false;  // new name already taken
  AutoTask* t = autoFind(oldName);
  if (!t) return false;
  strncpy(t->name, newName, NAME_LEN - 1);
  t->name[NAME_LEN - 1] = '\0';
  upperCase(t->name);
  return true;
}

bool autoCopy(const char* src, const char* dst) {
  AutoTask* s = autoFind(src);
  if (!s) return false;
  int slot = autoNew(dst);
  if (slot < 0) return false;
  AutoTask* d = &taskReg[slot];
  d->nSteps = s->nSteps;
  memcpy(d->steps, s->steps, sizeof(AutoStep) * s->nSteps);
  return true;
}

bool autoRemStep(const char* name, int idx) {
  AutoTask* t = autoFind(name);
  if (!t || idx < 0 || idx >= t->nSteps) return false;
  for (int i = idx; i < t->nSteps - 1; i++)
    t->steps[i] = t->steps[i + 1];
  memset(&t->steps[t->nSteps - 1], 0, sizeof(AutoStep));
  t->nSteps--;
  return true;
}

bool autoAdd(const char* name, const AutoStep& s) {
  AutoTask* t = autoFind(name);
  if (!t || t->nSteps >= MAX_STEPS) return false;
  t->steps[t->nSteps++] = s;
  return true;
}

bool        autoRunning()    { return gRunning; }
void        autoStop()       { gStop = true; }
const char* autoCurrentTask(){ return gRunning ? gCurrentTask : nullptr; }

// ── Parallel execution ────────────────────────────────────────────────────────

struct PMove {
  uint8_t           sid;
  float             to, back, rpm;
  uint8_t           loopN;   // 0=once, 1-254=N times, 255=infinite
  SemaphoreHandle_t done;
};

static void vParMove(void* arg) {
  auto* m   = static_cast<PMove*>(arg);
  bool    inf  = (m->loopN == 255);
  uint8_t reps = (!inf && m->loopN > 0) ? m->loopN : 1;
  uint8_t r = 0;
  do {
    if (!gStop) servos[m->sid - 1].moveToDeg(m->to,   m->rpm);
    if (!gStop && m->back > -9000.0f)
      servos[m->sid - 1].moveToDeg(m->back, m->rpm);
    r++;
  } while (!gStop && (inf || r < reps));
  xSemaphoreGive(m->done);
  vTaskDelete(nullptr);
}

// Runs all STEP_MOVE steps found between indices [s, e) in parallel.
static void runParBlock(AutoTask* t, int s, int e) {
  PMove moves[4];
  int   n = 0;

  for (int i = s; i < e && n < 4; i++) {
    if (t->steps[i].type != STEP_MOVE) continue;
    if (t->steps[i].sid < 1 || t->steps[i].sid > NUM_SERVOS) continue;
    moves[n].sid   = t->steps[i].sid;
    moves[n].to    = t->steps[i].toDeg;
    moves[n].back  = t->steps[i].backDeg;
    moves[n].rpm   = t->steps[i].rpm;
    moves[n].loopN = t->steps[i].loopN;
    moves[n].done  = nullptr;
    n++;
  }
  if (n == 0) return;

  // Log all parallel moves before launching them.
  for (int i = 0; i < n; i++) {
    String info = "  [PAR] S" + String(moves[i].sid) +
                  " TO " + String(moves[i].to, 1) + "deg";
    if (moves[i].back > -9000.0f) info += " BACK " + String(moves[i].back, 1) + "deg";
    info += " @" + String(moves[i].rpm, 1) + "deg/s";
    if      (moves[i].loopN == 255) info += " [INF]";
    else if (moves[i].loopN  >  0)  info += " [RPT:" + String(moves[i].loopN) + "]";
    Serial.println(info);
  }

  // Spawn sub-tasks for moves 1..n-1 (move 0 runs in-place below).
  for (int i = 1; i < n; i++) {
    moves[i].done = xSemaphoreCreateBinary();
    // Priority 3 > automation task (2) so SMP scheduler puts it on the idle core.
    xTaskCreate(vParMove, "pmv", 512, &moves[i], 3, nullptr);
  }

  // Execute first move in this task context (same loop logic as vParMove).
  {
    bool    inf  = (moves[0].loopN == 255);
    uint8_t reps = (!inf && moves[0].loopN > 0) ? moves[0].loopN : 1;
    uint8_t r = 0;
    do {
      if (!gStop) servos[moves[0].sid - 1].moveToDeg(moves[0].to,   moves[0].rpm);
      if (!gStop && moves[0].back > -9000.0f)
        servos[moves[0].sid - 1].moveToDeg(moves[0].back, moves[0].rpm);
      r++;
    } while (!gStop && (inf || r < reps));
  }

  // Wait for all spawned tasks.
  for (int i = 1; i < n; i++) {
    xSemaphoreTake(moves[i].done, portMAX_DELAY);
    vSemaphoreDelete(moves[i].done);
  }
}

// ── Step description helper ───────────────────────────────────────────────────

static String stepDesc(const AutoStep& s) {
  String d;
  switch (s.type) {
    case STEP_MOVE:
      d = "MOVE S" + String(s.sid) + " TO " + String(s.toDeg, 1) + "deg";
      if (s.backDeg > -9000.0f) d += " BACK " + String(s.backDeg, 1) + "deg";
      d += " @" + String(s.rpm, 1) + "deg/s";
      if      (s.loopN == 255) d += " [INF]";
      else if (s.loopN  >  0)  d += " [RPT:" + String(s.loopN) + "]";
      break;
    case STEP_DIGITAL:
      d = "DIG pin" + String(s.pin) + "=" + String(s.pinVal);
      break;
    case STEP_DELAY:
      d = "DELAY " + String(s.delayMs) + "ms";
      break;
    case STEP_LOOP:    d = "LOOP x"   + String(s.loopN); break;
    case STEP_ENDLOOP: d = "ENDLOOP";  break;
    case STEP_PAR:     d = "PAR";      break;
    case STEP_ENDPAR:  d = "ENDPAR";   break;
    case STEP_CALL:    d = "CALL "    + String(s.msg);  break;
    case STEP_ECHO:    d = "ECHO \""  + String(s.msg) + "\""; break;
    default:           d = "?";        break;
  }
  return d;
}

// ── Step execution engine ─────────────────────────────────────────────────────

static void execFrom(AutoTask* t, int from, int end) {
  int loopStart[8], loopLeft[8], ltop = 0;
  int i = from;

  while (i < end && !gStop) {
    AutoStep& s = t->steps[i];

    // Print every step as it starts (suppress ENDPAR/ENDLOOP — they're internal)
    if (s.type != STEP_ENDPAR && s.type != STEP_ENDLOOP) {
      Serial.println("[STEP " + String(i) + "] " + stepDesc(s));
    }

    switch (s.type) {

      case STEP_MOVE:
        if (s.sid >= 1 && s.sid <= NUM_SERVOS) {
          bool    inf  = (s.loopN == 255);
          uint8_t reps = (!inf && s.loopN > 0) ? s.loopN : 1;
          uint8_t r = 0;
          do {
            if (inf || reps > 1)
              Serial.println("  [iter " + String(r + 1) +
                             (inf ? "/INF]" : "/" + String(reps) + "]"));
            servos[s.sid - 1].moveToDeg(s.toDeg, s.rpm);
            if (!gStop && s.backDeg > -9000.0f)
              servos[s.sid - 1].moveToDeg(s.backDeg, s.rpm);
            r++;
          } while (!gStop && (inf || r < reps));
        }
        i++; break;

      case STEP_DIGITAL:
        pinMode(s.pin, OUTPUT);
        digitalWrite(s.pin, s.pinVal ? HIGH : LOW);
        i++; break;

      case STEP_DELAY:
        vTaskDelay(pdMS_TO_TICKS(s.delayMs));
        i++; break;

      case STEP_LOOP:
        if (ltop < 8) {
          loopStart[ltop] = i;
          loopLeft[ltop]  = s.loopN;
          ltop++;
        }
        i++; break;

      case STEP_ENDLOOP:
        if (ltop > 0) {
          if (--loopLeft[ltop - 1] > 0) {
            int done = loopStart[ltop-1]; // LOOP step index
            int total = t->steps[done].loopN;
            int left  = loopLeft[ltop-1];
            Serial.println("  [loop " + String(total - left + 1) +
                           "/" + String(total) + "]");
            i = loopStart[ltop - 1] + 1;
          } else { ltop--; i++; }
        } else i++;
        break;

      case STEP_PAR: {
        // Find matching ENDPAR (handles nesting).
        int depth = 1, j = i + 1;
        while (j < end && depth > 0) {
          if (t->steps[j].type == STEP_PAR)    depth++;
          if (t->steps[j].type == STEP_ENDPAR) depth--;
          if (depth > 0) j++;
        }
        runParBlock(t, i + 1, j);
        Serial.println("[STEP " + String(j) + "] ENDPAR (joined)");
        i = j + 1; break;
      }

      case STEP_ENDPAR:
        i++; break;   // normally consumed by STEP_PAR handler

      case STEP_CALL: {
        AutoTask* sub = autoFind(s.msg);
        if (sub && sub->nSteps > 0) {
          execFrom(sub, 0, sub->nSteps);
        } else {
          Serial.println("[ERR] CALL: task not found: " + String(s.msg));
        }
        i++; break;
      }

      case STEP_ECHO:
        Serial.println("[ECHO] " + String(s.msg));
        i++; break;
    }
  }
}

// ── RTOS wrapper ──────────────────────────────────────────────────────────────

static void vAutoTask(void* arg) {
  auto* t = static_cast<AutoTask*>(arg);
  gCurrentTask = t->name;
  Serial.println(String("[START] ") + t->name +
                 " (" + String(t->nSteps) + " steps)");
  execFrom(t, 0, t->nSteps);
  gRunning     = false;
  gCurrentTask = nullptr;
  Serial.println(String(gStop ? "[ABORT] " : "[DONE] ") + t->name);
  vTaskDelete(nullptr);
}

void autoRun(const char* name) {
  if (gRunning) { Serial.println("[BUSY] STOP first"); return; }
  AutoTask* t = autoFind(name);
  if (!t)             { Serial.println("[ERR] Not found");    return; }
  if (t->nSteps == 0) { Serial.println("[ERR] No steps");     return; }
  gStop    = false;
  gRunning = true;
  xTaskCreate(vAutoTask, "auto", 2048, t, 2, nullptr);
}

// ── Flash save / load (LittleFS) ──────────────────────────────────────────────

#define FS_FILE "/tasks.bin"

void autoSave() {
  if (!LittleFS.begin()) { Serial.println("[ERR] FS mount failed"); return; }
  File f = LittleFS.open(FS_FILE, "w");
  if (!f) { Serial.println("[ERR] Cannot write"); LittleFS.end(); return; }
  f.write(reinterpret_cast<const uint8_t*>(taskReg), sizeof(taskReg));
  f.close();
  LittleFS.end();
  Serial.println("[OK] Saved " + String(sizeof(taskReg)) + " B to flash");
}

void autoLoad() {
  if (!LittleFS.begin()) { Serial.println("[ERR] FS mount failed"); return; }
  if (!LittleFS.exists(FS_FILE)) {
    Serial.println("[INFO] No saved tasks found");
    LittleFS.end(); return;
  }
  File f = LittleFS.open(FS_FILE, "r");
  if (!f) { Serial.println("[ERR] Cannot read"); LittleFS.end(); return; }
  f.read(reinterpret_cast<uint8_t*>(taskReg), sizeof(taskReg));
  f.close();
  LittleFS.end();
  int n = 0;
  for (auto& t : taskReg) if (t.active) n++;
  Serial.println("[OK] Loaded " + String(n) + " task(s) from flash");
}
