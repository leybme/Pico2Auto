#include <Arduino.h>
#include <FreeRTOS.h>
#include <task.h>
#include "config.h"
#include "stepper.h"
#include "automation.h"

// ── Step builder helpers ──────────────────────────────────────────────────────

static AutoStep mkMove(uint8_t sid, float to, float back = NO_BACK, float rpm = 60.0f) {
  AutoStep s{}; s.type = STEP_MOVE; s.sid = sid;
  s.toDeg = to; s.backDeg = back; s.rpm = rpm; return s;
}
static AutoStep mkDig(uint8_t pin, uint8_t val) {
  AutoStep s{}; s.type = STEP_DIGITAL; s.pin = pin; s.pinVal = val; return s;
}
static AutoStep mkDelay(uint32_t ms) {
  AutoStep s{}; s.type = STEP_DELAY; s.delayMs = ms; return s;
}
static AutoStep mkLoop(uint8_t n) {
  AutoStep s{}; s.type = STEP_LOOP; s.loopN = n; return s;
}
static AutoStep mkEndLoop() { AutoStep s{}; s.type = STEP_ENDLOOP; return s; }
static AutoStep mkPar()     { AutoStep s{}; s.type = STEP_PAR;     return s; }
static AutoStep mkEndPar()  { AutoStep s{}; s.type = STEP_ENDPAR;  return s; }

// ── Default example tasks ─────────────────────────────────────────────────────
//
//  Task 1  DING          – servo 1 → 90° back to 0°
//  Task 2  MOTION        – parallel: s2 → 45° back 0°, s3 loops 60-70° forever
//  Task 3  DAY           – GPIO 15 HIGH (relay/LED on)
//  Task 4  NIGHT         – GPIO 15 LOW  (relay/LED off)
//  Task 5  DISCARD       – servo 2 only → 45° back 0°  (no s3)
//
static void initDefaultTasks() {
  // DING
  if (!autoFind("DING")) {
    autoNew("DING");
    autoAdd("DING", mkMove(1, 90.0f, 0.0f, 60.0f));
  }

  // Motion  (parallel)  S2 moves once; S3 loops 60-70° forever at 4.5 deg/s
  if (!autoFind("MOTION")) {
    autoNew("MOTION");
    autoAdd("MOTION", mkPar());
    autoAdd("MOTION", mkMove(2, 45.0f, 0.0f, 60.0f));
    AutoStep s3 = mkMove(3, 70.0f, 60.0f, 60.0f);
    s3.loopN = 5;                                      // 255 = infinite
    autoAdd("MOTION", s3);
    autoAdd("MOTION", mkEndPar());
  }

  // DAY / NIGHT
  if (!autoFind("DAY"))   { autoNew("DAY");   autoAdd("DAY",   mkDig(18, 1)); }
  if (!autoFind("NIGHT")) { autoNew("NIGHT"); autoAdd("NIGHT", mkDig(18, 0)); }

  // DISCARD  (servo 2 only)
  if (!autoFind("DISCARD")) {
    autoNew("DISCARD");
    autoAdd("DISCARD", mkMove(2, 45.0f, 0.0f, 60.0f));
  }
}

// ── Command parser ────────────────────────────────────────────────────────────

static const char* stepTypeName(StepType t) {
  switch (t) {
    case STEP_MOVE:    return "MOVE";
    case STEP_DIGITAL: return "DIG";
    case STEP_DELAY:   return "DELAY";
    case STEP_LOOP:    return "LOOP";
    case STEP_ENDLOOP: return "ENDLOOP";
    case STEP_PAR:     return "PAR";
    case STEP_ENDPAR:  return "ENDPAR";
    case STEP_CALL:    return "CALL";
    case STEP_ECHO:    return "ECHO";
    default:           return "?";
  }
}

static void showTask(AutoTask* t) {
  Serial.println("Task: " + String(t->name) +
                 "  (" + String(t->nSteps) + " steps)");
  for (int i = 0; i < t->nSteps; i++) {
    AutoStep& s = t->steps[i];
    String line = "  [" + String(i) + "] " + stepTypeName(s.type);
    switch (s.type) {
      case STEP_MOVE:
        line += " S" + String(s.sid) + " TO " + String(s.toDeg, 1) + "deg";
        if (s.backDeg > -9000.0f) line += " BACK " + String(s.backDeg, 1) + "deg";
        line += " @" + String(s.rpm, 1) + "deg/s";
        if      (s.loopN == 255) line += " RPT:INF";
        else if (s.loopN  >  0)  line += " RPT:" + String(s.loopN);
        break;
      case STEP_DIGITAL:
        line += " pin" + String(s.pin) + "=" + String(s.pinVal);
        break;
      case STEP_DELAY:
        line += " " + String(s.delayMs) + "ms";
        break;
      case STEP_LOOP:
        line += " x" + String(s.loopN);
        break;
      case STEP_CALL:
        line += " " + String(s.msg);
        break;
      case STEP_ECHO:
        line += " \"" + String(s.msg) + "\"";
        break;
      default: break;
    }
    Serial.println(line);
  }
}

static void printHelp() {
  Serial.println(
    "\n=== COMMANDS ===\n"
    "HELP                                  show this help\n"
    "LIST                                  list all tasks\n"
    "SHOW    <task>                         show steps of a task\n"
    "RUN     <task>                         execute a task\n"
    "STOP                                  abort running task\n"
    "STATUS                                idle / running (shows task name)\n"
    "POS                                   servo positions (degrees)\n"
    "\n--- Task editing ---\n"
    "NEW     <task>                         create empty task\n"
    "DEL     <task>                         delete task\n"
    "CLR     <task>                         clear all steps\n"
    "RENAME  <old> <new>                    rename a task\n"
    "COPY    <src> <dst>                    duplicate a task\n"
    "REMSTEP <task> <idx>                   remove step at index\n"
    "\n--- Add steps (appended in order) ---\n"
    "ADD <task> MOVE <1-3> <deg> [BACK <deg>] [RPM <spd>] [RPT <n|0=inf>]\n"
    "ADD <task> DIG  <gpio_pin> <0|1>\n"
    "ADD <task> DELAY <ms>\n"
    "ADD <task> LOOP  <count>\n"
    "ADD <task> ENDLOOP\n"
    "ADD <task> PAR                        begin parallel block\n"
    "ADD <task> ENDPAR                     end  parallel block\n"
    "ADD <task> CALL  <other_task>         call another task inline\n"
    "ADD <task> ECHO  <message>            print message during run\n"
    "\n--- Servo config ---\n"
    "MINUS <1-3> <us>                      min pulse width for 0°  (default 544)\n"
    "MAXUS <1-3> <us>                      max pulse width for 180° (default 2400)\n"
    "HOME  <1-3>                           zero position counter\n"
    "\n--- Flash ---\n"
    "SAVE / LOAD\n"
    "\nMax tasks: " + String(MAX_TASKS) +
    "  Max steps/task: " + String(MAX_STEPS)
  );
}

// Tokenise a line (space-separated, up to 16 tokens).
static int tokenise(const String& line, String tok[], int maxTok) {
  int n = 0, pos = 0, len = (int)line.length();
  while (pos < len && n < maxTok) {
    while (pos < len && line[pos] == ' ') pos++;
    int start = pos;
    while (pos < len && line[pos] != ' ') pos++;
    if (pos > start) tok[n++] = line.substring(start, pos);
  }
  return n;
}

static void handleCommand(const String& raw) {
  String line = raw; line.trim();
  if (line.length() == 0) return;

  String tok[16];
  int n = tokenise(line, tok, 16);
  if (n == 0) return;

  String cmd = tok[0]; cmd.toUpperCase();

  // ── Informational ────────────────────────────────────────────────────────
  if (cmd == "HELP")   { printHelp(); return; }

  if (cmd == "STATUS") {
    if (autoRunning()) {
      const char* t = autoCurrentTask();
      Serial.println(t ? "[RUNNING] task=" + String(t) : "[RUNNING]");
    } else {
      Serial.println("[IDLE]");
    }
    return;
  }

  if (cmd == "POS") {
    for (int i = 0; i < NUM_SERVOS; i++)
      Serial.println("S" + String(i + 1) + ": " +
                     String(servos[i].getPos(), 2) + " deg");
    return;
  }

  if (cmd == "LIST") {
    int cnt = 0;
    for (auto& t : taskReg)
      if (t.active) { Serial.println("  " + String(t.name) + " (" + t.nSteps + " steps)"); cnt++; }
    Serial.println(String(cnt) + "/" + String(MAX_TASKS) + " task(s)");
    return;
  }

  if (cmd == "SHOW" && n >= 2) {
    AutoTask* t = autoFind(tok[1].c_str());
    if (t) showTask(t); else Serial.println("[ERR] Not found");
    return;
  }

  // ── Control ──────────────────────────────────────────────────────────────
  if (cmd == "RUN"  && n >= 2) { autoRun(tok[1].c_str()); return; }
  if (cmd == "STOP")           { autoStop(); Serial.println("[STOP] Signalled"); return; }
  if (cmd == "SAVE")           { autoSave(); return; }
  if (cmd == "LOAD")           { autoLoad(); return; }

  // ── Task management ───────────────────────────────────────────────────────
  if (cmd == "NEW" && n >= 2) {
    int r = autoNew(tok[1].c_str());
    if      (r >= 0) Serial.println("[OK] Created: " + tok[1]);
    else if (r == -2) Serial.println("[ERR] Already exists");
    else              Serial.println("[ERR] Registry full (max " + String(MAX_TASKS) + ")");
    return;
  }

  if (cmd == "DEL" && n >= 2) {
    Serial.println(autoDel(tok[1].c_str()) ? "[OK] Deleted" : "[ERR] Not found");
    return;
  }

  if (cmd == "CLR" && n >= 2) {
    Serial.println(autoClr(tok[1].c_str()) ? "[OK] Cleared" : "[ERR] Not found");
    return;
  }

  if (cmd == "RENAME" && n >= 3) {
    bool ok = autoRename(tok[1].c_str(), tok[2].c_str());
    if (ok) Serial.println("[OK] Renamed to " + tok[2].toUpperCase());
    else    Serial.println("[ERR] Not found or new name already exists");
    return;
  }

  if (cmd == "COPY" && n >= 3) {
    bool ok = autoCopy(tok[1].c_str(), tok[2].c_str());
    if (ok) Serial.println("[OK] Copied to " + tok[2].toUpperCase());
    else    Serial.println("[ERR] Source not found, destination exists, or registry full");
    return;
  }

  if (cmd == "REMSTEP" && n >= 3) {
    int idx = tok[2].toInt();
    bool ok = autoRemStep(tok[1].c_str(), idx);
    if (ok) Serial.println("[OK] Step " + tok[2] + " removed");
    else    Serial.println("[ERR] Task not found or index out of range");
    return;
  }

  // ── Servo config ─────────────────────────────────────────────────────────
  if (cmd == "MINUS" && n >= 3) {   // set min pulse width (us) for 0°
    int sid = tok[1].toInt();
    if (sid >= 1 && sid <= NUM_SERVOS) {
      servos[sid - 1].setMinUs(tok[2].toInt());
      Serial.println("[OK] S" + String(sid) + " minUs=" + tok[2] + " — snapping to 0° to test");
      servos[sid - 1].snap(0.0f);
      Serial.println("[OK] S" + String(sid) + " at 0°");
    } else Serial.println("[ERR] Servo id 1-" + String(NUM_SERVOS));
    return;
  }

  if (cmd == "MAXUS" && n >= 3) {   // set max pulse width (us) for 180°
    int sid = tok[1].toInt();
    if (sid >= 1 && sid <= NUM_SERVOS) {
      servos[sid - 1].setMaxUs(tok[2].toInt());
      Serial.println("[OK] S" + String(sid) + " maxUs=" + tok[2] + " — snapping to 180° to test");
      servos[sid - 1].snap(180.0f);
      Serial.println("[OK] S" + String(sid) + " at 180°");
    } else Serial.println("[ERR] Servo id 1-" + String(NUM_SERVOS));
    return;
  }

  if (cmd == "HOME" && n >= 2) {
    int sid = tok[1].toInt();
    if (sid >= 1 && sid <= NUM_SERVOS) {
      servos[sid - 1].zeroPos();
      Serial.println("[OK] S" + String(sid) + " homed");
    } else Serial.println("[ERR] Servo id 1-" + String(NUM_SERVOS));
    return;
  }

  // ── ADD <task> <type> [args…] ─────────────────────────────────────────────
  if (cmd == "ADD" && n >= 3) {
    const char* tname = tok[1].c_str();
    String type = tok[2]; type.toUpperCase();
    AutoStep s{};
    bool ok = false;

    if (type == "PAR")     { s.type = STEP_PAR;    ok = true; }
    else if (type == "ENDPAR")   { s.type = STEP_ENDPAR;  ok = true; }
    else if (type == "ENDLOOP")  { s.type = STEP_ENDLOOP; ok = true; }
    else if (type == "CALL" && n >= 4) {
      s.type = STEP_CALL;
      String name = tok[3]; name.toUpperCase();
      name.substring(0, NAME_LEN - 1).toCharArray(s.msg, NAME_LEN);
      ok = true;
    }
    else if (type == "ECHO" && n >= 4) {
      s.type = STEP_ECHO;
      String msg = tok[3];
      for (int i = 4; i < n; i++) msg += " " + tok[i];
      msg.substring(0, NAME_LEN - 1).toCharArray(s.msg, NAME_LEN);
      ok = true;
    }
    else if (type == "LOOP" && n >= 4) {
      s.type = STEP_LOOP; s.loopN = (uint8_t)tok[3].toInt(); ok = true;
    }
    else if (type == "DELAY" && n >= 4) {
      s.type = STEP_DELAY; s.delayMs = (uint32_t)tok[3].toInt(); ok = true;
    }
    else if (type == "DIG" && n >= 5) {
      s.type   = STEP_DIGITAL;
      s.pin    = (uint8_t)tok[3].toInt();
      s.pinVal = (uint8_t)(tok[4].toInt() != 0);
      ok = true;
    }
    else if (type == "MOVE" && n >= 5) {
      s.type    = STEP_MOVE;
      s.sid     = (uint8_t)tok[3].toInt();
      s.toDeg   = tok[4].toFloat();
      s.backDeg = NO_BACK;
      s.rpm     = 60.0f;
      for (int i = 5; i < n; i++) {
        String k = tok[i]; k.toUpperCase();
        if      (k == "BACK" && i + 1 < n) { s.backDeg = tok[++i].toFloat(); }
        else if (k == "RPM"  && i + 1 < n) { s.rpm     = tok[++i].toFloat(); }
        else if (k == "RPT"  && i + 1 < n) {
          // RPT 0 = infinite, RPT n = repeat n times
          int v = tok[++i].toInt();
          s.loopN = (v == 0) ? 255 : (uint8_t)v;
        }
      }
      ok = true;
    }

    if (!ok) { Serial.println("[ERR] Bad ADD syntax – type HELP"); return; }

    if (autoAdd(tname, s))
      Serial.println("[OK] Step " + String(autoFind(tname) ? autoFind(tname)->nSteps - 1 : 0) +
                     " added to " + tok[1]);
    else
      Serial.println("[ERR] Task not found or full (" + String(MAX_STEPS) + " steps max)");
    return;
  }

  Serial.println("[ERR] Unknown command – type HELP");
}

// ── Serial task (Core 0 by default) ──────────────────────────────────────────

static void vSerialTask(void*) {
  String buf;
  buf.reserve(64);
  for (;;) {
    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == '\r') continue;
      if (c == '\n') {
        handleCommand(buf);
        buf = "";
      } else {
        if (buf.length() < 127) buf += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ── Arduino entry ─────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  // Attach servos
  servos[0].begin(S1_PIN);
  servos[1].begin(S2_PIN);
  servos[2].begin(S3_PIN);

  // Automation engine
  autoInit();
  autoLoad();               // restore from flash if available
  initDefaultTasks();       // add built-ins only if not already loaded

  // Serial command task
  xTaskCreate(vSerialTask, "serial", 2048, nullptr, 2, nullptr);

  Serial.println("\n=== Pico 2 Automation v1.0 ===");
  Serial.println("Up to " + String(MAX_TASKS) + " tasks, " +
                 String(MAX_STEPS) + " steps each.");
  Serial.println("Type HELP for commands.\n");
  printHelp();
}

void loop() {
  // Heartbeat so the watchdog/idle hook stays happy.
  vTaskDelay(pdMS_TO_TICKS(1000));
}
