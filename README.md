# PWAutoRP — Pico 2 Servo Automation

FreeRTOS-based servo automation firmware for the **Raspberry Pi Pico 2 (RP2350)**.  
Runs up to **16 named tasks**, each with an unlimited sequence of moves, delays, loops, and parallel blocks — all configurable at runtime over USB serial.

---

## Hardware

### Servo connections

| Servo | GPIO pin | Notes |
|-------|----------|-------|
| S1    | GPIO 21  | standard PWM signal |
| S2    | GPIO 20  | standard PWM signal |
| S3    | GPIO 19  | standard PWM signal |

All three servos share a common GND and 5 V supply.  
Default pulse range: **544 µs (0°) – 2400 µs (180°)** — adjust per-servo with `MINUS` / `MAXUS` commands if needed.

### Digital outputs (relay / LED)
Any GPIO number is valid; use `ADD <task> DIG <pin> <0|1>` in your task definition.

---

## Build & flash

```bash
# Install PlatformIO CLI first: https://docs.platformio.org/en/latest/core/installation/
pio run                       # compile
pio run -t upload             # flash via picoprobe / CMSIS-DAP
# OR drag .pio/build/pico2/firmware.uf2 onto the RPI-RP2 USB drive (BOOTSEL mode)
```

Open the serial monitor at **115 200 baud** after flashing:

```bash
pio device monitor -b 115200
```

---

## Serial command reference

### Info / control

| Command | Description |
|---------|-------------|
| `HELP` | Show all commands |
| `LIST` | List task names and step counts |
| `SHOW <task>` | Print every step of a task |
| `STATUS` | Idle / Running (shows task name when running) |
| `POS` | Current servo positions in degrees |
| `RUN <task>` | Execute a task |
| `STOP` | Abort the running task |
| `SAVE` | Persist all tasks to flash (LittleFS) |
| `LOAD` | Reload tasks from flash |

### Task editing

| Command | Description |
|---------|-------------|
| `NEW <task>` | Create empty task (name auto-uppercased) |
| `DEL <task>` | Delete task |
| `CLR <task>` | Clear all steps |
| `RENAME <old> <new>` | Rename a task |
| `COPY <src> <dst>` | Duplicate a task under a new name |
| `REMSTEP <task> <idx>` | Remove the step at the given index (0-based) |

### Adding steps

```
ADD <task> MOVE <1-3> <deg> [BACK <deg>] [RPM <spd_deg_s>] [RPT <n|0=inf>]
ADD <task> DIG  <gpio_pin> <0|1>
ADD <task> DELAY <ms>
ADD <task> LOOP  <n>          ← repeat the following steps n times
ADD <task> ENDLOOP
ADD <task> PAR                ← begin parallel block
ADD <task> ENDPAR             ← end parallel block (waits for all moves)
ADD <task> CALL  <other>      ← run another task inline (task chaining)
ADD <task> ECHO  <message>    ← print a message to serial during execution
```

**`RPT` on a MOVE step:**  
`RPT 0` = infinite loop, `RPT n` = repeat n times (default: run once).

### Servo calibration

```
MINUS <1-3> <us>    min pulse width for 0°  (default 544)
MAXUS <1-3> <us>    max pulse width for 180° (default 2400)
HOME  <1-3>         zero the position counter
```

---

## Built-in example tasks

| Task | Behaviour |
|------|-----------|
| `DING` | S1 → 90° then back to 0° |
| `MOTION` | S2 → 45° back 0° (once) **in parallel** with S3 oscillating 60°↔70° at 4.5 deg/s forever |
| `DAY` | GPIO 15 HIGH |
| `NIGHT` | GPIO 15 LOW |
| `DISCARD` | S2 → 45° back 0° (S3 stays) |

---

## Custom task example

```
NEW WAVE
ADD WAVE LOOP 5
ADD WAVE MOVE 1 90 BACK 0 RPM 60
ADD WAVE DELAY 200
ADD WAVE ENDLOOP
ADD WAVE PAR
ADD WAVE MOVE 2 45 BACK 0 RPM 30
ADD WAVE MOVE 3 70 BACK 60 RPM 4.5 RPT 0
ADD WAVE ENDPAR
RUN WAVE
SAVE
```

---

## Project layout

```
PWAutoRP/
├── platformio.ini          board + FreeRTOS + LittleFS config
├── src/
│   ├── config.h            pin definitions and limits
│   ├── stepper.h/.cpp      ServoMotor class (Arduino Servo wrapper)
│   ├── automation.h/.cpp   task registry + step execution engine
│   └── main.cpp            FreeRTOS tasks, serial command parser
└── tools/
    └── ctrl.py             Python test & control tool (pyserial)
```

---

## Python test tool

```bash
pip install pyserial
python tools/ctrl.py --port COM3          # interactive shell
python tools/ctrl.py --port COM3 --test   # run automated test sequence
```

See [tools/ctrl.py](tools/ctrl.py) for details.
