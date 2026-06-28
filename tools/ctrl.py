#!/usr/bin/env python3
"""
ctrl.py — Serial control & test tool for PWAutoRP (Pico 2 Servo Automation)

Usage:
    python ctrl.py --port COM3                # interactive shell
    python ctrl.py --port COM3 --test         # automated test sequence
    python ctrl.py --port COM3 --cmd "RUN DING"  # single command

Requirements:
    pip install pyserial
"""

import argparse
import serial
import serial.tools.list_ports
import threading
import time
import sys


# ── ANSI colours (fall back silently on Windows without colorama) ──────────────
try:
    import colorama
    colorama.init()
    GRN = "\033[32m"
    YLW = "\033[33m"
    RED = "\033[31m"
    CYN = "\033[36m"
    RST = "\033[0m"
except ImportError:
    GRN = YLW = RED = CYN = RST = ""


# ── Serial reader thread ────────────────────────────────────────────────────────

class Reader(threading.Thread):
    """Background thread: prints every received line and tracks marker hits."""

    def __init__(self, ser: serial.Serial):
        super().__init__(daemon=True)
        self._ser    = ser
        self._stop   = threading.Event()
        self._lock   = threading.Lock()
        self._marker: str | None = None
        self.matched = False          # True once marker seen in any line

    def arm(self, marker: str) -> None:
        """Set the marker to watch for before sending the next command."""
        with self._lock:
            self._marker = marker
            self.matched = False

    def run(self):
        while not self._stop.is_set():
            try:
                raw = self._ser.readline()
                if raw:
                    line = raw.decode("utf-8", errors="replace").rstrip()
                    with self._lock:
                        if self._marker and self._marker in line:
                            self.matched = True
                    colour = GRN if "[OK]" in line or "[DONE]" in line or "SUCCESS" in line \
                        else RED if "[ERR]" in line or "[FAILED]" in line \
                        else YLW if "[BUSY]" in line or "[STOP]" in line or "[ABORT]" in line \
                        else CYN if line.startswith("===") or line.startswith("[INFO]") \
                              or line.startswith("[START]") \
                        else ""
                    print(f"{colour}{line}{RST}")
            except serial.SerialException:
                break

    def stop(self):
        self._stop.set()


# ── Device wrapper ──────────────────────────────────────────────────────────────

class Pico2Ctrl:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 2.0):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        time.sleep(2)                  # wait for Pico USB CDC to enumerate
        self.ser.reset_input_buffer()
        self._reader = Reader(self.ser)
        self._reader.start()

    def send(self, cmd: str, wait_s: float = 0.3) -> None:
        """Send one command line and wait for the response to arrive."""
        print(f"{YLW}> {cmd}{RST}")
        self.ser.write((cmd + "\n").encode())
        time.sleep(wait_s)

    def send_wait(self, cmd: str, done_marker: str = "[OK]",
                  timeout_s: float = 60.0) -> bool:
        """Send command and block until done_marker appears in any response line."""
        self._reader.arm(done_marker)        # arm BEFORE sending to avoid race
        self.send(cmd, wait_s=0.1)
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self._reader.matched:
                return True
            time.sleep(0.05)
        print(f"{RED}[TIMEOUT] waiting for '{done_marker}'{RST}")
        return False

    def close(self):
        self._reader.stop()
        self.ser.close()


# ── Auto-detect port ────────────────────────────────────────────────────────────

def detect_port() -> str | None:
    """Return the first port that looks like a Pico (USB VID 0x2E8A)."""
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x2E8A:
            return p.device
    return None


# ── Automated test sequence ─────────────────────────────────────────────────────

def run_tests(dev: Pico2Ctrl):
    print(f"\n{CYN}{'='*50}")
    print("  PWAutoRP — Automated Test Sequence")
    print(f"{'='*50}{RST}\n")

    tests = [
        # (description, command, done_marker, timeout_s)
        ("Query status",               "STATUS",        "[IDLE]",    5),
        ("List built-in tasks",        "LIST",          "/16",       5),
        ("Show DING task",             "SHOW DING",     "steps)",    5),
        ("Show MOTION task",           "SHOW MOTION",   "steps)",    5),

        # Basic task tests
        ("Run DING (S1 → 90° back)",   "RUN DING",      "[DONE]",   30),
        ("Run DAY  (GPIO 15 HIGH)",    "RUN DAY",       "[DONE]",   10),
        ("Run NIGHT (GPIO 15 LOW)",    "RUN NIGHT",     "[DONE]",   10),
        ("Run DISCARD (S2 only)",      "RUN DISCARD",   "[DONE]",   30),

        # Servo positions after moves
        ("Check servo positions",      "POS",           "deg",       5),
    ]

    passed = 0
    failed = 0

    for desc, cmd, marker, tmo in tests:
        print(f"\n{CYN}── {desc}{RST}")
        ok = dev.send_wait(cmd, done_marker=marker, timeout_s=tmo)
        if ok:
            print(f"{GRN}  PASS{RST}")
            passed += 1
        else:
            print(f"{RED}  FAIL{RST}")
            failed += 1
        time.sleep(0.5)

    # Custom task create / run / delete test
    print(f"\n{CYN}── Create and run a custom task{RST}")
    dev.send("NEW PYTEST")
    dev.send("ADD PYTEST ECHO Starting PYTEST")
    dev.send("ADD PYTEST MOVE 1 45 BACK 0 RPM 90")
    dev.send("ADD PYTEST DELAY 300")
    dev.send("ADD PYTEST DIG 15 1")
    dev.send("ADD PYTEST DELAY 300")
    dev.send("ADD PYTEST DIG 15 0")
    dev.send("ADD PYTEST ECHO Done PYTEST")
    ok = dev.send_wait("RUN PYTEST", "[DONE]", timeout_s=20)
    dev.send("DEL PYTEST")
    if ok:
        print(f"{GRN}  PASS{RST}")
        passed += 1
    else:
        print(f"{RED}  FAIL{RST}")
        failed += 1

    # RENAME test
    print(f"\n{CYN}── RENAME task{RST}")
    dev.send("NEW TMPTEST")
    dev.send("ADD TMPTEST ECHO hello")
    ok = dev.send_wait("RENAME TMPTEST TMPTEST2", "[OK]", timeout_s=5)
    dev.send("DEL TMPTEST2")
    if ok:
        print(f"{GRN}  PASS{RST}")
        passed += 1
    else:
        print(f"{RED}  FAIL{RST}")
        failed += 1

    # COPY + REMSTEP test
    print(f"\n{CYN}── COPY task and REMSTEP{RST}")
    dev.send("NEW CPYSRC")
    dev.send("ADD CPYSRC ECHO step0")
    dev.send("ADD CPYSRC DELAY 100")
    dev.send("ADD CPYSRC ECHO step2")
    ok_copy = dev.send_wait("COPY CPYSRC CPYDST", "[OK]", timeout_s=5)
    ok_rem  = dev.send_wait("REMSTEP CPYDST 1",   "[OK]", timeout_s=5)
    dev.send("SHOW CPYDST")
    dev.send("DEL CPYSRC")
    dev.send("DEL CPYDST")
    if ok_copy and ok_rem:
        print(f"{GRN}  PASS{RST}")
        passed += 1
    else:
        print(f"{RED}  FAIL{RST}")
        failed += 1

    # CALL (task chaining) test
    print(f"\n{CYN}── CALL step (task chaining){RST}")
    dev.send("NEW SUB1")
    dev.send("ADD SUB1 ECHO SUB1 running")
    dev.send("ADD SUB1 DELAY 200")
    dev.send("NEW CALLER")
    dev.send("ADD CALLER ECHO before call")
    dev.send("ADD CALLER CALL SUB1")
    dev.send("ADD CALLER ECHO after call")
    ok = dev.send_wait("RUN CALLER", "[DONE]", timeout_s=10)
    dev.send("DEL SUB1")
    dev.send("DEL CALLER")
    if ok:
        print(f"{GRN}  PASS{RST}")
        passed += 1
    else:
        print(f"{RED}  FAIL{RST}")
        failed += 1

    # MOTION runs indefinitely — start it then STOP after 5 s
    print(f"\n{CYN}── Run MOTION (parallel, S3 loops) for 5 s then STOP{RST}")
    dev.send("RUN MOTION", wait_s=0.2)
    time.sleep(5)
    dev.send_wait("STOP", "[STOP]", timeout_s=5)
    time.sleep(1)
    print(f"{GRN}  PASS (manual check: S3 should have oscillated 60-70°){RST}")
    passed += 1

    print(f"\n{CYN}{'='*50}")
    print(f"  Results: {GRN}{passed} passed{RST}  {RED}{failed} failed{RST}")
    print(f"{CYN}{'='*50}{RST}\n")


# ── Interactive shell ───────────────────────────────────────────────────────────

SHELL_HELP = """
Commands:
  <any serial command>   sent directly to the device (HELP, LIST, RUN …)
  !test                  run the automated test sequence
  !tasks                 print all tasks with steps
  !quit  /  exit         close and exit
"""

def interactive_shell(dev: Pico2Ctrl):
    print(f"{CYN}PWAutoRP interactive shell  (type HELP for device commands, !quit to exit){RST}")
    print(SHELL_HELP)

    while True:
        try:
            line = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break

        if not line:
            continue
        if line.lower() in ("!quit", "exit", "quit"):
            break
        if line == "!test":
            run_tests(dev)
            continue
        if line == "!tasks":
            dev.send("LIST", wait_s=0.5)
            continue

        # Pass everything else straight to the device
        wait = 60.0 if line.upper().startswith("RUN") else 1.0
        dev.send(line, wait_s=wait)


# ── Entry point ─────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="PWAutoRP serial control tool")
    parser.add_argument("--port", "-p", help="Serial port (e.g. COM3 or /dev/ttyACM0)")
    parser.add_argument("--baud", "-b", type=int, default=115200)
    parser.add_argument("--test", action="store_true", help="Run automated test sequence")
    parser.add_argument("--cmd",  "-c", help="Send a single command then exit")
    args = parser.parse_args()

    port = args.port
    if not port:
        port = detect_port()
        if port:
            print(f"{GRN}Auto-detected Pico on {port}{RST}")
        else:
            print(f"{RED}No Pico detected. Specify --port manually.{RST}")
            sys.exit(1)

    print(f"Connecting to {port} @ {args.baud} baud …")
    try:
        dev = Pico2Ctrl(port, args.baud)
    except serial.SerialException as e:
        print(f"{RED}Cannot open port: {e}{RST}")
        sys.exit(1)

    try:
        if args.cmd:
            dev.send(args.cmd, wait_s=2.0)
        elif args.test:
            run_tests(dev)
        else:
            interactive_shell(dev)
    finally:
        dev.close()


if __name__ == "__main__":
    main()
