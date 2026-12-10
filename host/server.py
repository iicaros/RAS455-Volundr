"""Foam CNC control server.

Bridges the browser panel (static/index.html) to the Uno firmware over USB serial.

    pip install -r requirements.txt
    python server.py                 # auto-detects the Uno
    python server.py --port COM6     # or name the port

Then open http://127.0.0.1:5051
"""

import argparse
import json
import math
import re
import threading
import time
from collections import deque
from pathlib import Path

import serial
import serial.tools.list_ports
from flask import Flask, Response, jsonify, request, send_from_directory

import gcode
import slicer

BAUD = 115200
STATIC_DIR = Path(__file__).parent / "static"
STATE_FILE = Path(__file__).parent / "machine_state.json"
AXES = ("X", "Z", "A")
HOMING_AXES = ("X", "Z")
# Must match MICROSTEPS in src/main.cpp (the driver jumpers; none fitted = 1, full steps).
# Every step count and speed here and on the serial link is in microsteps. The board
# reports its setting, and motion is refused if the two disagree.
MICROSTEPS = 1
DEFAULT_MARGIN = 20 * MICROSTEPS     # kept clear of both ends of X and the top of Z
# Default stock: a 6 x 6 x 6 in cube. The size can be changed from the web pages and is
# saved in machine_state.json. w runs along machine X and d along the wire (machine Y)
# with the plate at its load angle; h is the height above the turntable.
DEFAULT_STOCK_IN = {"w": 6.0, "d": 6.0, "h": 6.0}
STOCK_MIN_IN, STOCK_MAX_IN = 0.5, 24.0
STOCK_PLACEMENT_TOL_IN = 0.5   # stock may sit up to this far off-centre, each way
# Calibration: X re-measured 2026-12-08 after swapping the X motor, 200 steps = 1.55 in
# (was 100 steps = 0.91 in); Z measured 2026-12-04, 100 steps = 0.806 in;
# rZ (A) is direct drive at 200 steps per revolution (full stepping).
# (Those are full steps; the constants below are in microsteps.)
STEPS_PER_IN = {"X": 200 / 1.55 * MICROSTEPS, "Z": 100 / 0.806 * MICROSTEPS}
STEPS_PER_REV_A = 200 * MICROSTEPS
TRAVEL_SPEED = 40 * MICROSTEPS   # /s, moves with the wire off the foam during a cut
# Start-up job speeds (lift, homing's switch seek, load position). The Device page's
# Start button sends its per-axis speeds, the same ones Measure travel uses; this is
# the fallback (e.g. --autostart). The firmware allows 200/s, but X and Z stall there
# at full stepping (2026-12-08). Backing off a switch is always the firmware's 20/s.
SETUP_SPEED = 100 * MICROSTEPS   # /s
CUT_SPEED = 4 * MICROSTEPS       # /s max while the hot wire is cutting (for the slicer)
PLATE_CENTRE_X_IN = 6.936             # X reading with the wire over the turntable centre (re-measured 2026-12-08)
# The lowest wire (Z zero, where homing leaves it backed off the switch) is 2 in above
# the turntable (re-measured 2026-12-08). So the turntable top is at Z = -2 in and the
# stock top is
# the stock height above the turntable.
PLATE_TOP_Z_IN = -2.0
JOBS_DIR = Path(__file__).parent / "jobs"
QUEUE_AHEAD = 5         # Q lines kept waiting on the board (its queue holds 7)

# Only commands the firmware understands get through to the serial port.
COMMAND_RE = re.compile(
    r"^(\?|S|E [01]"
    r"|J [XZA] (-1|0|1)( \d{1,5})?"
    r"|[MG] [XZA] -?\d{1,9} \d{1,5}"
    r"|H [XZ]( \d{1,5})?"
    r"|[PR] [XZA] -?\d{1,9}"
    r"|L [XZ] \d{1,9}( \d{1,9})?"
    r"|C [XZA] \d{1,5}"
    r"|Q -?\d{1,9} -?\d{1,9} \d{1,3}(\.\d{1,4})?)$"
)

# USB IDs of Arduino Unos and common clones (CH340, FTDI, CP210x).
KNOWN_VIDS = {0x2341, 0x2A03, 0x1A86, 0x0403, 0x10C4}


class Machine:
    def __init__(self):
        self.ser = None
        self.port = None
        self.write_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.status = {}
        self.status_time = 0.0
        self.boot = 0           # bumps each time the board prints ">ready" (reset / E-stop)
        self.log = deque(maxlen=300)
        self.log_seq = 0
        self.error = None
        self._reader = None
        self.saved = load_state()
        self.save_after = 0.0       # ignore board status until a restore has landed
        self.first_status = None
        self.last_status = {}
        self.pending_measure = set()
        self.restore_note = None    # {"boot": n, "ok": bool, "text": str}
        self.job = {"stage": "idle", "text": "", "error": None}
        self.job_abort = None       # reason string once an abort is requested
        self.job_confirm = threading.Event()
        self.job_cut = threading.Event()
        self.program = None         # {"name", "text", "ops", "summary"}
        self.progress = None
        self.job_thread = None
        self.autostart = False
        self.board_us = None        # microstepping the firmware reports (None = not heard yet)

    # ---- connection ----
    def connect(self, port):
        self.disconnect()
        try:
            ser = serial.Serial(port, BAUD, timeout=0.2)
        except serial.SerialException as e:
            self.error = str(e)
            self._log("!", f"could not open {port}: {e}")
            return False
        self.ser, self.port, self.error = ser, port, None
        self.board_us = None
        self.save_after = float("inf")      # nothing is saved until the board's ">ready" + restore
        self.first_status = None
        self._log("~", f"connected to {port} (board resets, ~2 s)")
        self._reader = threading.Thread(target=self._read_loop, args=(ser,), daemon=True)
        self._reader.start()
        return True

    def disconnect(self):
        ser, self.ser = self.ser, None
        if ser:
            try:
                ser.close()
            except serial.SerialException:
                pass
            self._log("~", f"disconnected from {self.port}")
        with self.state_lock:
            self.status = {}

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    def _set_board_us(self, us):
        if us == self.board_us:
            return
        self.board_us = us
        if us != MICROSTEPS:
            self._log("!", f"the firmware runs 1/{us} microstepping but the server expects 1/{MICROSTEPS}: "
                           "motion is blocked. Upload the current firmware, or set MICROSTEPS in "
                           "server.py and src/main.cpp to match the driver jumpers.")

    def send(self, line):
        if not self.connected:
            return False, "not connected"
        if self.board_us is not None and self.board_us != MICROSTEPS and line not in ("S", "?", "E 0"):
            return False, f"firmware is 1/{self.board_us} microstepping, server expects 1/{MICROSTEPS}"
        try:
            with self.write_lock:
                self.ser.write((line + "\n").encode("ascii"))
        except serial.SerialException as e:
            self._fail(e)
            return False, str(e)
        return True, None

    # ---- serial reader ----
    def _read_loop(self, ser):
        while self.ser is ser:
            try:
                raw = ser.readline()
            except (serial.SerialException, OSError) as e:
                if self.ser is ser:
                    self._fail(e)
                return
            if not raw:
                continue
            line = raw.decode("ascii", errors="replace").strip()
            if not line:
                continue
            rm = re.search(r">ready(?: us=(\d+))?$", line)
            if rm:                          # first line after reset can carry junk in front
                line = ">ready"
                self._set_board_us(int(rm.group(1) or 1))   # older firmware: full steps
            if line.startswith("{"):
                try:
                    st = json.loads(line)
                except json.JSONDecodeError:
                    continue
                with self.state_lock:
                    self.status = st
                    self.status_time = time.time()
                if "x" in st:
                    self._set_board_us(int(st.get("us", 1)))
                if self.save_after == float("inf"):
                    # Board is reporting but we never saw ">ready" (lost line, or the
                    # port opened without resetting it): restore once it settles.
                    self.first_status = self.first_status or time.time()
                    if time.time() - self.first_status > 1.5:
                        self._restore()
                    continue
                self._track_position(st)
            elif line[0] in "!>":   # anything else is a fragment cut off by the reset
                if line == ">ready":
                    with self.state_lock:
                        self.boot += 1
                self._log(line[0], line[1:])
                if line == ">ready":
                    self.abort_job("board reset (E-stop or power)")
                    self._restore()
                else:
                    self._check_measure(line)
                    if line[0] == "!" and self.job_running():
                        self.abort_job(line[1:])

    # ---- position memory ----
    def _track_position(self, st):
        """Save positions to disk whenever motion starts or stops."""
        if time.time() < self.save_after or "x" not in st:
            return
        self.last_status = st
        moving = any(st.get("m" + a.lower()) for a in AXES)
        pos = {a: st[a.lower()] for a in AXES}
        homed = {a: bool(st.get("h" + a.lower())) for a in AXES}
        sv = self.saved
        if moving:
            if sv["clean"]:                 # motion started: on-disk copy is now stale
                sv["clean"] = False
                save_state(sv)
        elif not sv["clean"] or sv["pos"] != pos or sv["homed"] != homed:
            sv.update(pos=pos, homed=homed, clean=True)
            save_state(sv)

    def _restore(self):
        """Board just reset: put back the last saved positions and soft limits."""
        sv, st = self.saved, self.last_status
        if st and any(st.get("m" + a.lower()) for a in AXES):
            # Reset hit mid-move (E-stop): the last report is close, not exact.
            sv.update(pos={a: st[a.lower()] for a in AXES}, clean=False)
            save_state(sv)
        self.last_status = {}
        self.pending_measure.clear()

        cmds = [c for c in (self.limit_cmd(a) for a in HOMING_AXES) if c]
        for a in AXES:                      # X before Z: un-homing X also un-homes Z
            trusted = sv["clean"] and sv["homed"].get(a)
            cmds.append(f"{'R' if trusted else 'P'} {a} {sv['pos'][a]}")
        for c in cmds:
            self.send(c)
        self.save_after = time.time() + 0.6

        p = sv["pos"]
        where = f"X {p['X']}, Z {p['Z']}, A {p['A']}"
        if sv["clean"]:
            text = f"Positions restored from last stop ({where} steps)."
            if not all(sv["homed"].get(a) for a in HOMING_AXES):
                text += " Some axes were never homed."
        else:
            text = (f"Board reset during motion: positions set to last report ({where} steps) "
                    "but may be off. Home X, then Z.")
        self._log(">" if sv["clean"] else "!", text)
        with self.state_lock:
            self.restore_note = {"boot": self.boot, "ok": sv["clean"], "text": text}
        if self.autostart:
            self.autostart = False
            threading.Timer(1.0, self.start_job).start()

    def _check_measure(self, line):
        m = re.match(r"^([!>])([XZ]) (.*)$", line)
        if not m or m.group(2) not in self.pending_measure:
            return
        kind, ax, text = m.groups()
        hm = re.match(r"homed from (-?\d+)", text)
        if kind == ">" and hm:
            travel = int(hm.group(1))
            self.pending_measure.discard(ax)
            if travel <= 0:
                self._log("!", f"{ax} travel came out as {travel}: was the gantry at the + end?")
                return
            self.saved["travel"][ax] = travel
            save_state(self.saved)
            self.send(self.limit_cmd(ax) or f"L {ax} 0")
            self._log(">", f"{ax} travel measured: {travel} steps (soft limits set)")
        elif kind == "!":
            self.pending_measure.discard(ax)

    def measure(self, ax, speed=None):
        self.pending_measure.add(ax)
        return self.send(f"H {ax} {speed}" if speed else f"H {ax}")

    def set_travel(self, ax, steps):
        self.saved["travel"][ax] = steps
        save_state(self.saved)
        return self.send(self.limit_cmd(ax) or f"L {ax} 0")

    # ---- soft limits ----
    def limits(self, ax):
        """(min, max) soft limits in steps, or None if travel isn't measured.

        Z's zero is where homing leaves it, already backed off the switch, so Z may go
        all the way down to 0; the margin only applies to its top end. X keeps the
        margin at both ends."""
        travel, m = self.saved["travel"].get(ax, 0), self.saved["margin"]
        lo = 0 if ax == "Z" else m
        return (lo, travel - m) if travel > lo + m else None

    def limit_cmd(self, ax):
        lim = self.limits(ax)
        return f"L {ax} {lim[1]} {lim[0]}" if lim else None

    def set_margin(self, steps):
        self.saved["margin"] = steps
        save_state(self.saved)
        for a in HOMING_AXES:
            self.send(self.limit_cmd(a) or f"L {a} 0")

    # ---- start-up job: home X, home Z, go to load position, wait for stock ----
    def job_running(self):
        return self.job_thread is not None and self.job_thread.is_alive()

    def _job_set(self, stage, text, error=None):
        with self.state_lock:
            self.job = {"stage": stage, "text": text, "error": error}
        self._log("!" if error else "~", f"job: {text}")

    def start_job(self, speeds=None):
        if self.job_running():
            return False, "job already running"
        if not self.connected or "x" not in self.status:
            return False, "board not connected"
        missing = [a for a in HOMING_AXES if not self.limits(a)]
        if missing:
            return False, f"measure travel on {' and '.join(missing)} first"
        self.job_speed = {a: int((speeds or {}).get(a) or SETUP_SPEED) for a in HOMING_AXES}
        self.job_abort = None
        self.job_confirm.clear()
        self.job_cut.clear()
        self.progress = None
        self.job_thread = threading.Thread(target=self._job_run, daemon=True)
        self.job_thread.start()
        return True, None

    def abort_job(self, reason):
        if self.job_running():
            self.job_abort = reason
            self.job_confirm.set()      # wake it if it's waiting for the stock
            self.job_cut.set()

    def confirm_stock(self):
        if self.job["stage"] not in ("await_stock", "offcut"):
            return False, "nothing to confirm"
        self.job_confirm.set()
        return True, None

    def start_cut(self):
        if self.job["stage"] != "slicer" or not self.job_running():
            return False, "run Start (home & load) and place the stock first"
        if not self.program:
            return False, "slice an STL or load a G-code file first"
        sliced_for = (self.program["summary"].get("stock") or {}).get("size_in")
        if sliced_for and sliced_for != self.stock_list():
            return False, "the stock size changed after this part was sliced: slice it again"
        self.job_cut.set()
        return True, None

    # ---- stock size ----
    def stock(self):
        return dict(self.saved["stock"])

    def stock_list(self):
        st = self.saved["stock"]
        return [st["w"], st["d"], st["h"]]

    def set_stock(self, w, d, h):
        if self.job["stage"] in ("cutting", "offcut") and self.job_running():
            return False, "can't change the stock while cutting"
        try:
            size = {k: round(float(v), 3) for k, v in (("w", w), ("d", d), ("h", h))}
        except (TypeError, ValueError):
            return False, "stock sizes must be numbers"
        for k, v in size.items():
            if not (STOCK_MIN_IN <= v <= STOCK_MAX_IN) or not math.isfinite(v):
                return False, f"stock sizes must be {STOCK_MIN_IN:g} to {STOCK_MAX_IN:g} in"
        top_in = PLATE_TOP_Z_IN + size["h"]
        zlim = self.limits("Z")
        if zlim:
            if top_in <= zlim[0] / STEPS_PER_IN["Z"]:
                return False, (f"a {size['h']:g} in tall stock is entirely below the lowest wire "
                               f"({zlim[0] / STEPS_PER_IN['Z'] - PLATE_TOP_Z_IN:.2f} in above the plate)")
            if top_in + 0.3 > zlim[1] / STEPS_PER_IN["Z"]:
                return False, (f"a {size['h']:g} in tall stock is too tall: the wire can only clear "
                               f"{zlim[1] / STEPS_PER_IN['Z'] - PLATE_TOP_Z_IN - 0.3:.2f} in")
        self.saved["stock"] = size
        save_state(self.saved)
        self._log("~", f"stock set to {size['w']:g} x {size['d']:g} x {size['h']:g} in")
        return True, None

    # ---- machine geometry for the slicer ----
    def machine_params(self):
        zmin, zmax = self.limits("Z")
        xmin, xmax = self.limits("X")
        spi_z = STEPS_PER_IN["Z"]
        st = self.saved["stock"]
        stock_top_in = PLATE_TOP_Z_IN + st["h"]
        return {
            "spi_x": STEPS_PER_IN["X"], "spi_z": spi_z, "steps_per_rev": STEPS_PER_REV_A,
            "xc_steps": round(PLATE_CENTRE_X_IN * STEPS_PER_IN["X"]),
            "z_low_steps": zmin,
            "cut_height_in": stock_top_in - zmin / spi_z,
            "stock_w_in": st["w"], "stock_d_in": st["d"], "stock_h_in": st["h"],
            "placement_tol_in": STOCK_PLACEMENT_TOL_IN,
            "x_max_steps": xmax, "z_max_steps": zmax,
            "cut_speed": CUT_SPEED, "travel_speed": TRAVEL_SPEED,
        }

    def load_program(self, name, text, summary=None):
        ops = gcode.parse(text)                 # raises GcodeError with a line number
        moves = sum(1 for o in ops if o[0] == "move")
        if not moves:
            raise gcode.GcodeError("no moves in the file")
        summary = dict(summary or {}, name=name, lines=len(text.splitlines()), moves=moves,
                       pauses=sum(1 for o in ops if o[0] == "pause"),
                       turns=sum(1 for o in ops if o[0] == "rotate"))
        self.program = {"name": name, "text": text, "ops": ops, "summary": summary}
        self._log(">", f"loaded {name}: {moves} moves")
        return summary

    # ---- streaming G-code to the board ----
    def _wait_status(self, done, what, timeout=None, fresh=True):
        """Wait until done(status). fresh: only trust reports made after this call
        (needed right after a command; not for queue counts, which only grow)."""
        t0 = time.time() if fresh else 0.0
        while True:
            if self.job_abort:
                raise JobError(self.job_abort)
            with self.state_lock:
                st, ts = self.status, self.status_time
            if ts > (t0 + 0.15 if fresh else 0) and "x" in st and done(st):
                return st
            if timeout and fresh and time.time() - t0 > timeout:
                self.send("S")
                raise JobError(f"timed out {what}")
            time.sleep(0.03)

    def _run_program(self):
        prog = self.program
        ops = prog["ops"]
        spi_x, spi_z = STEPS_PER_IN["X"], STEPS_PER_IN["Z"]
        st = self._wait_status(lambda st: not (st["mx"] or st["mz"] or st["ma"]), "board idle", 10)
        a0, qd0 = st["a"], st["qd"]
        cur = (st["x"], st["z"])

        # Turn each move into (x, z, speed) up front, so errors show before anything moves.
        plan, pos, total_s = [], cur, 0.0
        for op in ops:
            if op[0] == "move":
                _, ln, xi, zi, feed, is_cut = op
                x = round(xi * spi_x) if xi is not None else pos[0]
                z = round(zi * spi_z) if zi is not None else pos[1]
                dom = max(abs(x - pos[0]), abs(z - pos[1]))
                if dom == 0:
                    continue
                if feed:
                    length = math.hypot((x - pos[0]) / spi_x, (z - pos[1]) / spi_z)
                    v = dom / (length / (feed / 60))
                else:
                    v = TRAVEL_SPEED
                v = max(0.01, min(v, TRAVEL_SPEED))
                plan.append(("move", ln, x, z, v))
                total_s += dom / v
                pos = (x, z)
            elif op[0] == "rotate":
                target = a0 + round(op[2] / 360 * STEPS_PER_REV_A)
                plan.append(("rotate", op[1], target))
            else:
                plan.append(op)
        lim = {a: self.limits(a) for a in HOMING_AXES}
        for p in plan:
            if p[0] == "move" and not (lim["X"][0] <= p[2] <= lim["X"][1] and lim["Z"][0] <= p[3] <= lim["Z"][1]):
                raise JobError(f"line {p[1]} goes outside the soft limits")

        # Safety: if the wire starts inside the space the stock can occupy, leave it
        # straight up at cut speed instead of dragging through foam at travel speed.
        m = self.machine_params()
        st = self.saved["stock"]
        reach = math.hypot(st["w"] / 2 + STOCK_PLACEMENT_TOL_IN, st["d"] / 2 + STOCK_PLACEMENT_TOL_IN) + 0.3
        in_box = abs(cur[0] - m["xc_steps"]) < reach * spi_x and \
            cur[1] < m["z_low_steps"] + (m["cut_height_in"] + 0.3) * spi_z
        if in_box:
            z_up = round(m["z_low_steps"] + (m["cut_height_in"] + 0.3) * spi_z)
            plan.insert(0, ("move", 0, cur[0], min(z_up, lim["Z"][1]), CUT_SPEED))

        sent, done_s, t_start = 0, 0.0, time.time()
        passes = sum(1 for p in plan if p[0] == "rotate")
        pass_no = 0

        # Echo each G-code line to the console when the board starts running it, not when it is
        # queued (the board buffers QUEUE_AHEAD moves). A queued move starts once every move
        # before it is done, so move n (0-based) is running when qd - qd0 >= n.
        src = prog["text"].splitlines()
        queued = deque()          # (move index, line number) sent but not yet echoed
        last_echo = [0]

        def echo(ln):
            if ln and ln != last_echo[0] and ln <= len(src):
                last_echo[0] = ln
                self._log("g", f"{ln}: {src[ln - 1].strip()}")

        def echo_running(st):
            done = st["qd"] - qd0
            while queued and queued[0][0] <= done:
                echo(queued.popleft()[1])

        def set_progress(ln):
            remaining = max(0.0, total_s - done_s)
            with self.state_lock:
                self.progress = {"line": ln, "lines": prog["summary"]["lines"],
                                 "pass": pass_no, "passes": passes,
                                 "elapsed_s": time.time() - t_start, "remaining_s": remaining}

        def drain():
            def done(st):
                echo_running(st)
                return st["qd"] - qd0 >= sent and not st["mx"] and not st["mz"]
            self._wait_status(done, "finishing moves", fresh=False)

        def room(st):
            echo_running(st)
            return sent - (st["qd"] - qd0) < QUEUE_AHEAD

        prev = cur
        for p in plan:
            if self.job_abort:
                raise JobError(self.job_abort)
            if p[0] == "move":
                _, ln, x, z, v = p
                self._wait_status(room, "queue room", fresh=False)
                ok, err = self.send(f"Q {x} {z} {v:.4f}")
                if not ok:
                    raise JobError(err)
                queued.append((sent, ln))
                sent += 1
                done_s += max(abs(x - prev[0]), abs(z - prev[1])) / v
                prev = (x, z)
                set_progress(ln)
            elif p[0] == "rotate":
                drain()
                pass_no += 1
                set_progress(p[1])
                echo(p[1])
                tgt = p[2]
                self.send(f"G A {tgt} {TRAVEL_SPEED}")
                self._wait_status(lambda st: not st["ma"] and st["a"] == tgt, "turning the plate", 120)
            elif p[0] == "pause":
                drain()
                echo(p[1])
                self._job_set("offcut", p[2][:1].upper() + p[2][1:])
                self.job_confirm.clear()
                self.job_confirm.wait()
                if self.job_abort:
                    raise JobError(self.job_abort)
                self._job_set("cutting", f"cutting {prog['name']}")
            elif p[0] == "end":
                break
        drain()

    def _job_wait(self, cmds, done, what, timeout):
        """Send cmds, then wait for a status (newer than the send) where done(st) holds."""
        t0 = time.time()
        for c in cmds:
            ok, err = self.send(c)
            if not ok:
                raise JobError(err)
        while True:
            if self.job_abort:
                raise JobError(self.job_abort)
            with self.state_lock:
                st, ts = self.status, self.status_time
            if ts > t0 + 0.3 and "x" in st and done(st):
                return
            if time.time() - t0 > timeout:
                self.send("S")
                raise JobError(f"timed out {what}")
            time.sleep(0.05)

    def _job_run(self):
        try:
            # Homing X sweeps the wire toward the operator at whatever height it's at,
            # which would drag it through any foam on the plate. Lift it first.
            st = self.status
            zmax = self.limits("Z")[1]
            vx, vz = self.job_speed["X"], self.job_speed["Z"]
            self._log("~", f"job speeds: X {vx}, Z {vz} steps/s")
            if st.get("hz") and st.get("z", zmax) < zmax:
                self._job_set("home_x", "lifting the wire clear before homing X")
                self._job_wait([f"G Z {zmax} {vz}"],
                               lambda st: not st["mz"] and st["z"] == zmax, "lifting Z", 120)
            elif not st.get("hz"):
                self._log("!", "Z position unknown: make sure the wire is above any foam "
                               "before X homes (jog Z up if needed)")
            self._job_set("home_x", "homing X")
            self._job_wait([f"H X {vx}"], lambda st: st["hx"] and not st["mx"], "homing X", 120)
            self._job_set("home_z", "homing Z")
            self._job_wait([f"H Z {vz}"], lambda st: st["hz"] and not st["mz"], "homing Z", 120)

            # To the load position one axis at a time: Z straight up at X home (in front
            # of the plate), then X across above the stock, so the wire never passes
            # through stock that is already on the plate.
            tx, tz = self.limits("X")[1], self.limits("Z")[1]
            self._job_set("to_load", f"raising Z to max (Z {tz})")
            self._job_wait([f"G Z {tz} {vz}"],
                           lambda st: not st["mz"] and st["z"] == tz, "raising Z", 120)
            self._job_set("to_load", f"moving X to max (X {tx})")
            self._job_wait([f"G X {tx} {vx}"],
                           lambda st: not st["mx"] and st["x"] == tx, "moving X to max", 120)

            st = self.saved["stock"]
            self._job_set("await_stock", f"place the {st['w']:g} x {st['d']:g} x {st['h']:g} in stock "
                                         "(width along X), then confirm")
            self.job_confirm.wait()
            if self.job_abort:
                raise JobError(self.job_abort)

            self._job_set("slicer", "stock placed: load a part, turn the wire on, then Start cutting")
            self.job_cut.wait()
            if self.job_abort:
                raise JobError(self.job_abort)

            self._job_set("cutting", f"cutting {self.program['name']}")
            self._run_program()
            self._job_set("done", f"finished {self.program['name']}: turn the wire off")
        except JobError as e:
            self._job_set("error", f"stopped: {e}", error=str(e))

    def _fail(self, e):
        self._log("!", f"serial error: {e} (USB unplugged?)")
        self.error = str(e)
        ser, self.ser = self.ser, None
        try:
            ser and ser.close()
        except serial.SerialException:
            pass

    def _log(self, kind, text):
        with self.state_lock:
            self.log_seq += 1
            self.log.append({"seq": self.log_seq, "t": time.time(), "kind": kind, "text": text})

    def snapshot(self, since):
        with self.state_lock:
            return {
                "connected": self.connected,
                "port": self.port,
                "error": self.error,
                "boot": self.boot,
                "status": self.status,
                "status_age": (time.time() - self.status_time) if self.status_time else None,
                "log": [e for e in self.log if e["seq"] > since],
                "travel": self.saved["travel"],
                "measuring": sorted(self.pending_measure),
                "restore_note": self.restore_note,
                "margin": self.saved["margin"],
                "limits": {a: self.limits(a) for a in HOMING_AXES},
                "job": dict(self.job, running=self.job_running(), progress=self.progress),
                "stock": self.stock(),
                "program": self.program and self.program["summary"],
            }


class JobError(Exception):
    pass


def load_state():
    state = {"travel": {a: 0 for a in HOMING_AXES},
             "pos": {a: 0 for a in AXES},
             "homed": {a: False for a in AXES},
             "margin": DEFAULT_MARGIN,
             "stock": dict(DEFAULT_STOCK_IN),
             "clean": True,
             "microsteps": MICROSTEPS}
    try:
        saved = json.loads(STATE_FILE.read_text())
        for k in ("travel", "pos", "homed"):
            state[k].update({a: v for a, v in saved.get(k, {}).items() if a in state[k]})
        state["clean"] = bool(saved.get("clean", True))
        state["margin"] = int(saved.get("margin", DEFAULT_MARGIN))
        stock = saved.get("stock") or {}
        if all(isinstance(stock.get(k), (int, float)) and STOCK_MIN_IN <= stock[k] <= STOCK_MAX_IN
               for k in DEFAULT_STOCK_IN):
            state["stock"] = {k: float(stock[k]) for k in DEFAULT_STOCK_IN}
        # Saved in a different microstep setting (files from before microstepping have
        # none, i.e. full steps): rescale so travel and positions keep their meaning.
        was = int(saved.get("microsteps", 1))
        if was != MICROSTEPS:
            f = MICROSTEPS / was
            for k in ("travel", "pos"):
                state[k] = {a: round(v * f) for a, v in state[k].items()}
            state["margin"] = round(state["margin"] * f)
            print(f"{STATE_FILE.name}: converted from 1/{was} to 1/{MICROSTEPS} microstepping")
    except FileNotFoundError:
        pass
    except (ValueError, OSError) as e:
        print(f"Ignoring unreadable {STATE_FILE.name}: {e}")
    return state


def save_state(state):
    tmp = STATE_FILE.with_suffix(".tmp")
    tmp.write_text(json.dumps({**state, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
    tmp.replace(STATE_FILE)   # atomic: a crash never leaves a half-written file


def find_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid in KNOWN_VIDS:
            return p.device
    return ports[0].device if len(ports) == 1 else None


machine = Machine()
app = Flask(__name__, static_folder=None)


@app.get("/")
def index():
    return send_from_directory(STATIC_DIR, "index.html")


@app.get("/slicer")
def slicer_page():
    return send_from_directory(STATIC_DIR, "slicer.html")


@app.get("/guide")
def guide_page():
    return send_from_directory(STATIC_DIR, "guide.html")


@app.get("/README.md")
def readme():
    # The repo README, rendered by the guide page.
    return send_from_directory(Path(__file__).parent.parent, "README.md", mimetype="text/plain")


@app.get("/static/<path:path>")
def static_files(path):
    return send_from_directory(STATIC_DIR, path)


@app.get("/api/machine")
def api_machine():
    """Machine geometry in inches, for the 3D preview and simulator."""
    lim = {a: machine.limits(a) for a in HOMING_AXES}
    spi = STEPS_PER_IN
    out = {
        "plate_centre_x_in": PLATE_CENTRE_X_IN,
        "plate_top_z_in": PLATE_TOP_Z_IN,
        "stock": machine.stock(),
        "stock_limits_in": [STOCK_MIN_IN, STOCK_MAX_IN],
        "placement_tol_in": STOCK_PLACEMENT_TOL_IN,
        "spi": spi,
        "steps_per_rev": STEPS_PER_REV_A,
        "cut_speed": CUT_SPEED,
        "travel_speed": TRAVEL_SPEED,
        "travel_in": {a: machine.saved["travel"].get(a, 0) / spi[a] for a in HOMING_AXES},
        "limits_in": {a: [v / spi[a] for v in lim[a]] if lim[a] else None for a in HOMING_AXES},
        "measured": all(lim.values()),
    }
    if out["measured"]:
        m = machine.machine_params()
        out["z_low_in"] = m["z_low_steps"] / spi["Z"]
        out["cut_height_in"] = m["cut_height_in"]
    return jsonify(out)


@app.get("/api/state")
def api_state():
    return jsonify(machine.snapshot(request.args.get("since", 0, type=int)))


@app.get("/api/ports")
def api_ports():
    return jsonify([
        {"device": p.device, "description": p.description, "likely": p.vid in KNOWN_VIDS}
        for p in serial.tools.list_ports.comports()
    ])


@app.post("/api/connect")
def api_connect():
    port = (request.get_json(silent=True) or {}).get("port") or find_port()
    if not port:
        return jsonify(ok=False, error="no serial port found"), 400
    ok = machine.connect(port)
    return jsonify(ok=ok, port=port, error=machine.error), (200 if ok else 500)


@app.post("/api/disconnect")
def api_disconnect():
    machine.disconnect()
    return jsonify(ok=True)


@app.post("/api/cmd")
def api_cmd():
    data = request.get_json(silent=True) or {}
    cmds = data.get("cmds") or [data.get("cmd", "")]
    for cmd in cmds:
        cmd = str(cmd).strip().upper()
        if not COMMAND_RE.match(cmd):
            return jsonify(ok=False, error=f"rejected command: {cmd!r}"), 400
        if cmd == "S":
            machine.abort_job("stopped by user")
        ok, err = machine.send(cmd)
        if not ok:
            return jsonify(ok=False, error=err), 503
    return jsonify(ok=True)


@app.post("/api/measure")
def api_measure():
    data = request.get_json(silent=True) or {}
    ax = str(data.get("axis", "")).upper()
    if ax not in HOMING_AXES:
        return jsonify(ok=False, error="axis must be X or Z"), 400
    speed = data.get("speed")             # seek speed, steps/s (panel sends its Go speed)
    if speed is not None and (not isinstance(speed, int) or not 1 <= speed <= 99999):
        return jsonify(ok=False, error="speed must be 1-99999 steps/s"), 400
    ok, err = machine.measure(ax, speed)
    return jsonify(ok=ok, error=err), (200 if ok else 503)


@app.post("/api/travel")
def api_travel():
    data = request.get_json(silent=True) or {}
    ax = str(data.get("axis", "")).upper()
    steps = data.get("steps")
    if ax not in HOMING_AXES or not isinstance(steps, int) or steps < 0:
        return jsonify(ok=False, error="need axis X/Z and steps >= 0"), 400
    ok, err = machine.set_travel(ax, steps)
    return jsonify(ok=ok, error=err), (200 if ok else 503)


@app.post("/api/margin")
def api_margin():
    steps = (request.get_json(silent=True) or {}).get("steps")
    if not isinstance(steps, int) or not 0 <= steps <= 500 * MICROSTEPS:
        return jsonify(ok=False, error=f"margin must be 0-{500 * MICROSTEPS} steps"), 400
    machine.set_margin(steps)
    return jsonify(ok=True)


def _form_float(name, default):
    try:
        return float(request.form.get(name, default))
    except ValueError:
        raise gcode.GcodeError(f"{name} must be a number")


@app.post("/api/slice")
def api_slice():
    f = request.files.get("stl")
    if not f:
        return jsonify(ok=False, error="no STL file"), 400
    if not all(machine.limits(a) for a in HOMING_AXES):
        return jsonify(ok=False, error="measure X and Z travel first"), 409
    try:
        plan = slicer.plan_cut(
            f.read(), machine=machine.machine_params(),
            units=request.form.get("units", "mm"),
            scale=_form_float("scale", 1), fit=request.form.get("fit") == "1",
            passes=int(_form_float("passes", 40)), kerf_in=_form_float("kerf", 0.03),
            offcut_pause_in=0.3 if request.form.get("offcut_pause", "1") == "1" else 0,
            part_off=request.form.get("part_off", "1") == "1")
    except (ValueError, KeyError) as e:
        return jsonify(ok=False, error=str(e)), 400
    summary = {k: v for k, v in plan.items() if k != "pass_list"}
    if not plan["ok"]:
        return jsonify(ok=False, error=" ".join(plan["errors"]), plan=summary), 400
    name = Path(f.filename or "part.stl").stem
    text = gcode.to_gcode(plan, machine.machine_params(), name)
    JOBS_DIR.mkdir(exist_ok=True)
    (JOBS_DIR / f"{name}.gcode").write_text(text)
    summary = machine.load_program(f"{name}.gcode", text, summary)
    return jsonify(ok=True, program=summary)


@app.post("/api/gcode")
def api_gcode():
    f = request.files.get("file")
    if not f:
        return jsonify(ok=False, error="no file"), 400
    try:
        summary = machine.load_program(f.filename or "program.gcode",
                                       f.read().decode("utf-8", errors="replace"))
    except gcode.GcodeError as e:
        return jsonify(ok=False, error=str(e)), 400
    return jsonify(ok=True, program=summary)


@app.get("/api/program.gcode")
def api_program_download():
    if not machine.program:
        return jsonify(ok=False, error="no program loaded"), 404
    return Response(machine.program["text"], mimetype="text/plain",
                    headers={"Content-Disposition": f"attachment; filename={machine.program['name']}"})


@app.post("/api/stock")
def api_stock():
    body = request.get_json(silent=True) or {}
    ok, err = machine.set_stock(body.get("w"), body.get("d"), body.get("h"))
    return jsonify(ok=ok, error=err, stock=machine.stock()), (200 if ok else 400)


@app.post("/api/job/<action>")
def api_job(action):
    if action == "start":
        speeds = (request.get_json(silent=True) or {}).get("speeds") or {}
        if not isinstance(speeds, dict) or not all(
                isinstance(speeds.get(a), int) and 1 <= speeds[a] <= 99999 for a in speeds if a in HOMING_AXES):
            return jsonify(ok=False, error="speeds must be 1-99999 steps/s"), 400
        ok, err = machine.start_job(speeds)
    elif action == "cut":
        ok, err = machine.start_cut()
    elif action == "confirm":
        ok, err = machine.confirm_stock()
    elif action == "abort":
        machine.abort_job("aborted by user")
        machine.send("S")
        ok, err = True, None
    else:
        return jsonify(ok=False, error="unknown action"), 404
    return jsonify(ok=ok, error=err), (200 if ok else 409)


def main():
    ap = argparse.ArgumentParser(description="Foam CNC control server")
    ap.add_argument("--port", help="serial port, e.g. COM6 (default: auto-detect)")
    ap.add_argument("--host", default="127.0.0.1",
                    help="address to serve on; 0.0.0.0 exposes motor control to your network with no login")
    ap.add_argument("--http-port", type=int, default=5051)
    ap.add_argument("--autostart", action="store_true",
                    help="run the start-up job (home, load position, wait for stock) once the board is ready")
    args = ap.parse_args()
    machine.autostart = args.autostart

    port = args.port or find_port()
    if port:
        machine.connect(port)
    else:
        print("No serial port found; pick one in the web page.")

    print(f"Open http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.http_port}")
    app.run(host=args.host, port=args.http_port, threaded=True, use_reloader=False)


if __name__ == "__main__":
    main()
