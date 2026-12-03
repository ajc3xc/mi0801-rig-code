#!/usr/bin/env python3
"""Live thermal view for aiming the rig (Waveshare MI0801 HAT on a Raspberry Pi 5).

Runs on the Pi desktop. The camera is set up as in log_once.py, then streamed at
about 13 pictures a second with the sensor's time filter off, so it responds
quickly (the setting is put back on closing). Close the window (or press Q)
before running any logger or sensor check, because only one program can use the
camera at a time.

The same picture is served at http://127.0.0.1:8765 on the Pi only. To watch it
on another computer without screen-sharing delay, forward that port over SSH.
The page also shows what camera_run.py is doing (read from its run folder, never
written), with the water probe and camera temperatures. /status is plain text that
camera_run.py and settle_record.py parse; the page's own data is at /state.
This server closes with the program, so during a recording an open page can only
say that it lost the connection, and a newly opened one cannot load.

Keys:  M mirror   F flip   R rotate   L lock colours   S save picture   Q quit
"""
import argparse
import collections
import csv
import datetime
import fcntl
import glob
import http.server
import json
import logging
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
import tkinter as tk

import cv2
import numpy as np
from PIL import Image, ImageTk

HOME = os.path.expanduser("~")
sys.path.insert(0, HOME + "/thermal/waveshare_hat/src2/pysenxor-master")
PIXI_PYTHON = HOME + "/thermal/env/.pixi/envs/default/bin/python"   # has the VL53L1X library
CAPTURES = HOME + "/thermal/captures"
RUNS = HOME + "/thermal/camera_runs"       # camera_run.py's run folders, only ever read

# for the web page's run banner; the first line below repeats numbers in camera_run.py (the tests compare them)
CHIP_LIMIT_C, HEATER_ON_C, FOG_BELOW_CHIP_C = 70.0, 40.0, 7.0
HEATER_OFF_C = 38.5              # camera_run.py's top chip temperature with the resistors off (a plan may raise it)
CHIP_WRONG_S, CHIP_WRONG_WAY_C = 600, 1.0   # when a chip still out of range is worth a look at the resistors
AUTO_NOTE_S = 180                # after an automatic start: how long a pending wand setting is mentioned
RECORD_EARLIEST_S = 55           # camera_run.py records no earlier than 60 s after settling starts
FOG_SHOWN_S = 360                # without a fresh air reading: a fog warning is repeated every 5 minutes
SETTLE_LINE_S = 80               # settling lines come about once a minute
RECORD_FPS, REOPEN_S = 6.5, 8    # still_scene.py's frame rate; seconds to close and reopen the live view around it
PROBE_STALE_S = 10
TAIL_BYTES = 128 * 1024          # how much of the end of a run file is read
EVENT_START = re.compile(r"(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d),(.*)$")

# Nominal lens angles, Waveshare spec table for the 80x62 "45 degree" HAT: 55 / 44 / 35 (D/H/V).
HFOV_DEG, VFOV_DEG = 44.0, 35.0
BOX_W, BOX_H = 720, 560          # largest picture that fits the Pi's 1284x684 desktop
BAR_H = 26
PANEL_W = 350                    # width of the text column
EDGE = 6                         # width in pixels of the edge strips compared with the centre
MIN_SPAN_C = 4.0                 # narrowest colour scale, so an even surface looks even
TOL_MM = 10
CS_DELAY = 0.0001
FPS = 13                         # the sensor rounds this to 12.75 a second
WINDOW_GAP_S = 0.14              # redraw the window about 7 times a second, to spare screen sharing
OTHER_CAMERA_SCRIPTS = (
    "log_once.py", "heater_ab_log", "die_monitor", "run_adaptive", "sensor_check.py",
    "thermal_video.py", "thermal_capture.py", "thermal_probe", "burst_frames.py",
    "debug_frames.py", "read_one_frame.py", "log_module_temp.py", "steady_record.py",
    "differential_test.py", "stream_spi.py", "cooler_run", "thermal_live.py",
)

DISTANCE_CODE = """
import signal, time, VL53L1X
stop = []
signal.signal(signal.SIGTERM, lambda *a: stop.append(1))   # a flag: raising here can be swallowed
t = VL53L1X.VL53L1X(i2c_bus=1, i2c_address=0x29)
t.open()
t.start_ranging(2)
try:
    while not stop:
        time.sleep(0.2)
        print(t.get_distance(), flush=True)
finally:
    t.stop_ranging()
    t.close()
"""


def log(*parts):
    try:
        print(*parts, flush=True)
    except OSError:                           # a lost terminal must never stop the program
        pass


def camera_users():
    """Names of other running scripts that read the camera."""
    mine = {os.getpid(), os.getppid()}
    found = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid) in mine:
            continue
        try:
            with open("/proc/%s/cmdline" % pid, "rb") as fh:
                argv = [a.decode(errors="replace") for a in fh.read().split(b"\0") if a]
        except OSError:
            continue
        if not argv:
            continue
        program = os.path.basename(argv[0])
        if not (program.startswith("python") or program in ("bash", "sh")):
            continue
        if "-c" in argv[1:]:                  # an inline command that only mentions a script name
            continue
        script = next((a for a in argv[1:] if not a.startswith("-")), "")
        if script.endswith((".py", ".sh")) and os.path.basename(script).startswith(OTHER_CAMERA_SCRIPTS):
            found.append("%s (pid %s)" % (os.path.basename(script), pid))
    return found


class Camera(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.frame = None
        self.die = None
        self.seq = 0
        self.bad = 0
        self.error = None

    def latest(self):
        with self.lock:
            return self.seq, self.frame, self.die

    def run(self):
        try:
            self._stream()
        except Exception as exc:                       # shown in the window
            self.error = "%s: %s" % (type(exc).__name__, exc)
            log("camera stopped:", self.error)

    def _stream(self):
        from gpiozero import DigitalInputDevice, DigitalOutputDevice
        from smbus import SMBus
        from spidev import SpiDev
        import senxor.mi48 as m48
        m48.SENXOR_NAME[5] = "MI0801 (type 5, assumed)"   # same table entries as log_once.py
        m48.FPA_SHAPE[5] = (80, 62)
        from senxor.interfaces import I2C_Interface, SPI_Interface

        i2c = I2C_Interface(SMBus(1), 0x40)
        spi = SPI_Interface(SpiDev(0, 0), xfer_size=160)
        spi.device.mode = 0b00
        spi.device.max_speed_hz = 31200000
        spi.device.bits_per_word = 8
        spi.device.lsbfirst = False
        spi.cshigh = True
        spi.no_cs = True
        cs_n = DigitalOutputDevice("BCM7", active_high=False, initial_value=False)
        reset_n = DigitalOutputDevice("BCM23", active_high=False, initial_value=True)
        data_ready = DigitalInputDevice("BCM24", pull_up=False)

        def reset():
            reset_n.on()
            time.sleep(0.00005)
            reset_n.off()
            time.sleep(0.05)

        mi48 = m48.MI48([i2c, spi], data_ready=data_ready, reset_handler=reset)
        mi48.set_fps(FPS)
        mi48.parse_header = True
        streaming = True
        missed = bad_run = 0
        saved_filter = None
        try:
            saved_filter = mi48.regread("FILTER_CTRL")
            mi48.regwrite("FILTER_CTRL", 0x00)         # time filter off: less lag while aiming
            mi48.start(stream=True, with_header=True)
            while not self.stop_event.is_set():
                if not streaming:
                    mi48.start(stream=False, with_header=True)
                if not data_ready.wait_for_active(timeout=2.0):
                    missed += 1
                    if missed >= 3:
                        raise RuntimeError("the camera sent no frame for 6 s")
                    mi48.stop_capture()
                    if streaming:
                        mi48.start(stream=True, with_header=True)
                    continue
                cs_n.on()
                time.sleep(CS_DELAY)
                try:
                    data, header = mi48.read()
                finally:
                    time.sleep(CS_DELAY)
                    cs_n.off()
                data_ready.wait_for_inactive(timeout=0.3)       # else the same signal is read twice
                if not streaming:
                    mi48.stop_capture()
                if data is None or mi48.crc_error or float(np.max(data)) < -100:
                    self.bad += 1
                    bad_run += 1
                    if streaming and bad_run >= 15:        # fall back to single frames, as log_once.py does
                        log("stream frames unreadable, switching to single frames")
                        mi48.stop_capture()
                        streaming = False
                    if bad_run >= 60:
                        raise RuntimeError("60 unreadable frames in a row")
                    continue
                missed = bad_run = 0
                image = data.reshape(mi48.fpa_shape, order="F").T.astype(np.float32)
                with self.lock:
                    self.frame = image
                    self.die = header.get("senxor_temperature") if header else None
                    self.seq += 1
        finally:
            try:
                mode = mi48.stop_capture(poll_timeout=0.05, stop_timeout=0.8)
                capturing = mode is None or bool(mode & 0x03)    # 0x01 single frame, 0x02 stream
            except Exception as exc:
                log("stop failed:", exc)
                capturing = True
            if capturing:
                log("camera did not confirm the stop; resetting it")
                reset()                                          # the same pulse every start-up uses
            elif saved_filter is not None:
                try:
                    mi48.regwrite("FILTER_CTRL", saved_filter)
                except Exception as exc:
                    log("time filter not put back:", exc)
            try:
                mi48.stop(poll_timeout=0.05, stop_timeout=0.3)   # closes the buses
            except Exception as exc:
                log("close failed:", exc)


class Distance(threading.Thread):
    """Reads the VL53L1X in a helper process (its library lives in the pixi environment)."""

    def __init__(self):
        super().__init__(daemon=True)
        self.readings = collections.deque(maxlen=10)
        self.proc = None
        self.failed = False

    def stopped(self):
        return self.failed or (self.proc is not None and self.proc.poll() is not None)

    def run(self):
        try:
            self.proc = subprocess.Popen([PIXI_PYTHON, "-u", "-c", DISTANCE_CODE], text=True,
                                         stdout=subprocess.PIPE)
        except OSError as exc:
            log("distance sensor helper not started:", exc)
            self.failed = True
            return
        for line in self.proc.stdout:
            try:
                mm = int(line)
            except ValueError:
                continue
            if 0 < mm < 4000:
                self.readings.append((time.monotonic(), mm))

    def value(self):
        now = time.monotonic()
        recent = [mm for t, mm in list(self.readings) if now - t < 2.5]
        return statistics.median(recent) if recent else None

    def close(self):
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.proc.kill()


# ---- what the run is doing, for the web page: read from camera_run.py's files, which are never written here

def tail_lines(path, limit=TAIL_BYTES):
    """The complete lines in the last `limit` bytes of a file; [] if there is no readable ordinary file."""
    try:
        if not os.path.isfile(path):                   # a pipe or device could block the reader
            return []
        with open(path, "rb") as fh:
            size = fh.seek(0, os.SEEK_END)
            start = max(0, size - limit)
            fh.seek(start)
            data = fh.read(limit)
    except OSError:
        return []
    lines = data.decode("utf-8", "replace").split("\n")[:-1]     # the last piece is empty or still being written
    return [line.rstrip("\r") for line in (lines[1:] if start else lines)]       # a cut first line is dropped


def read_events(path):
    """[(unix time, message)] from the end of events.csv. A message may run over several lines."""
    events = []
    for line in tail_lines(path):
        found = EVENT_START.match(line)
        if found:
            try:
                when = time.mktime(time.strptime(found.group(1), "%Y-%m-%dT%H:%M:%S"))
            except (ValueError, OverflowError):
                continue
            events.append([when, found.group(2)])
        elif events:
            events[-1][1] += "\n" + line
    for event in events:
        text = event[1]
        if text.startswith('"'):                       # as the csv module quotes it
            text = (text[1:-1] if text.endswith('"') else text[1:]).replace('""', '"')
        event[1] = text
    return [tuple(event) for event in events]


def newest_probe(path):
    """(unix time, calibrated C, fault code) of the last complete row of probe_all.csv, or None."""
    for line in reversed(tail_lines(path, 4096)):
        field = line.split(",", 3)
        try:
            when, value, fault = float(field[0]), float(field[1]), field[2]
        except (ValueError, IndexError):
            continue
        if math.isfinite(when) and math.isfinite(value):
            return when, value, fault
    return None


def newest_dew_point(path):
    """(unix time, dew point C) of the last complete row of air.csv, or None."""
    for line in reversed(tail_lines(path, 1024)):
        try:
            when, _, _, dew = (float(field) for field in line.split(","))
        except ValueError:
            continue
        return when, dew
    return None


def find_camera_run(proc="/proc"):
    """The arguments of a running camera_run.py (script first), [] if none runs, None if that cannot be told."""
    try:
        pids = os.listdir(proc)
    except OSError:
        return None
    for pid in pids:
        if not pid.isdigit():
            continue
        try:
            with open("%s/%s/cmdline" % (proc, pid), "rb") as fh:
                argv = [a.decode(errors="replace") for a in fh.read().split(b"\0") if a]
        except OSError:
            continue
        if not argv or not os.path.basename(argv[0]).startswith("python") or "-c" in argv:
            continue
        at = next((i for i in range(1, len(argv)) if not argv[i].startswith("-")), None)
        if at and os.path.basename(argv[at]) == "camera_run.py" and "--lights-test" not in argv:
            return argv[at:]
    return []


def run_folder(runs, argv=None):
    """The folder a running program was told to resume, else the one whose events.csv was written last."""
    if argv and "--resume" in argv[:-1]:
        named = argv[argv.index("--resume") + 1]
        for folder in (named, runs + "/" + os.path.basename(named.rstrip("/"))):
            if os.path.isfile(folder + "/events.csv"):
                return folder
    found = []
    for path in glob.glob(glob.escape(runs) + "/*/events.csv"):
        try:
            found.append((os.path.getmtime(path), os.path.dirname(path)))
        except OSError:
            pass
    return max(found)[1] if found else None


def newest_plan(folder):
    """The newest readable plan copy in a run folder (plan.json, then plan_<date_time>.json), or []."""
    for path in sorted(glob.glob(glob.escape(folder) + "/plan*.json"), reverse=True):
        try:
            if not os.path.isfile(path):
                continue
            with open(path, errors="replace") as fh:
                plan = json.loads(fh.read(TAIL_BYTES))
        except (OSError, ValueError):
            continue
        if isinstance(plan, list) and all(isinstance(p, dict) and "name" in p for p in plan):
            return plan
    return []


def done_points(folder):
    """(names saved or skipped, wanted water C of the last saved point or None)."""
    done, last_water = set(), None
    for row in csv.reader(tail_lines(folder + "/points.csv")):
        if len(row) > 4 and row[0] != "time":
            done.add(row[1])
            try:
                last_water = float(row[4])
            except ValueError:
                pass
    done.update(row[0] for row in csv.reader(tail_lines(folder + "/skipped.csv")) if row and row[0] != "name")
    return done, last_water


def follow(events):
    """Where the run stands after these messages (every message camera_run.py writes is a known start)."""
    # overheated: from a TOO HOT until a settling starts (cool) or the program restarts; only BOOT starts anything
    # chips: (time, C) of this settling's lines; wrong_since: first line of the present out-of-range stretch
    # auto, by_itself: an automatic start just announced, and when the settling it began started
    # turn_name, again: the step of the last YOUR TURN, and whether the present one repeats it
    at = dict(phase=None, name=None, when=None, text="", began=None, settle=None, hot=False, overheated=False,
              heat=None, fog=None, fog_text=None, board=None, restarted=None, frames=None, chips=[],
              wrong_since=None, auto=None, by_itself=None, turn_name=None, again=False)
    for when, text in events:
        named = re.match(r"(?:YOUR TURN|PROBLEM|SAVED) \[(\w+)\]|LATE CHECK for (\w+)", text)
        if text.startswith("run folder "):             # a new start: nothing earlier is still true
            at.update(phase="starting", name=None, began=None, settle=None, hot=False, overheated=False,
                      heat=None, fog=None, fog_text=None, board=None, frames=None, chips=[], wrong_since=None,
                      auto=None, by_itself=None, turn_name=None, again=False)
        elif text.startswith("ORANGE:"):
            at.update(phase="start", name=None)        # a step named before (a late lens check) is over
        elif text.startswith("YOUR TURN ["):
            step = named.group(1) if named else None
            at.update(phase="turn", again=step == at["turn_name"], turn_name=step)
        elif text.startswith("hands off: settling"):
            started = at["auto"] is not None and when - at["auto"] <= 10
            at.update(phase="settling", began=when, settle=None, fog=None, fog_text=None, chips=[],
                      wrong_since=None, auto=None, by_itself=when if started else None,
                      overheated=at["overheated"] and at["hot"])   # still hot: it ends in a PROBLEM at once
        elif text.startswith("settling: "):
            if at["phase"] != "settling":              # the start is further back than what was read
                at.update(phase="settling", began=None, chips=[], wrong_since=None, by_itself=None)
            at["settle"] = (when, text)
            chip = re.search(r", chip (-?[0-9]+(?:\.[0-9]+)?) \(", text)
            if chip:
                at["chips"].append((when, float(chip.group(1))))
            if "(wrong for heater" not in text:
                at["wrong_since"] = None
            elif at["wrong_since"] is None:
                at["wrong_since"] = when
        elif text.startswith("PROBLEM ["):
            at["phase"] = "problem"
        elif text.startswith("SAVED ["):
            at["phase"] = "saved"
        elif text.startswith("LOOK AT THE LENS"):
            at["phase"] = "lens"
        elif text.startswith("LATE CHECK for "):
            at["phase"] = "late_lens"
        elif text.startswith(("lens after ", "cancelled;")) or (
                text.startswith("skipped ") and not text.startswith("skipped earlier")):
            at["phase"] = "between"
        elif text.startswith("run finished"):
            at["phase"] = "finished"
        else:                                          # messages that leave the step where it is
            if text.startswith("settings "):           # how long this program records
                found = re.search(r'"frames": (\d+)', text)
                at["frames"] = int(found.group(1)) if found else None
            elif text.startswith("TOO HOT:"):
                at.update(hot=True, overheated=True, heat=(when, text))
            elif text.startswith("chip ") and "no longer too hot" in text:
                at.update(hot=False, heat=(when, text))
            elif text.startswith("chip temperature moved: settling started"):
                at["auto"] = when
            elif text.startswith("FOG WARNING:"):
                at.update(fog=when, fog_text=text)
            elif text.startswith(("board not answering", "that did not work", "LIGHTS NOT UPDATING")):
                at["board"] = text
            elif text.startswith("lights recovered"):
                at["board"] = None
            elif text.startswith("no chip temperature for"):
                at["restarted"] = when
            continue
        at.update(when=when, text=text)
        if named:
            at["name"] = named.group(1) or named.group(2)
    return at


def banner(key, colour, title, instruction, blink=False):
    return dict(key=key, colour=colour, title=title, instruction=instruction, blink=blink, recording_possible=False,
                recording_s=None)                       # how long the page would be cut off by a recording


def wand_number(point):
    """The Fahrenheit number to set on the wand for this step, from the step's own text, or None."""
    wand = re.search(r"Wand ([0-9.]+) F", (point or {}).get("do", ""))
    return wand.group(1) if wand else None


def wand_setting(point, message):
    """The wand setting the step asks for, else the wanted water temperature."""
    wand = re.search(r"Wand ([0-9.]+) F", point.get("do", "") or message)
    return "wand %s F" % wand.group(1) if wand else "water %s C" % point.get("water_c")


def your_turn(point, plan, done, last_water, chip, message, again=False):
    """The banner for YOUR TURN, in the colour camera_run.py gives the light. `again`: this step had a turn
    before (cancel or problem), so the temperature was probably raised then."""
    if point is None:
        return banner("turn", "blue", "YOUR TURN", "Follow the step text, then press BOOT")
    if point.get("kind") == "ice":
        return banner("turn", "blue", "YOUR TURN: ICE CHECK",
                      "Follow the step text in order (wand off first) - probe into ice water - press BOOT")
    heater, water = point.get("heater", "any"), point.get("water_c")
    setting = wand_setting(point, message)
    if last_water is None:                             # nothing saved yet: compare with the step before in the plan
        before = plan[:plan.index(point)]
        last_water = before[-1].get("water_c") if before else None
    warmer = water is not None and last_water is not None and water > last_water + 0.05

    def title(otherwise):
        return "YOUR TURN: INCREASE TEMPERATURE" if warmer and not again else otherwise

    auto = "starts by itself" in message
    if heater == "off":
        return banner("turn", "blue", title("YOUR TURN: RESISTORS OFF"),
                      "RESISTORS OFF - set %s - press BOOT (hold 3 s = resistors on only)" % setting)
    if heater != "on":
        return banner("turn", "blue", title("YOUR TURN"), "Set %s - press BOOT" % setting)
    unread = chip is None                              # camera_run.py then goes by its last reading
    off_now = not unread and chip < HEATER_ON_C
    if not any(p.get("kind") == "camera" and p.get("heater") == "off" and p["name"] not in done for p in plan):
        plug = (" (plug in once: board dry, ground first, then 5 V)" if off_now else
                " (chip not read, check the resistors)" if unread else "")
        return banner("turn", "purple", title("YOUR TURN: RESISTORS STAY ON"),
                      "Set %s - resistors stay IN%s - %s" % (
                          setting, plug,
                          "starts by itself or press BOOT" if auto and not warmer and not unread else "press BOOT"))
    if unread:
        return banner("turn", "yellow", title("YOUR TURN: CHECK THE RESISTORS"),
                      "Set %s - this step has the resistors ON - chip not read, check the resistors and the rig "
                      "light - press BOOT" % setting)
    if off_now:
        if auto and not warmer:
            how = "Plug in (board dry, ground first, then 5 V) - %s unchanged - starts by itself or press BOOT" % setting
        else:
            how = "FIRST set %s, then resistors ON (board dry, ground first, then 5 V) - press BOOT" % setting
        return banner("turn", "yellow", "YOUR TURN: TURN RESISTORS ON", how)
    return banner("turn", "yellow", title("YOUR TURN: PRESS BOOT"), "RESISTORS ON - set %s - press BOOT" % setting)


def after_overheat(turn, point, message):
    """A YOUR TURN after TOO HOT: nothing starts by itself, whatever the message written before it said.
    The colour stays the turn's, as on the rig light."""
    step = ""
    if point and point.get("kind") == "camera" and point.get("heater") in ("on", "off"):
        step = " This step: %s, resistors %s%s." % (
            wand_setting(point, message), point["heater"].upper(),
            " (hold 3 s = resistors on only)" if point["heater"] == "off" else "")
    return banner("overheated", turn["colour"], "IT OVERHEATED - CHECK THE RIG, THEN PRESS BOOT",
                  "The camera chip reached 70 C. Only a BOOT press starts anything now." + step)


def fog_action(point, phase):
    """What camera_run.py's fog warning and RUN_SHEET.md ask for at this step."""
    heater = point.get("heater") if point else None
    stop = "Drops or water: STOP steps."
    if phase in ("lens", "late_lens"):
        return stop + " Fogged: hold BOOT 3 s once to answer the lens question."
    if heater == "off":
        if phase == "settling":
            return stop + (" Faint haze, board dry: hold BOOT 3 s once, plug resistors in (ground first, then 5 V), "
                           "hold 3 s once at the off turn.")
        return stop + (" Faint haze, board dry: plug resistors in (ground first, then 5 V), hold BOOT 3 s once at %s "
                       "resistors-off YOUR TURN." % ("this" if phase == "turn" else "the next"))
    if heater == "on":
        return "Do not hold BOOT. " + stop
    return stop


def chip_words(at, point, line):
    """The settling instruction while the chip is not in the step's range, which is normal for some minutes
    after the resistors were switched."""
    if "chip unknown" in line:
        return "HANDS OFF - no chip temperature: check the live picture"
    found = re.search(r"chip (-?[0-9]+(?:\.[0-9]+)?) \(wrong for heater (\w+)\)", line)
    if not found:
        return "HANDS OFF - chip not in range yet"
    chip, heater = float(found.group(1)), found.group(2)
    seen = [c for _, c in at["chips"]] or [chip]
    if heater == "on":
        needs, wrong_way = "at least %g C" % HEATER_ON_C, max(seen) - chip >= CHIP_WRONG_WAY_C
    else:
        top = point.get("chip_max", HEATER_OFF_C) if point else HEATER_OFF_C
        needs, wrong_way = "at most %s C" % top, chip - min(seen) >= CHIP_WRONG_WAY_C
    how = "HANDS OFF - chip %.1f C, not in range yet (needs %s)" % (chip, needs)
    late = at["wrong_since"] is not None and at["settle"][0] - at["wrong_since"] >= CHIP_WRONG_S - 5
    return how + (" - check the resistors" if late or wrong_way else "")


def run_state(events, plan, done, last_water, running, chip, now, air=None):
    """Banner, step and settling state. `running` is what find_camera_run returned, `chip` the live chip C or None,
    `air` what newest_dew_point returned."""
    at = follow(events)
    points = {p["name"]: p for p in plan}
    if at["name"] is None and at["phase"] in ("starting", "start"):     # no step is named yet: the next one due
        at["name"] = next((p["name"] for p in plan if p["name"] not in done), None)
    point = points.get(at["name"])
    kind = point.get("kind") if point else None
    phase, settle, warnings = at["phase"], None, []
    water = point.get("water_c") if point else None
    last = time.strftime("%d %b %H:%M", time.localtime(events[-1][0])) if events else None
    detail, detail_when = at["text"], at["when"]       # the message shown under the picture, and its own time
    if phase == "turn" and at["overheated"]:           # the turn's text may predate it and promise a start
        detail_when, detail = at["heat"]

    if phase == "settling" and at["settle"]:
        when, line = at["settle"]
        detail, detail_when = line, when
        wanted = re.search(r"\(wanted (-?[0-9.]+)\)", line)
        if water is None and wanted:
            water = float(wanted.group(1))
        settle = dict(water_ok="green (water) ON" in line,
                      camera_ok=("red (camera) ON" in line) if "red (camera)" in line else None,
                      age_s=now - when, off_target=bool(wanted),
                      wrong_chip="(wrong for heater" in line)
    if air and chip is not None and now - air[0] <= 60:       # camera_run.py's own rule for the blinking light
        fog = kind != "ice" and air[1] >= chip - FOG_BELOW_CHIP_C
    else:
        fog = at["fog"] is not None and now - at["fog"] <= FOG_SHOWN_S

    if (chip is not None and chip >= CHIP_LIMIT_C) or (at["hot"] and running):
        mode = banner("hot", "red", "TOO HOT - DO THE STOP STEPS",
                      "Wand off and unplugged - stop the program - lift camera and Pi off the water - "
                      "resistors out (5 V first) - lid on", True)
    elif phase == "finished":
        mode = banner("finished", "grey", "RUN FINISHED",
                      "Ended %s. Light off: nothing watches the camera temperature." % last)
    elif running is None:
        mode = banner("unknown", "grey", "CANNOT TELL IF THE RUN IS LIVE", "Look at the rig light. Last message %s." % last)
    elif not running:
        mode = banner("not_running", "grey", "RUN PROGRAM NOT RUNNING",
                      "NOT LIVE. Last message %s. Nothing watches the lights or BOOT." % last if last
                      else "No run was found.")
    elif phase in (None, "starting"):
        mode = banner("starting", "orange", "RUN PROGRAM STARTING", "Wait for the next instruction")
    elif phase == "start":
        mode = banner("start", "orange", "STARTED - PRESS BOOT",
                      "Press BOOT once. It records nothing and skips nothing.")
    elif phase == "turn":
        mode = your_turn(point, plan, done, last_water, chip, at["text"], at["again"])
        if at["overheated"]:
            mode = after_overheat(mode, point, at["text"])
    elif phase == "lens":
        mode = banner("lens", "blue", "YOUR TURN: LOOK AT THE LENS",
                      "Torch from the side. CLEAR: press BOOT. FOGGED: hold BOOT 3 s. Switch nothing before answering.")
    elif phase == "late_lens":
        mode = banner("lens", "blue", "YOUR TURN: LATE LENS CHECK",
                      "Haze or drops seen since that point, or now: hold BOOT 3 s. Otherwise press BOOT.")
    elif phase == "problem":
        reason = " ".join(re.sub(r"^PROBLEM \[\w+\]: |\s*Fix it, then press BOOT\.$", "", at["text"]).split())
        mode = banner("problem", "red", "PROBLEM - FIX IT, THEN PRESS BOOT",
                      reason if len(reason) <= 160 else reason[:157] + "...")
    elif phase == "saved":
        mode = banner("saved", "blue", "POINT SAVED", "Wait for the next instruction")
    elif phase == "between":
        mode = banner("between", "blue", "NEXT STEP COMING", "Wait a moment")
    elif kind == "ice" and settle and settle["age_s"] > SETTLE_LINE_S:
        # an ice point records with the live view open and writes nothing until it is saved
        mode = banner("recording", "white", "RECORDING (ICE CHECK)",
                      "HANDS OFF. Judged from the settling lines having stopped.")
    else:
        minutes = None if at["began"] is None else max(0, int((now - at["began"]) // 60))
        if settle and settle["wrong_chip"]:
            how = chip_words(at, point, at["settle"][1])
            if settle["off_target"]:
                how += "; water not at %.1f C yet" % water
        elif settle and settle["off_target"]:
            how = "HANDS OFF - water not at %.1f C yet (check the wand setting)" % water
        elif settle:
            how = "HANDS OFF - water %s, camera %s" % (
                "steady" if settle["water_ok"] else "not steady yet",
                "not checked" if settle["camera_ok"] is None else
                "steady" if settle["camera_ok"] else "not steady yet")
        else:
            how = "HANDS OFF"
        if minutes is not None:
            how += " - %d min so far (records once all stay steady, 1 min at least)" % minutes
        if at["by_itself"] is not None and now - at["by_itself"] <= AUTO_NOTE_S:
            how = ("Started by itself: a wand setting or resistor switch still pending? Do it now. Then: " + how)
        mode = banner("settling", "green", "WAITING FOR STABILITY", how)
        if fog:
            mode.update(colour="purple", blink=True, title="FOG WARNING - LOOK AT THE LENS",
                        instruction=fog_action(point, phase))

    live = bool(running) and phase != "finished"
    if live and phase == "settling":
        restarting = at["restarted"] is not None and now - at["restarted"] < 60
        # only a guess for a page that then loses the server: the last line and the live chip must allow it
        allowed = (settle is not None and settle["age_s"] <= 150 and not settle["off_target"]
                   and not settle["wrong_chip"] and chip is not None)
        mode["recording_possible"] = (allowed and kind != "ice" and not restarting and mode["key"] != "hot"
                                      and (at["began"] is None or now - at["began"] >= RECORD_EARLIEST_S))
        if at["frames"]:
            mode["recording_s"] = round(at["frames"] / RECORD_FPS + REOPEN_S)
        if settle and settle["age_s"] > 150 and mode["key"] != "recording":
            warnings.append("No settling line for %d min (normal for a moment just after a recording): the state "
                            "shown may be old." % (settle["age_s"] // 60))
    if live and at["overheated"] and mode["key"] not in ("hot", "overheated"):
        warnings.append("IT OVERHEATED (camera chip 70 C): check the rig before pressing BOOT. Nothing starts "
                        "by itself.")
    if live and fog:
        if not mode["title"].startswith("FOG"):
            warnings.append("FOG WARNING: look at the lens. " + fog_action(point, phase))
        if at["fog_text"] and now - at["fog"] <= FOG_SHOWN_S:     # the program's own words, under the picture
            detail += "\n\n" + at["fog_text"]
    if live and at["board"]:
        warnings.append("The rig light may be wrong: " + at["board"])
    shown = None if detail_when is None else time.strftime("%d %b %H:%M", time.localtime(detail_when))
    return dict(mode=mode, live=live, warnings=warnings, detail=detail, last_message=shown,
                step=dict(name=at["name"], water_wanted_c=water, wand_f=wand_number(point)),
                settle=settle if live and phase == "settling" else None)


def stability(folder, now):
    """Green or not for each recording condition, from camera_run.py's live.json: the same numbers the rig's
    small lights are judged from. Two main items: the water (PT100) and the camera's own heating (its chip).
    Camera minus probe is shown but not judged (it moves with camera noise). None if the file is missing, unreadable or older than 15 s
    (recording, or the program is not waiting)."""
    try:
        with open(folder + "/live.json") as f:
            d = json.load(f)
        if not -5 <= now - float(d["time"]) <= 15:
            return None
        if d["state"] == "RECORDING":                  # an ice point keeps writing the file while it records
            return dict(recording=True, settling=False, step=d["step"], items=[], green=0, total=0)
        items = []

        def add(key, title, ok, text, short=None):     # short: the note under the matching temperature tile
            items.append(dict(key=key, title=title, ok=ok, text=text, short=short or text))

        began = d["settling_since"]
        if d["hot"]:
            add("hot", "TOO HOT", False, "camera chip reached 70 C: follow the STOP steps")
        water, change, limit = d["water_c"], d["water_change_c"], d["water_limit_c"]
        add("water", "WATER STABLE (PT100)", None if change is None else abs(change) < limit,
            "measuring (needs 5 min of readings)" if change is None
            else "changed %.3f C in 4 min (limit %.2f)" % (abs(change), limit),
            "measuring (5 min)" if change is None else "%s: moved %.2f (max %.2f)" % (
                "stable" if abs(change) < limit else "not stable", abs(change), limit))
        if d["kind"] == "camera":
            quiet = water is None                      # no fresh probe reading: the red light is out too
            spread, limit = d["chip_spread_c"], d["chip_spread_limit_c"]
            minutes = d.get("chip_minutes", 4)
            steady = None if quiet or spread is None else spread < limit
            text = ("no fresh probe reading" if quiet else "measuring (needs %d min)" % minutes if spread is None
                    else "spread %.3f C over %d min (limit %.2f)" % (spread, minutes, limit))
            chip, low, high = d["chip_c"], d["chip_low_c"], d["chip_high_c"]
            inside = True
            if low is not None or high is not None:    # resistors on or off: the chip must also be in range, held
                needs = "at least %.1f" % low if low is not None else "at most %.1f" % high
                inside = None if chip is None else (low is None or chip >= low) and (high is None or chip <= high)
                since, hold = d["chip_since"], d["chip_hold_s"]
                held = 0 if since is None else max(0, now - since)
                if chip is None:
                    text += "; no chip reading"
                elif not inside:
                    text += "; %.2f C (needs %s)" % (chip, needs)
                elif began is not None and (since is None or held < hold):
                    text += "; %.2f C in range for %d of %d s needed to record" % (chip, held, hold)
                else:
                    text += "; %.2f C (needs %s)" % (chip, needs)
            elif chip is not None:
                text += "; %.2f C" % chip
            title = ("HEATING FINISHED (camera chip)" if low is not None else
                     "CAMERA COOLED AND SETTLED (chip)" if high is not None else "CAMERA CHIP STABLE")
            ok = False if steady is False or inside is False else True if steady and inside else None
            if d["hot"]:
                ok, short = False, "TOO HOT: STOP steps"
            elif inside is False:                      # say why it is orange before anything else
                short = "not yet: needs %s" % needs
            elif spread is None or quiet:
                short = ("in range; " if low is not None or high is not None else "") + "steady? needs %d min" % minutes
            elif steady is False:
                short = "not steady: spread %.2f (max %.2f)" % (spread, limit)
            elif ok is None:
                short = "no chip reading"
            else:
                short = "stable: spread %.2f (max %.2f)" % (spread, limit)
                if (low is not None or high is not None) and began is not None and (since is None or held < hold):
                    short += ", range %d of %d s" % (held, hold)
            add("heating", title, ok, text, short)
        wanted, tolerance = d["water_wanted_c"], d["water_tolerance_c"]
        if wanted is not None:
            add("target", "WATER AT TARGET", None if water is None else abs(water - wanted) <= tolerance,
                "no reading" if water is None else "%.2f C (wanted %.1f, within %.1f)" % (water, wanted, tolerance),
                "%s, %s" % (d["step"], "no reading" if water is None else
                            "at target" if abs(water - wanted) <= tolerance else "not at target"))
        if began is not None:
            gone, least = now - began, d["settle_min_s"]
            add("time", "TIME SETTLING", gone >= least, "%d min %02d s (at least %d min)" % (
                gone // 60, gone % 60, least // 60))
        since = d.get("ready_since")                   # everything a recording needs has looked right since then
        return dict(recording=False, settling=began is not None, step=d["step"], items=items,
                    ready_since=None if since is None else time.strftime("%H:%M", time.localtime(since)),
                    green=sum(i["ok"] is True for i in items), total=len(items))
    except (OSError, ValueError, KeyError, TypeError):
        return None


class RunWatch:
    """The run state and temperatures as JSON for the web page. Only reads files and /proc."""

    def __init__(self, runs=RUNS, proc="/proc", clock=time.time, keep_s=0.8):
        self.runs, self.proc, self.clock, self.keep_s = runs, proc, clock, keep_s
        self.server = "%.6f" % time.time()             # a new value tells the page the live view restarted
        self.made = None                               # (time, JSON bytes), shared by several open pages

    def press(self):
        """Ask the running camera_run.py for one short BOOT press (it reads <run folder>/press.txt and drops
        requests older than 5 s). False if no run program is running or the request could not be written."""
        running = find_camera_run(self.proc)
        folder = run_folder(self.runs, running) if running else None
        if not folder:
            return False
        try:
            with open(folder + "/press.txt.new", "w") as out:
                out.write("%.3f\n" % self.clock())
            os.replace(folder + "/press.txt.new", folder + "/press.txt")
        except OSError:
            return False
        return True

    def body(self, status):
        now = self.clock()
        made = self.made
        if made and 0 <= now - made[0] < self.keep_s:
            return made[1]
        try:
            body = json.dumps(self.state(status, now), allow_nan=False).encode()
        except Exception as exc:                       # the page must get an answer whatever a file holds
            body = json.dumps(dict(
                server=self.server, live=False, warnings=[], detail="", last_message=None, settle=None,
                step=dict(name=None, water_wanted_c=None, wand_f=None), probe=None, camera=None, difference_c=None,
                mode=banner("unknown", "grey", "MODE UNKNOWN", "The run files could not be read (%s). Look at "
                            "the rig light." % type(exc).__name__))).encode()
        self.made = (now, body)
        return body

    def state(self, status, now):
        stale = "CAMERA STOPPED" in status or "Picture frozen" in status
        centre = re.search(r"Centre box: (-?[0-9.]+) C", status)
        chip = re.search(r"Camera chip: ([0-9.]+) C", status)
        camera = dict(centre_c=float(centre.group(1)) if centre else None,
                      chip_c=float(chip.group(1)) if chip else None, stale=stale)
        running = find_camera_run(self.proc)
        folder = run_folder(self.runs, running)
        events, plan, done, last_water, row, air = [], [], set(), None, None, None
        if folder:
            events = read_events(folder + "/events.csv")
            plan = newest_plan(folder)
            done, last_water = done_points(folder)
            row = newest_probe(folder + "/probe_all.csv")
            air = newest_dew_point(folder + "/air.csv")
        state = run_state(events, plan, done, last_water, running, None if stale else camera["chip_c"], now, air)
        probe = difference = None
        if row:
            age = now - row[0]
            probe = dict(c=row[1], age_s=age, fault=row[2], stale=age > PROBE_STALE_S or row[2] != "00")
            if not probe["stale"] and not stale and camera["centre_c"] is not None:
                difference = camera["centre_c"] - row[1]
        if state["live"] and (probe is None or probe["stale"]):
            state["warnings"].append("PT100 probe: no good reading in the last %d s." % PROBE_STALE_S)
        state.update(server=self.server, run=os.path.basename(folder) if folder else None,
                     camera=camera, probe=probe, difference_c=difference,
                     stability=stability(folder, now) if folder and state["live"] else None)
        return state


PAGE = b"""<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Thermal live view</title>
<style>
body { margin:0; padding:6px 10px; background:#15171a; color:#e8e8e8; font-family:sans-serif }
#banner { border:2px solid #888; border-radius:8px; padding:3px 8px; text-align:center }
#title { font-size:clamp(17px,2.9vw,30px); font-weight:900; line-height:1.15 }
#how { font-size:clamp(12px,1.6vw,16px); font-weight:700; margin-top:1px }
.orange { background:#ff7a00; color:#000 } .blue { background:#1455d9; color:#fff }
.yellow { background:#ffe100; color:#000 } .purple { background:#8a1fb0; color:#fff }
.green { background:#12823b; color:#fff } .white { background:#fff; color:#000 }
.red { background:#d00000; color:#fff } .grey { background:#454a52; color:#fff }
.blink { animation:blink 1s steps(1) infinite } @keyframes blink { 50% { filter:brightness(.45) } }
#warn { color:#ffc94d; font-weight:700; font-size:13px; white-space:pre-wrap; margin:3px 0 }
#cols { display:flex; flex-wrap:wrap; gap:16px; align-items:flex-start }
#left { flex:2 1 300px; min-width:0 }
#right { flex:1 1 260px; max-width:26em; min-width:0 }
#p { display:block; margin:0 auto; height:calc(100vh - 252px); min-height:300px; width:100%; object-fit:contain; image-rendering:pixelated }
#tiles { display:grid; grid-template-columns:repeat(5,minmax(0,1fr)); gap:5px; margin-top:5px }
@media (max-width:520px) { #tiles { grid-template-columns:repeat(3,minmax(0,1fr)) } }
.tile { background:#23272e; border-radius:6px; padding:3px 6px }
.tile b { display:block; font-size:clamp(16px,2.9vw,24px); line-height:1.15; white-space:nowrap }
.tile span, .tile small { display:block; font-size:11px; line-height:1.25; color:#b8bec8 }
.old b { color:#7d848f } .old small { color:#ff8a8a; font-weight:700 }
.yes b { color:#6fe36f } .no b { color:#ffc94d }
.lost #p, .lost #tiles { opacity:.4 }
.tile.good { background:#12823b } .tile.bad { background:#a8430a }
#press { margin-top:3px; padding:4px 22px; font-size:15px; font-weight:800; border:2px solid #000; border-radius:7px; background:#fff; color:#000; cursor:pointer }
#press:disabled { opacity:.55; cursor:default }
.tile #wand, .tile #heat { font-size:clamp(12px,1.9vw,16px) }
#key { font-size:11px; color:#b8bec8; margin-top:3px; text-align:center }
#key i { display:inline-block; width:10px; height:10px; border-radius:2px; margin:0 3px 0 8px; font-style:normal }
.tile.good span, .tile.good small, .tile.bad span, .tile.bad small { color:#fff }
pre { margin:0 0 12px; font:15px/1.5 sans-serif; white-space:pre-wrap; overflow-wrap:anywhere }
#detail { font-size:13px; color:#b8bec8 }
</style>
<div id="banner" class="grey"><div id="title">Connecting...</div><div id="how"></div><button id="press" hidden></button></div>
<div id="warn"></div>
<div id="cols">
<div id="left">
<img id="p" src="/stream" alt="live thermal picture">
<div id="tiles">
<div class="tile" id="tcentre"><span>Camera centre box</span><b id="centre">--</b><small id="ncentre"></small></div>
<div class="tile" id="tprobe"><span>Water probe (PT100)</span><b id="probe">--</b><small id="nprobe"></small></div>
<div class="tile" id="tdiff"><span>Camera minus probe</span><b id="diff">--</b><small id="ndiff"></small></div>
<div class="tile" id="tchip"><span>Camera chip</span><b id="chip">--</b><b id="heat"></b><small id="nchip"></small></div>
<div class="tile" id="twant"><span>Wanted water</span><b id="want">--</b><b id="wand"></b><small id="step"></small></div>
<div class="tile" id="twater" hidden><span>Water steady, at target</span><b id="water"></b><small id="nwater"></small></div>
<div class="tile" id="tcam" hidden><span>Camera steady, chip in range</span><b id="cam"></b><small id="ncam"></small></div>
</div>
<div id="key">Box colour:<i style="background:#12823b"></i>ready<i style="background:#a8430a"></i>not ready yet (the box says why; orange does not mean hot)<i style="background:#23272e; border:1px solid #888"></i>not judged / still measuring</div>
</div>
<div id="right"><pre id="s"></pre><pre id="detail"></pre></div>
</div>
<script>
const $ = id => document.getElementById(id);
let misses = 0, lostAt = 0, last = null, server = null, pressedAt = 0;
$('press').onclick = async () => {
  pressedAt = Date.now();                          // one press: the button rests for 3 s
  $('press').disabled = true;
  $('press').textContent = 'Sending...';
  try {
    const answer = await fetch('/press', {method: 'POST', headers: {'X-Press': 'boot'}, cache: 'no-store'});
    if (!answer.ok) throw new Error(answer.status);
    $('press').textContent = 'Sent';
  } catch (e) { $('press').textContent = 'Not sent: use the BOOT button'; }
};

function sign(colour, title, how, blink) {
  $('banner').className = colour + (blink ? ' blink' : '');
  $('title').textContent = title;
  $('how').textContent = how;
  document.title = title;
}
function degrees(value, plus) {
  if (value === null || value === undefined) return '--';
  return (plus && value > 0 ? '+' : '') + value.toFixed(2) + ' C';
}
function tile(id, text, note, state) {
  $(id).textContent = text;
  if (note !== null) $('n' + id).textContent = note;
  $('t' + id).className = 'tile ' + (state || '');
}
function show(d) {
  const m = d.mode, c = d.camera, p = d.probe, st = d.settle;
  sign(m.colour, m.title, m.instruction, m.blink);
  if (Date.now() - pressedAt > 3000) {             // the button: only while the program waits for a press
    const does = {start: 'START (same as BOOT)', turn: 'PRESS BOOT: this step is ready', lens: 'LENS IS CLEAR (BOOT)',
                  problem: 'TRY AGAIN (BOOT)'}[m.key];
    $('press').hidden = !d.live || !does;
    $('press').disabled = false;
    const k = d.stability;                         // at your turn the button says whether it looks safe to start
    $('press').textContent = m.key === 'turn' && k && !k.recording
      ? (k.ready_since ? 'START: all stable since ' + k.ready_since : 'START (not all stable yet)') : does || '';
  }
  $('warn').textContent = d.warnings.join(String.fromCharCode(10));
  const noCamera = !c || c.stale || c.centre_c === null;
  tile('centre', degrees(c && c.centre_c), noCamera ? 'NOT LIVE' : 'live', noCamera ? 'old' : '');
  const noChip = !c || c.stale || c.chip_c === null;
  tile('chip', degrees(c && c.chip_c), noChip ? 'NOT LIVE' : 'live', noChip ? 'old' : '');
  let note = 'no reading';
  if (p) note = (p.fault !== '00' ? 'FAULT ' + p.fault + ', ' : p.stale ? 'STALE, ' : '') +
                (p.age_s < 120 ? Math.max(0, Math.round(p.age_s)) + ' s old' : Math.round(p.age_s / 60) + ' min old');
  tile('probe', degrees(p && p.c), note, !p || p.stale ? 'old' : '');
  const noDiff = d.difference_c === null;
  tile('diff', degrees(d.difference_c, true), noDiff ? 'needs both live' : 'live, not a stability test', noDiff ? 'old' : '');
  const want = d.step.water_wanted_c;
  $('want').textContent = want === null || want === undefined ? '--' : Number(want).toFixed(1) + ' C';
  $('step').textContent = d.step.name ? (d.live ? 'step ' : 'last step (not live): ') + d.step.name : '';
  $('wand').textContent = d.step.wand_f ? 'Wand ' + d.step.wand_f + ' F' : '';
  // heated: the resistors warm the chip to 40 C or more; without them it reads under that in this room
  $('heat').textContent = noChip ? '' : c.chip_c >= 40 ? 'HEATED' : 'NOT HEATED';
  $('twant').className = 'tile ' + (d.live ? '' : 'old');
  const k = d.stability;                           // colours the temperature tiles: green stable, orange not
  if (k && !k.recording) {
    const where = {water: 'probe', heating: 'chip', target: 'want'};
    for (const i of k.items) {
      const id = where[i.key];
      if (!id || $('t' + id).classList.contains('old')) continue;     // never colour a reading that is not live
      if (i.ok === true) $('t' + id).classList.add('good');
      if (i.ok === false) $('t' + id).classList.add('bad');
      $(id === 'want' ? 'step' : 'n' + id).textContent = i.short;
    }
  }
  $('twater').hidden = !st || !!k;
  $('tcam').hidden = !st || st.camera_ok === null || !!k;
  if (st) {
    const age = 'as of ' + Math.round(st.age_s) + ' s ago';
    tile('water', st.water_ok ? 'YES' : 'NOT YET', age, st.water_ok ? 'yes' : 'no');
    tile('cam', st.camera_ok ? 'YES' : 'NOT YET', age, st.camera_ok ? 'yes' : 'no');
  }
  $('detail').textContent = d.detail ? 'Run program message' +
    (d.last_message ? ' of ' + d.last_message : '') + ':' + String.fromCharCode(10) + d.detail : '';
}
function away() {
  const gone = Math.round((Date.now() - lostAt) / 1000);
  const m = last && last.mode;
  const s = m && m.recording_s;                 // unknown if the run's settings line was not read
  const back = !s ? 'a few minutes' : s < 90 ? 'about a minute' : 'about ' + Math.round(s / 60) + ' minutes';
  if (m && m.recording_possible && gone < (s || 200) + 100) {
    sign('white', 'PROBABLY RECORDING - live view paused, back in ' + back,
         'HANDS OFF. The rig light should be white; if not, check the rig. This page comes back by itself.');
  } else {
    const hot = m && (m.key === 'hot' || m.key === 'overheated');
    sign(hot ? 'red' : 'grey', 'LIVE VIEW NOT REACHABLE',
         (m && m.key === 'hot' ? 'LAST STATE: TOO HOT. ' : m ? 'Last state: ' + m.title + '. ' : '') +
         'No answer for ' + gone + ' s. Look at the rig light' +
         (m && m.key === 'settling' ? ' (white = recording, hands off)' : '') + '. This page keeps trying.', hot);
  }
  document.body.className = 'lost';
  $('press').hidden = true;
  for (const id of ['centre', 'probe', 'diff', 'chip', 'water', 'cam']) $('n' + id).textContent = 'OLD: connection lost';
  for (const box of document.querySelectorAll('.tile')) box.classList.remove('good', 'bad');
  $('warn').textContent = 'Picture and numbers below are the last ones received, ' + gone + ' s ago or more.';
  $('s').textContent = 'No connection to the live view on the Pi right now.';
}
async function get(path) {
  const stop = new AbortController(), timer = setTimeout(() => stop.abort(), 4000);
  try {
    const answer = await fetch(path, {cache: 'no-store', signal: stop.signal});
    if (!answer.ok) throw new Error(answer.status);
    return await answer.text();
  } finally { clearTimeout(timer); }
}
function words(text) {    // what the page shows of /status: the height above the water, not a raise or lower hint
  const nl = String.fromCharCode(10), lines = text.split(nl), h = text.match(/Height ([0-9]+) mm/);
  if (!h) return text;
  if (/^(ON TARGET|RAISE|LOWER)/.test(lines[0]))
    lines[0] = 'HEIGHT ABOVE WATER: about ' + h[1] + ' mm (' + (h[1] / 10).toFixed(1) + ' cm)';
  return lines.filter(line => !line.startsWith('Height ')).join(nl);
}
async function tick() {
  try {
    const text = await get('/status');
    const d = JSON.parse(await get('/state'));
    if (misses || (server !== null && d.server !== server)) $('p').src = '/stream?' + Date.now();
    misses = 0; server = d.server; last = d;
    document.body.className = '';
    $('s').textContent = words(text);
    show(d);
  } catch (e) {
    if (!misses++) lostAt = Date.now();
    if (misses > 1) away();                    // one missed answer is not worth a banner
  }
  setTimeout(tick, 500);
}
tick();
</script>
"""


class Stream:
    """The newest picture and text, shared with the web page."""

    def __init__(self):
        self.changed = threading.Condition()
        self.jpeg = None
        self.seq = 0
        self.text = "Waiting for the first picture..."

    def put(self, picture):
        ok, packed = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            with self.changed:
                self.jpeg = packed.tobytes()
                self.seq += 1
                self.changed.notify_all()

    def after(self, seq):
        with self.changed:
            self.changed.wait_for(lambda: self.jpeg is not None and self.seq != seq, timeout=2.0)
            return self.seq, self.jpeg


def serve(stream, port, watch=None):
    """Web view on this computer only (127.0.0.1); reach it from elsewhere through SSH."""
    watch = watch or RunWatch()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, kind, body):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            """/press: one short BOOT press from the page's button."""
            local = self.headers.get("Host", "").split(":")[0] in ("127.0.0.1", "localhost")
            if self.path != "/press" or not local or self.headers.get("X-Press") != "boot":
                self.send_error(403)           # a page from somewhere else cannot set this header
            elif watch.press():
                self.reply("text/plain", b"sent")
            else:
                self.send_error(409, "no run program to press")

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path == "/":
                    self.reply("text/html; charset=utf-8", PAGE)
                elif path == "/status":
                    self.reply("text/plain; charset=utf-8", stream.text.encode())
                elif path == "/state":                  # kept apart: other programs read /status
                    self.reply("application/json", watch.body(stream.text))
                elif path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    seq = -1
                    while True:
                        seq, jpeg = stream.after(seq)
                        if jpeg is not None:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                                             % len(jpeg) + jpeg + b"\r\n")
                else:
                    self.send_error(404)
            except OSError:                              # the browser went away
                pass

    server = http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


class App:
    def __init__(self, root, args):
        self.root, self.args = root, args
        self.mirror = True                            # left-right flipped by default, for aiming
        self.flip = self.locked = False
        self.turn = 1                                 # quarter turns to the left, applied after mirroring
        self.limits = None
        self.last_seq = -1
        self.last_new = time.monotonic()
        self.last_print = 0.0
        self.raw = self.rendered = None
        self.image_geometry = None                    # (oriented frame, scale) for the mouse readout
        self.pointer = None                           # mouse position over the picture
        self.started = time.monotonic()
        self.quit_requested = False
        self.camera = self.distance = self.web = None
        self.stream = Stream()
        self.last_shown = 0.0                         # when the window picture was last redrawn
        if getattr(args, "web_port", 0):
            try:
                self.web = serve(self.stream, args.web_port)
            except OSError as exc:
                log("web view not started:", exc)

        root.title("Thermal live view")
        root.configure(bg="#15171a")
        root.geometry("+0+0")
        self.picture = tk.Label(root, bg="black", fg="white", width=BOX_W, height=BOX_H + BAR_H,
                                font=("DejaVu Sans", 14), wraplength=BOX_W - 60)
        self.blank = ImageTk.PhotoImage(Image.new("RGB", (BOX_W, BOX_H + BAR_H), "black"))
        self.picture.configure(image=self.blank, compound="center", text="Starting the camera...")
        self.picture.grid(row=0, column=0, padx=(6, 8), pady=6)
        root.columnconfigure(1, minsize=PANEL_W + 14)
        panel = tk.Frame(root, bg="#15171a")
        panel.grid(row=0, column=1, sticky="nw", pady=6, padx=(0, 8))

        def label(size, bold=False, pady=2):
            widget = tk.Label(panel, bg="#15171a", fg="#e8e8e8", justify="left", anchor="w",
                              wraplength=PANEL_W - 8, font=("DejaVu Sans", size, "bold" if bold else "normal"))
            widget.pack(anchor="w", pady=pady)
            return widget

        buttons = tk.Frame(panel, bg="#15171a")
        buttons.pack(anchor="w", pady=(0, 8))
        self.guide = label(22, bold=True)
        self.dist_text = label(11)
        self.temps = label(11, pady=6)
        self.edges = label(11, pady=6)
        self.chip = label(11, pady=6)
        self.hover = label(11)
        self.status = label(10)
        for i, (text, command) in enumerate((("Mirror (M)", self.do_mirror), ("Flip (F)", self.do_flip),
                                             ("Rotate (R)", self.do_rotate), ("Lock colours (L)", self.do_lock),
                                             ("Save picture (S)", self.do_save), ("Quit (Q)", self.quit))):
            tk.Button(buttons, text=text, command=command, width=13, font=("DejaVu Sans", 10)).grid(
                row=i // 2, column=i % 2, padx=2, pady=2)

        keys = {"m": self.do_mirror, "f": self.do_flip, "r": self.do_rotate, "l": self.do_lock,
                "s": self.do_save, "q": self.quit}
        root.bind("<Key>", lambda e: keys.get(e.char.lower(), lambda: None)())
        self.picture.bind("<Motion>", self.on_motion)
        self.picture.bind("<Leave>", self.on_leave)
        root.protocol("WM_DELETE_WINDOW", self.quit)

        busy = camera_users()
        if busy:
            self.picture.configure(text="The camera is in use by:\n%s\n\nStop it, then open this view again."
                                   % "\n".join(busy))
            log("camera in use:", busy)
        else:
            self.camera = Camera()
            self.camera.start()
            self.distance = Distance()
            self.distance.start()
        self.tick()

    # buttons
    # mirror and flip are stored in sensor directions; after a quarter turn they swap,
    # so that the buttons always act left-right and up-down as seen on screen
    def do_mirror(self):
        if self.turn % 2:
            self.flip = not self.flip
        else:
            self.mirror = not self.mirror
        self.last_seq = -1

    def do_flip(self):
        if self.turn % 2:
            self.mirror = not self.mirror
        else:
            self.flip = not self.flip
        self.last_seq = -1

    def do_rotate(self):
        self.turn = (self.turn + 1) % 4
        self.last_seq = -1

    def do_lock(self):
        self.locked = not self.locked
        self.last_seq = -1

    def do_save(self):
        if self.rendered is None:
            return
        stem = "%s/aim_%s" % (CAPTURES, datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3])
        try:
            os.makedirs(CAPTURES, exist_ok=True)
            if not cv2.imwrite(stem + ".png", self.rendered):
                raise OSError("the picture could not be written")
            np.save(stem + ".npy", self.raw)          # unrotated temperatures in C
        except (OSError, cv2.error) as exc:
            self.status.configure(text="NOT SAVED: %s" % exc, fg="#ff6b6b")
        else:
            self.status.configure(text="Saved %s.png and .npy" % stem.replace(HOME, "~"), fg="#9fd89f")
        self.saved_until = time.monotonic() + 6

    def on_motion(self, event):
        self.pointer = (event.x, event.y)
        self.show_pointer()

    def on_leave(self, _event):
        self.pointer = None
        self.show_pointer()

    def show_pointer(self):
        text = ""
        if self.pointer and self.image_geometry:
            image, scale = self.image_geometry
            left = (self.picture.winfo_width() - image.shape[1] * scale) // 2
            top = (self.picture.winfo_height() - (image.shape[0] * scale + BAR_H)) // 2
            col, row = (self.pointer[0] - left) // scale, (self.pointer[1] - top) // scale
            if 0 <= row < image.shape[0] and 0 <= col < image.shape[1]:
                text = "Under the mouse: %.1f C" % image[row, col]
        self.hover.configure(text=text)

    def draw(self, frame):
        image = frame
        if self.mirror:
            image = image[:, ::-1]
        if self.flip:
            image = image[::-1, :]
        image = np.ascontiguousarray(np.rot90(image, self.turn))
        rows, cols = image.shape
        half_r, half_c = (12, 16) if self.turn % 2 == 0 else (16, 12)    # same centre box as log_once.py
        r0, c0 = rows // 2, cols // 2
        centre = float(image[r0 - half_r:r0 + half_r, c0 - half_c:c0 + half_c].mean())
        edge = {"left": image[:, :EDGE].mean(), "right": image[:, -EDGE:].mean(),
                "top": image[:EDGE, :].mean(), "bottom": image[-EDGE:, :].mean()}
        diff = {k: float(v) - centre for k, v in edge.items()}

        low, high = (float(v) for v in np.percentile(image, [1, 99]))
        span = max(high - low, MIN_SPAN_C)
        middle = (high + low) / 2
        wanted = (middle - span / 2, middle + span / 2)
        if self.limits is None:
            self.limits = wanted
        elif not self.locked:
            self.limits = tuple(0.7 * a + 0.3 * b for a, b in zip(self.limits, wanted))
        lo, hi = self.limits

        grey = (np.clip((image - lo) / (hi - lo), 0, 1) * 255).astype(np.uint8)
        scale = min(BOX_W // cols, BOX_H // rows)
        big = cv2.resize(cv2.applyColorMap(grey, cv2.COLORMAP_INFERNO), (cols * scale, rows * scale),
                         interpolation=cv2.INTER_NEAREST)
        cx, cy = c0 * scale, r0 * scale
        cv2.rectangle(big, (cx - half_c * scale, cy - half_r * scale),
                      (cx + half_c * scale, cy + half_r * scale), (255, 255, 255), 1)
        cv2.line(big, (cx - 14, cy), (cx + 14, cy), (0, 255, 0), 1)
        cv2.line(big, (cx, cy - 14), (cx, cy + 14), (0, 255, 0), 1)

        ramp = np.tile(np.linspace(0, 255, cols * scale).astype(np.uint8), (BAR_H, 1))
        bar = cv2.applyColorMap(ramp, cv2.COLORMAP_INFERNO)
        for text, x, colour in (("%.1f C" % lo, 6, (255, 255, 255)),
                                ("%.1f C" % hi, cols * scale - 70, (0, 0, 0))):
            cv2.putText(bar, text, (x, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
        self.rendered = np.vstack([big, bar])
        self.raw = frame
        self.image_geometry = (image, scale)
        if self.web:
            self.stream.put(self.rendered)
        if time.monotonic() - self.last_shown >= WINDOW_GAP_S:
            self.last_shown = time.monotonic()
            photo = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(self.rendered, cv2.COLOR_BGR2RGB)))
            self.picture.configure(image=photo, text="")
            self.picture.photo = photo

        p2, p98 = np.percentile(image, [2, 98])
        self.temps.configure(text="Centre box: %.2f C\nWhole view: %.1f to %.1f C\nSpread across view: %.1f C"
                             % (centre, image.min(), image.max(), p98 - p2))
        worst = max(diff, key=lambda k: abs(diff[k]))
        verdict = ("All edges within 1 C of the centre." if abs(diff[worst]) <= 1.0
                   else "The %s edge differs most: something else may be in view there." % worst.upper())
        self.edges.configure(text="Edge minus centre (C)\n  top %+.1f    bottom %+.1f\n  left %+.1f    right %+.1f\n%s"
                             % (diff["top"], diff["bottom"], diff["left"], diff["right"], verdict))
        self.centre = centre
        self.show_pointer()

    def tick(self):
        if self.quit_requested:
            self.quit()
            return
        try:
            self.refresh()
        finally:                                      # one error must not freeze the window for good
            self.root.after(60, self.tick)

    def refresh(self):
        now = time.monotonic()
        if self.camera:
            seq, frame, die = self.camera.latest()
            if frame is not None and seq != self.last_seq:
                if seq != self.camera_seq_seen:
                    self.last_new = now
                    self.camera_seq_seen = seq
                self.last_seq = seq
                self.draw(frame)
            # shown only while pictures are arriving: other programs read this line as the live chip temperature
            fresh = die is not None and not self.camera.error and now - self.last_new <= 4
            self.chip.configure(text="Camera chip: %.1f C\nRough fog warning near dew point %.0f C (lens unmeasured)"
                                % (die, die - 7) if fresh else "")
            if self.camera.error:
                self.status.configure(text="CAMERA STOPPED: %s\nClose this window and open it again."
                                      % self.camera.error, fg="#ff6b6b")
            elif now < self.saved_until:
                pass                                  # leave the save message up
            elif frame is None:
                waited = now - self.started
                self.status.configure(
                    text="Waiting for the first picture..." if waited < 10 else
                    "NO PICTURE after %.0f s. Close this window and open it again." % waited,
                    fg="#e8e8e8" if waited < 10 else "#ff6b6b")
            elif now - self.last_new > 4:
                self.status.configure(text="Picture frozen: no new frame for %.0f s" % (now - self.last_new),
                                      fg="#ff6b6b")
            else:
                self.status.configure(text="Live.  Colours %s.  Close before logging."
                                      % ("locked" if self.locked else "auto"), fg="#9fd89f")
            self.show_distance()
            self.stream.text = "\n\n".join(
                text for text in (w.cget("text") for w in (self.guide, self.dist_text, self.temps, self.edges,
                                                           self.chip, self.status)) if text)
            if now - self.last_print > 10:
                self.last_print = now
                log("frames %d, unreadable %d, chip %s C, centre %s C, distance %s mm"
                    % (seq, self.camera.bad, die, getattr(self, "centre", None), self.distance.value()))

    camera_seq_seen = -1
    saved_until = 0.0

    def show_distance(self):
        reading = self.distance.value()
        if reading is None:
            self.guide.configure(text="Distance: --", fg="#e8e8e8")
            self.dist_text.configure(text="The distance sensor helper has stopped. Check its wiring."
                                     if self.distance.stopped() else
                                     "No reading from the distance sensor yet.")
            return
        mm = reading + self.args.lens_offset_mm
        gap = self.args.target_mm - mm
        if abs(gap) <= TOL_MM:
            self.guide.configure(text="ON TARGET", fg="#6fe36f")
        else:
            self.guide.configure(text="%s %.0f mm" % ("RAISE" if gap > 0 else "LOWER", abs(gap)), fg="#ffc94d")
        wide = 2 * mm * math.tan(math.radians(HFOV_DEG / 2)) / 10
        tall = 2 * mm * math.tan(math.radians(VFOV_DEG / 2)) / 10
        if self.turn % 2:
            wide, tall = tall, wide
        self.dist_text.configure(text="Height %.0f mm (target %.0f)\nView there: about %.1f cm across, %.1f cm down"
                                 % (mm, self.args.target_mm, wide, tall))

    def shutdown(self):
        if self.camera:
            self.camera.stop_event.set()
            self.camera.join(timeout=5)
            self.camera = None
        if self.distance:
            self.distance.close()
            self.distance = None
        if self.web:
            self.web.shutdown()
            self.web.server_close()
            self.web = None

    def quit(self):
        self.shutdown()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--target-mm", type=float, default=300, help="wanted lens-to-water height")
    parser.add_argument("--lens-offset-mm", type=float, default=0,
                        help="added to the distance reading to give the lens height (measure with a ruler)")
    parser.add_argument("--web-port", type=int, default=8765,
                        help="port for the web view on 127.0.0.1 (0 turns it off)")
    args = parser.parse_args()
    logging.basicConfig(level=logging.CRITICAL)     # the camera library is noisy; failures show in the window

    lock = open("/tmp/thermal_live.lock", "w")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        sys.exit("The thermal live view is already open.")

    root = tk.Tk()
    app = App(root, args)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: setattr(app, "quit_requested", True))
    try:
        root.mainloop()
    finally:
        app.shutdown()                                # release the camera on any way out


if __name__ == "__main__":
    main()
