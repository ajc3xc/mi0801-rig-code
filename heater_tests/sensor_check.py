#!/usr/bin/env python3
"""Wiring check: one short live reading from each sensor in the harness.

Run on the Pi:
    ~/thermal/env/.pixi/envs/default/bin/python ~/thermal/sensor_check.py

Reads only. Nothing is sent to the ESP32 and no heater is switched.
The camera is read by the existing log_once.py under the system python.
"""
import os
import statistics
import subprocess
import time

A_CAL, B_CAL = 0.99823, 0.1173          # PT100 correction, same as run_adaptive.py
HOME = os.path.expanduser("~")


def camera():
    out = subprocess.run(["/usr/bin/python3", HOME + "/thermal/waveshare_hat/log_once.py"],
                         capture_output=True, text=True, timeout=60)
    lines = out.stdout.splitlines()
    for i, line in enumerate(lines):
        if line.startswith("t_s,") and i + 1 < len(lines):
            for row in lines[i + 1:]:
                if row[:1].isdigit():
                    v = dict(zip(line.split(","), row.split(",")))
                    return ("die {senxor_temperature_C} C, supply {senxor_vdd_V} V, scene centre "
                            "{scene_centre_C} C, pixels {pixel_min_C} to {pixel_max_C} C").format(**v)
    raise RuntimeError("no frame; " + (out.stderr.strip().splitlines() or ["no error text"])[-1])


def distance():
    import VL53L1X
    tof = VL53L1X.VL53L1X(i2c_bus=1, i2c_address=0x29)
    tof.open()
    tof.start_ranging(2)
    time.sleep(0.2)
    mm = []
    for _ in range(10):
        mm.append(tof.get_distance())
        time.sleep(0.1)
    tof.stop_ranging()
    tof.close()
    good = [m for m in mm if 0 < m < 4000]
    if not good:
        raise RuntimeError("no valid distance in 10 readings: %s" % mm)
    return "median %d mm (%d to %d), %d/10 valid" % (statistics.median(good), min(good), max(good), len(good))


def crc8(two):
    c = 0xFF
    for byte in two:
        c ^= byte
        for _ in range(8):
            c = ((c << 1) ^ 0x31 if c & 0x80 else c << 1) & 0xFF
    return c


def sht45():
    from smbus2 import SMBus, i2c_msg
    temps, rhs = [], []
    with SMBus(1) as bus:
        for _ in range(5):
            bus.i2c_rdwr(i2c_msg.write(0x44, [0xFD]))      # high-precision measurement, heater off
            time.sleep(0.02)
            rd = i2c_msg.read(0x44, 6)
            bus.i2c_rdwr(rd)
            b = list(rd)
            if crc8(b[0:2]) != b[2] or crc8(b[3:5]) != b[5]:
                raise RuntimeError("checksum failed: %s" % b)
            temps.append(-45 + 175 * ((b[0] << 8) | b[1]) / 65535)
            rhs.append(-6 + 125 * ((b[3] << 8) | b[4]) / 65535)
            time.sleep(0.5)
    return "air %.2f C, %.1f %%RH (5 readings, checksums good)" % (statistics.mean(temps), statistics.mean(rhs))


def pt100():
    import serial
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = "/dev/ttyACM0", 115200, 0.5
    ser.dtr = ser.rts = False
    ser.open()
    raw, other = [], []
    try:
        time.sleep(3)
        ser.reset_input_buffer()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10:
            line = ser.readline().decode(errors="replace").strip()
            if line.startswith("R,"):
                try:
                    raw.append(float(line.split(",")[4]))
                    last = line
                except (ValueError, IndexError):
                    other.append(line)
            elif line:
                other.append(line)
    finally:
        ser.close()
    if not raw:
        raise RuntimeError("no reading lines in 10 s; got: %s" % other[:5])
    corr = [A_CAL * r + B_CAL for r in raw]
    return "%.2f C corrected (raw %.2f), spread %.2f C, %d lines in 10 s; last line: %s" % (
        statistics.mean(corr), statistics.mean(raw), max(corr) - min(corr), len(raw), last)


for name, fn in (("Thermal camera", camera), ("VL53L1X distance", distance),
                 ("SHT45", sht45), ("PT100 via ESP32", pt100)):
    try:
        print("OK    %-17s %s" % (name, fn()), flush=True)
    except Exception as e:
        print("FAIL  %-17s %s: %s" % (name, type(e).__name__, e), flush=True)
