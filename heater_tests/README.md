# MI0801 lens-heater tests, 2026-11-22

Data: `die_temp_log_20261122.csv` (copied from the Pi, `~/thermal/waveshare_hat/die_temp_log.csv`). Times are the Pi clock.
Columns: time, t_s, die_temp_C (MI48 frame header, sensor die, not lens glass), vdd_V, scene_centre_C, pixel_min_C, pixel_max_C, pi_cpu_C.

Setup: one 200 ohm carbon-film resistor hot-glued on the camera, driven from an ESP32-S3 N16R8 pin. Room about 22 C. Camera and Pi are stacked, no bath.

| Phase | Pi clock | Pin | Heater power | Die temp | Scene centre |
|---|---|---|---|---|---|
| Heater off (pre-test) | 14:32 to 14:40 | none | 0 | 33.6 to 35.0 C (drifts) | about 21 to 22 C |
| 3.3 V test | 14:41 to 15:50 | 3V3 | 0.054 W | plateau 37.2 to 38.0 C | +1.0 C |
| Heater off | 15:49 to 15:59 | none | 0 | 34.0 to 35.0 C | about 21 C |
| 5 V test (pad bridged) | 16:12 on | 5V | 0.125 W | swings 38.5 to 40.2 C, mean about 39.2 C | 22.8 to 23.2 C |

Findings:
- 3.3 V on 200 ohm raised the die about +2.2 K (vs the 34.95 C baseline) to +3.6 K (vs the 33.59 C dip). Time constant about 100 s.
- Before the solder the 5V pin gave no heat (clone board 5V pin sat near 2 V over USB-C). Bridging the IN-OUT pad fixed it. Pin voltage not measured with a meter.
- 5 V on 200 ohm: about +5 K, about 40 K/W of heater power at the die. Matches the 3.3 V run when the higher baseline is used.
- The 5 V die temperature oscillates by about 1.7 K (peak 40.18 C at 16:13:16, dip 38.53 C at 16:17:22). Cause unknown.
- Scene centre rises about +0.3 C per C of die rise. Needs the 25 C bath bias test to confirm.
- Die temperature is the sensor chip, not the lens glass. Assume the lens is 3 to 5 C cooler (unmeasured).

Next tests: 100 ohm at 3.3 V (0.109 W, about the same as 200 ohm at 5 V), two 200 ohm in parallel at 5 V (0.25 W total, 0.125 W each).
