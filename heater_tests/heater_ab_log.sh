#!/bin/bash
# Camera chip temperature about every 20 s for 2 h, for a heater plugged / unplugged test.
# Writes a new file each run: ~/thermal/waveshare_hat/heater_ab_<date>_<time>.csv
# Reads the camera only. Stop early with:  pkill -f heater_ab_log
cd ~/thermal/waveshare_hat || exit 1
OUT="heater_ab_$(date +%Y%m%d_%H%M%S).csv"
echo "time,die_temp_C,vdd_V,scene_centre_C,pixel_min_C,pixel_max_C,pi_cpu_C" > "$OUT"
END=$(( SECONDS + 7200 ))
while [ "$SECONDS" -lt "$END" ]; do
  L=$(timeout 30 python3 -u ./log_once.py 2>&1 | grep -E "^[0-9]+," | head -1)
  L=${L#*,}                                     # drop the always-zero t_s column
  CPU=$(vcgencmd measure_temp | sed "s/[^0-9.]//g")
  echo "$(date +%FT%T),${L:-NA,NA,NA,NA,NA},$CPU" >> "$OUT"
  sleep 15
done
