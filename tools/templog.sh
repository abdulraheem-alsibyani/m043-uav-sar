#!/bin/bash
# Integrated Spec 2 test: logs the Pi's SoC temperature and throttle flags every 5 s.
# Usage: ./templog.sh [OUTPUT_CSV]      (run inside tmux so it survives SSH disconnects)
OUT=${1:-temp_log.csv}
[ -f "$OUT" ] || echo "time,temp_c,throttled" > "$OUT"
while true; do
  T=$(vcgencmd measure_temp | tr -dc '0-9.')
  F=$(vcgencmd get_throttled | cut -d= -f2)
  echo "$(date +%T),$T,$F" >> "$OUT"
  sleep 5
done
