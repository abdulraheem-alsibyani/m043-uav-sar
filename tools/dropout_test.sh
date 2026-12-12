#!/bin/bash
# Spec 6 test: switches the drone's Wi-Fi off and on several times and logs
# when the link goes down and comes back. Compare with RESTORED in the ground
# station's events log to get the recovery time.
# Usage: sudo ./dropout_test.sh [IFACE] [TRIALS] [OFF_SECONDS]
IFACE=${1:-wlan1}; TRIALS=${2:-5}; OFF=${3:-9}
mkdir -p logs
LOG=logs/dropout_$(date +%Y%m%d_%H%M%S).log
for i in $(seq 1 "$TRIALS"); do
  nmcli dev disconnect "$IFACE" >/dev/null
  echo "$(date +%T.%3N) trial $i link DOWN" | tee -a "$LOG"
  sleep "$OFF"
  nmcli dev connect "$IFACE" >/dev/null
  echo "$(date +%T.%3N) trial $i link UP" | tee -a "$LOG"
  sleep 25
done
echo done | tee -a "$LOG"
