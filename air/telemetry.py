"""Pi health telemetry for the M043 ground station (Integrated Spec 2).

Once a second sends the SoC temperature, the throttle/undervoltage flags and the
uptime as a small JSON datagram. With the AES relay running it goes to
127.0.0.1:7002 and is encrypted like the video; without it, straight to the Mac.

Usage:  python3 telemetry.py [HOST] [PORT]      (default 127.0.0.1 7002)
"""
import json
import socket
import subprocess
import sys
import time

HOST = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 7002


def soc_temp():
    with open("/sys/class/thermal/thermal_zone0/temp") as f:
        return int(f.read()) / 1000.0


def throttled():
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=2).stdout
        return out.strip().split("=")[-1] or "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def uptime():
    with open("/proc/uptime") as f:
        return float(f.read().split()[0])


s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
seq = 0
while True:
    msg = {"seq": seq, "t": time.time(), "soc_c": round(soc_temp(), 1), "throttled": throttled(),
           "uptime_s": round(uptime())}
    try:
        s.sendto(json.dumps(msg).encode(), (HOST, PORT))
    except OSError:
        pass  # network down: skip this reading
    seq += 1
    time.sleep(1)
