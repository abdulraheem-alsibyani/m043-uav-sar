"""AES-256-GCM relay for the M043 drone-to-ground link (Spec 5).

tx (on the Pi):  plain UDP from ffmpeg / telemetry.py on 127.0.0.1:7000/7001/7002
                 -> encrypt -> MAC_IP:6000/6001/6002 (over the air)
rx (on the Mac): encrypted UDP on :6000/6001/6002
                 -> authenticate + decrypt -> 127.0.0.1:5000/5001/5002 (ground station)

Every datagram on the air is: 12-byte random nonce || ciphertext || 16-byte GCM tag.
A packet that fails authentication (wrong key or tampered) is dropped and counted.
Every 5 s a line per stream is printed and written to logs/aes_<mode>_<stamp>.csv.
Every 1 s running totals are written to logs/aes_<mode>_status.json (read by the spec board).

Usage:  python3 aes_link.py tx MAC_IP        (Pi)
        python3 aes_link.py rx [KEYFILE]      (Mac; KEYFILE defaults to aes.key)
"""
import csv
import datetime
import json
import os
import socket
import sys
import threading
import time

from cryptography.exceptions import InvalidTag
from cryptography.hazmat.primitives.ciphers.aead import AESGCM

HERE = os.path.dirname(os.path.abspath(__file__))
STREAMS = {"RGB": (7000, 6000, 5000), "THERMAL": (7001, 6001, 5001),
           "TELEM": (7002, 6002, 5002)}  # pi-in, air, mac-out
REPORT_S = 5


def now_str():
    return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]


class Stats:
    def __init__(self):
        self.lock = threading.Lock()
        self.c = {n: [0, 0, 0, 0] for n in STREAMS}    # per window: packets, bytes, auth_fail, crypto_ns
        self.tot = {n: [0, 0] for n in STREAMS}        # running totals: packets, auth_fail

    def ok(self, name, nbytes, ns):
        with self.lock:
            s = self.c[name]
            s[0] += 1
            s[1] += nbytes
            s[3] += ns
            self.tot[name][0] += 1

    def fail(self, name):
        with self.lock:
            self.c[name][2] += 1
            self.tot[name][1] += 1

    def take(self):
        with self.lock:
            out = {n: list(v) for n, v in self.c.items()}
            for v in self.c.values():
                v[:] = [0, 0, 0, 0]
        return out

    def totals(self):
        with self.lock:
            return {n: {"packets_total": v[0], "auth_fail_total": v[1]} for n, v in self.tot.items()}


def relay(name, mode, aes, in_port, dst, stats):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
    except OSError:
        pass
    rx.bind(("127.0.0.1" if mode == "tx" else "0.0.0.0", in_port))
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        data, _ = rx.recvfrom(65535)
        t0 = time.perf_counter_ns()
        if mode == "tx":
            nonce = os.urandom(12)
            out = nonce + aes.encrypt(nonce, data, None)
        else:
            try:
                out = aes.decrypt(data[:12], data[12:], None)
            except InvalidTag:
                stats.fail(name)
                continue
        stats.ok(name, len(data), time.perf_counter_ns() - t0)
        try:
            tx.sendto(out, dst)
        except OSError:
            pass  # network down (e.g. radio dropout): drop the packet, keep running


def status_writer(mode, key_bits, stats):
    """Running totals for the ground-station spec board, replaced atomically every second."""
    path = os.path.join(HERE, "logs", f"aes_{mode}_status.json")
    while True:
        st = {"mode": mode, "cipher": "AES-256-GCM", "key_bits": key_bits, "updated": time.time(),
              "streams": stats.totals()}
        with open(path + ".tmp", "w") as f:
            json.dump(st, f)
        os.replace(path + ".tmp", path)
        time.sleep(1)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode not in ("tx", "rx") or (mode == "tx" and len(sys.argv) < 3):
        sys.exit(__doc__)
    key_file = os.path.join(HERE, "aes.key") if mode == "tx" or len(sys.argv) < 3 else sys.argv[2]
    key = open(key_file, "rb").read()
    assert len(key) == 32, "key must be 32 bytes (AES-256)"
    aes = AESGCM(key)

    stats = Stats()
    for name, (pi_in, air, mac_out) in STREAMS.items():
        if mode == "tx":
            args = (name, mode, aes, pi_in, (sys.argv[2], air), stats)
        else:
            args = (name, mode, aes, air, ("127.0.0.1", mac_out), stats)
        threading.Thread(target=relay, args=args, daemon=True).start()

    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    threading.Thread(target=status_writer, args=(mode, len(key) * 8, stats), daemon=True).start()
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    path = os.path.join(HERE, "logs", f"aes_{mode}_{stamp}.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time", "stream", "packets", "mbit_s", "auth_fail", "crypto_us_per_pkt"])
        print(f"{now_str()}  AES-256-GCM {mode} running, key {os.path.basename(key_file)}, log {path}", flush=True)
        while True:
            time.sleep(REPORT_S)
            t = now_str()
            for name, (pk, nb, fail, ns) in stats.take().items():
                mbps = nb * 8 / REPORT_S / 1e6
                us = ns / pk / 1000 if pk else 0.0
                w.writerow([t, name, pk, f"{mbps:.2f}", fail, f"{us:.1f}"])
                print(f"{t}  {name:7s} {pk:5d} pkts  {mbps:5.2f} Mbit/s  auth_fail {fail:4d}  "
                      f"{us:5.1f} us/pkt", flush=True)
            f.flush()


if __name__ == "__main__":
    main()
