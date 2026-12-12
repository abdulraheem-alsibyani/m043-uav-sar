"""Compare captured packets for MPEG-TS structure (Spec 5 evidence).

Plain MPEG-TS video is made of 188-byte packets that each start with the sync
byte 0x47, so in plaintext almost every 188th byte is 0x47. In AES-GCM
ciphertext that pattern disappears and 0x47 shows up only by chance (~1/256).

Usage: python pcap_check.py air.pcap ground.pcap ...
"""
import math
import struct
import sys
from collections import Counter

LINK_HDR = {0: 4, 1: 14, 108: 4}  # DLT_NULL (loopback), Ethernet/Wi-Fi, DLT_LOOP


def payloads(path):
    with open(path, "rb") as f:
        gh = f.read(24)
        magic = struct.unpack("<I", gh[:4])[0]
        end = "<" if magic in (0xA1B2C3D4, 0xA1B23C4D) else ">"
        linktype = struct.unpack(end + "I", gh[20:24])[0]
        skip = LINK_HDR[linktype]
        while True:
            ph = f.read(16)
            if len(ph) < 16:
                return
            incl = struct.unpack(end + "IIII", ph)[2]
            pkt = f.read(incl)
            ip = pkt[skip:]
            ihl = (ip[0] & 0x0F) * 4
            yield ip[ihl + 8:]  # strip IP and UDP headers


def analyse(path):
    pl = list(payloads(path))
    stream = b"".join(pl)
    counts = Counter(stream)
    total = len(stream)
    # Best alignment: for each of the 188 possible phases, share of 188-byte
    # boundaries holding 0x47. Plain MPEG-TS scores ~100 % at its true phase.
    best_phase, best = 0, 0.0
    for ph in range(188):
        hits = stream[ph::188].count(0x47)
        slots = len(stream[ph::188])
        if slots and hits / slots > best:
            best_phase, best = ph, hits / slots
    entropy = -sum(c / total * math.log2(c / total) for c in counts.values())
    sizes = Counter(len(p) for p in pl).most_common(3)
    print(f"\n{path}")
    print(f"  packets {len(pl)}, {total} bytes, commonest payload sizes {sizes}")
    print(f"  0x47 at 188-byte spacing (best phase {best_phase}): {100 * best:.1f} %")
    print(f"  byte entropy {entropy:.3f} bits/byte (8.000 = indistinguishable from random)")
    print(f"  first packet starts: {pl[0][:24].hex(' ')}")


for p in sys.argv[1:]:
    analyse(p)
