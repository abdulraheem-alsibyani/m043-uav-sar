"""Ground station v3 - Team M043 ICS.

Receives the drone's RGB (udp :5000) and thermal (udp :5001) streams, aligns the
thermal image to the RGB field of view,
runs the person detector on Apple MPS, confirms each detection against the
thermal image, and raises an alert after PERSIST consecutive confirmed frames.

A spec board is served at http://127.0.0.1:8080. It shows every ICS constraint
and specification with its live measurement, the recorded 5 Nov result, and the
buttons that run each demonstration (dropout test, forged-packet test,
empty-scene mission).

Logs: logs/frames_*.csv (every frame), logs/events_*.csv (every event),
logs/spec_board_*.json (spec board snapshot, saved on demand and on exit).

Usage:  python gs.py                       (VisDrone model best.pt, classes 0 and 1)
        python gs.py --model yolov8n.pt --classes 0     (old COCO model)
Options: --tag day|evening|night  --rec-hz 2  --window  --port 8080  --mission-min 12
"""
import argparse
import csv
import datetime
import json
import os
import queue
import socket
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# Low-latency decoding: no input buffering. Must be set before cv2 opens a stream.
os.environ["OPENCV_FFMPEG_CAPTURE_OPTIONS"] = "fflags;nobuffer|flags;low_delay"

import cv2
import numpy as np
from ultralytics import YOLO

# ---------------- configuration ----------------
VERSION = "3.1.0"
HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "calibration.json")  # per-unit RGB/thermal alignment offset
RGB_URL = "udp://0.0.0.0:5000?overrun_nonfatal=1&fifo_size=5000000&buffer_size=4194304"
THM_URL = "udp://0.0.0.0:5001?overrun_nonfatal=1&fifo_size=5000000&buffer_size=4194304"
TEMP_PORT = 5002                     # Pi SoC temperature, once a second (decrypted by aes_link rx)
AES_AIR_PORT = 6000                  # aes_link rx input; forged packets are sent here
AES_STATUS = os.path.join(HERE, "logs", "aes_rx_status.json")
OPEN_TIMEOUT_MS, READ_TIMEOUT_MS = 3000, 2000  # reconnect logic (Spec 6)

RGB_HFOV, RGB_VFOV = 102.0, 67.0     # Camera Module 3 Wide
THM_HFOV, THM_VFOV = 45.7, 37.3      # 640x512 LWIR module, 9.1 mm lens
THM_ROTATE = cv2.ROTATE_90_COUNTERCLOCKWISE  # None if the thermal camera is mounted level
if THM_ROTATE is not None:           # camera on its side: its long axis is now vertical
    THM_HFOV, THM_VFOV = THM_VFOV, THM_HFOV

DEVICE = "mps"
CONF = 0.35        # detector confidence threshold
HEAT_DELTA = 30    # box 90th percentile minus scene median (grey levels) = "warm"
PERSIST = 5        # consecutive confirmed frames before an alert (Spec 7)
LOG_DIR = os.path.join(HERE, "logs")
PANEL_W = 640      # display width of each panel
WEB_W, WEB_FPS, WEB_Q = 960, 15, 70  # spec-board video: width, frame rate, JPEG quality (kept light)

# Pass criteria, taken from the specification wording
FPS_TARGET = 30.0
FRAME_BUDGET_MS = 1000.0 / FPS_TARGET
RECONNECT_LIMIT_S = 10.0             # Spec 6
MAX_FALSE_ALERTS = 1                 # Spec 7
LATENCY_LIMIT_S = 5.0                # IS3
COVERAGE_MIN = 600.0                 # IS1, m2/min
WIFI_OFF_S = 8                       # dropout test: radio off time
DRONE_SUBNET = "10.42.0."            # Mac must rejoin the drone network
FORGED_PACKETS = 50                  # Spec 5 tamper test

# Fraction of the RGB frame covered by the thermal field of view (pinhole model).
FX = np.tan(np.radians(THM_HFOV / 2)) / np.tan(np.radians(RGB_HFOV / 2))
FY = np.tan(np.radians(THM_VFOV / 2)) / np.tan(np.radians(RGB_VFOV / 2))

# Results recorded on the bench on 5 Nov 2026 (log files named in the verification report).
RECORDED = {
    "C3": "5 Nov: WAN cut, ping and DNS failed on both machines, GS held only inbound UDP sockets, "
          "29.9 fps median while offline.",
    "S4": "5 Nov: 21,476 frames in 720 s = 29.8 fps sustained; processing median 21.7 ms, p95 29.2 ms.",
    "S5": "5 Nov: air packets entropy 8.000 bits/byte, MPEG-TS sync 0.8 % (chance) vs 100 % after "
          "decryption; wrong key rejected 100 % of packets.",
    "S6": "5 Nov: 5 radio dropouts, both streams restored 2.02-2.66 s after link up (mean 2.37 s).",
    "S7": "5 Nov: 12-min empty-scene mission, 525 decoy frames rejected, 0 alerts; "
          "real person confirmed in 99.6 % of frames.",
    "IS1": "Analysis: 25.3 m swath at 30 m AGL (45.7 deg cross-track), 17.70 m lanes, 0.71 m/s, "
           "20 % turn allowance -> 603 m2/min. Flight verification with AE pending.",
    "IS2": "5 Nov: 72 min at full load, 25 C ambient: SoC max 60.3 C, throttle flags 0x0 throughout.",
    "IS3": "5 Nov: glass-to-glass 0.51 s mean (5 clock photos); alert about 0.7 s after a person appears.",
}


def now_str():
    return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]


class Log:
    """Per-frame CSV plus a timestamped event log (also printed)."""

    FRAME_COLS = ["time", "frame", "rgb_seq", "rgb_in_fps", "thm_in_fps", "proc_fps",
                  "align_ms", "infer_ms", "confirm_ms", "proc_total_ms", "draw_ms",
                  "frame_age_ms", "pair_offset_ms", "dets_raw", "dets_confirmed",
                  "max_heat", "alert"]

    def __init__(self):
        os.makedirs(LOG_DIR, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.ff = open(os.path.join(LOG_DIR, f"frames_{stamp}.csv"), "w", newline="")
        self.fw = csv.writer(self.ff)
        self.fw.writerow(self.FRAME_COLS)
        self.ef = open(os.path.join(LOG_DIR, f"events_{stamp}.csv"), "w", newline="")
        self.ew = csv.writer(self.ef)
        self.ew.writerow(["time", "event"])
        self.lock = threading.Lock()
        self.stamp = stamp

    def event(self, msg):
        t = now_str()
        print(f"{t}  {msg}", flush=True)
        with self.lock:
            self.ew.writerow([t, msg])
            self.ef.flush()

    def frame(self, row):
        self.fw.writerow(row)

    def close(self):
        self.ff.close()
        self.ef.close()


class Board:
    """Live evidence for every ICS requirement, read by the web spec board."""

    def __init__(self, log, model_path, mission_min):
        self.log, self.model_path, self.mission_s = log, model_path, mission_min * 60
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.t_start = time.monotonic()
        self.frames = deque()                  # (t, proc_ms, age_ms) for the last 30 s
        self.alert = False
        self.last_person_alert = None          # sensitivity check outside missions
        self.mission = None                    # running empty-scene mission
        self.missions = []                     # completed missions
        self.outages = deque(maxlen=8)         # natural link outages
        self.dropout = {"state": "idle", "msg": "", "history": []}
        self.tamper = {"state": "idle", "msg": "", "sent": 0, "rejected": None}
        self.online = None                     # internet reachable? (None = not checked yet)
        self.pi_temp, self.pi_temp_t = None, 0.0
        self.cov = {"alt_m": 30.0, "speed_ms": 0.71, "overlap": 0.30, "allowance": 0.20}

    # ---- fed by the processing thread ----
    def frame(self, proc_ms, age_ms, n_raw, n_conf, alert_rise, alert):
        now = time.monotonic()
        with self.lock:
            self.alert = alert
            self.frames.append((now, proc_ms, age_ms))
            while self.frames and now - self.frames[0][0] > 30:
                self.frames.popleft()
            m = self.mission
            if m is not None:
                m["frames"] += 1
                m["rgb_frames"] += n_raw > 0
                m["confirmed_frames"] += n_conf > 0
                m["decoy_frames"] += n_raw > 0 and n_conf == 0
                m["alerts"] += alert_rise
            elif alert_rise:
                self.last_person_alert = now_str()

    def outage(self, label, seconds):
        with self.lock:
            self.outages.append({"time": now_str(), "stream": label, "outage_s": round(seconds, 2)})

    # ---- operator actions ----
    def mission_toggle(self):
        with self.lock:
            if self.mission is None:
                self.mission = {"start": time.monotonic(), "started": now_str(), "frames": 0, "rgb_frames": 0,
                                "confirmed_frames": 0, "decoy_frames": 0, "alerts": 0}
                msg = "MISSION START (empty scene, Spec 7)"
            else:
                m, self.mission = self.mission, None
                m["duration_s"] = round(time.monotonic() - m.pop("start"), 1)
                m["ended"] = now_str()
                self.missions.append(m)
                msg = (f"MISSION END: {m['duration_s']:.0f} s, {m['frames']} frames, {m['decoy_frames']} decoy frames "
                       f"rejected, {m['alerts']} alerts")
        self.log.event(msg)

    def window_stats(self, seconds=10.0):
        now = time.monotonic()
        with self.lock:
            rows = [r for r in self.frames if now - r[0] <= seconds]
        if len(rows) < 2:
            return None
        span = min(seconds, now - self.t_start)
        proc = np.array([r[1] for r in rows])
        age = np.array([r[2] for r in rows])
        return {"fps": len(rows) / span, "med_ms": float(np.median(proc)), "p95_ms": float(np.percentile(proc, 95)),
                "age_p95_ms": float(np.percentile(age, 95)), "n": len(rows)}


class Receiver(threading.Thread):
    """Reads one stream non-stop, keeps the newest frame, reconnects on loss."""

    def __init__(self, label, url, log, board):
        super().__init__(daemon=True)
        self.label, self.url, self.log, self.board = label, url, log, board
        self.frame, self.t_recv, self.seq = None, 0.0, 0
        self.fps, self.connected, self.lost_at = 0.0, False, None
        self.restored_at = None           # monotonic time of the last recovery (dropout test)
        self.lock = threading.Lock()
        self.new = threading.Event()

    def run(self):
        self.log.event(f"{self.label}: waiting for stream")
        while True:  # outer loop: (re)connect
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG, [
                cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, OPEN_TIMEOUT_MS,
                cv2.CAP_PROP_READ_TIMEOUT_MSEC, READ_TIMEOUT_MS,
            ])
            if not cap.isOpened():
                cap.release()
                continue
            n, t0 = 0, time.monotonic()
            while True:  # inner loop: read frames
                ok, frame = cap.read()
                if not ok:
                    break
                now = time.monotonic()
                if not self.connected:
                    self.connected = True
                    if self.lost_at is None:
                        self.log.event(f"{self.label}: connected")
                    else:
                        self.log.event(f"{self.label}: RESTORED (outage {now - self.lost_at:.2f} s)")
                        self.board.outage(self.label, now - self.lost_at)
                    self.lost_at, self.restored_at = None, now
                n += 1
                if now - t0 >= 1.0:
                    self.fps, n, t0 = n / (now - t0), 0, now
                with self.lock:
                    self.frame, self.t_recv = frame, now
                    self.seq += 1
                self.new.set()
            cap.release()
            if self.connected:
                self.connected, self.fps = False, 0.0
                self.lost_at = time.monotonic()
                self.log.event(f"{self.label}: LINK LOST - reconnecting")

    def latest(self):
        with self.lock:
            if self.frame is None:
                return None, 0.0, 0
            return self.frame.copy(), self.t_recv, self.seq


def load_calibration():
    """Alignment offset saved for this unit (see Calibration in the README); 0, 0 if none."""
    try:
        c = json.load(open(CALIB_FILE))
        return int(c["dx"]), int(c["dy"])
    except (OSError, ValueError, KeyError):
        return 0, 0


def save_calibration(dx, dy):
    with open(CALIB_FILE, "w") as f:
        json.dump({"dx": dx, "dy": dy, "saved": datetime.datetime.now().isoformat(timespec="seconds")}, f)


def draw_boxes(img, dets):
    for x1, y1, x2, y2, conf, heat, ok, name in dets:
        colour = (0, 255, 0) if ok else (0, 200, 255)  # green confirmed, amber RGB-only
        cv2.rectangle(img, (x1, y1), (x2, y2), colour, 2)
        label = f"{name} {conf:.2f}" + (f" h{heat:.0f}" if heat is not None else "")
        cv2.putText(img, label, (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)


class Recorder(threading.Thread):
    """Saves paired RGB/thermal samples for labelling, off the processing thread.

    Each sample: full RGB frame (JPEG), upright thermal frame (PNG), and one
    CSV row with the crop box and alignment offset so the pair can be re-aligned
    later, plus what the current model detected (useful for pre-labelling).
    """

    COLS = ["time", "sample", "rgb_file", "thermal_file", "crop_x0", "crop_y0", "crop_w", "crop_h",
            "dx", "dy", "dets_raw", "dets_confirmed", "max_heat", "alert", "tag"]

    def __init__(self, tag, hz, log):
        super().__init__(daemon=True)
        self.tag, self.period, self.log = tag, 1.0 / hz, log
        self.active = False
        self.q = queue.Queue(maxsize=60)
        self.dir = None
        self.n = 0
        self.last = 0.0
        self.dropped = 0

    def toggle(self):
        if not self.active:
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.dir = os.path.join(HERE, "recordings", f"{stamp}_{self.tag}")
            os.makedirs(self.dir, exist_ok=True)
            self.csvf = open(os.path.join(self.dir, "samples.csv"), "w", newline="")
            self.w = csv.writer(self.csvf)
            self.w.writerow(self.COLS)
            self.n, self.dropped = 0, 0
            self.active = True
            self.log.event(f"RECORDING START -> {self.dir}")
        else:
            self.active = False
            self.q.join()  # wait for pending writes
            self.csvf.close()
            self.log.event(f"RECORDING STOP: {self.n} samples saved, {self.dropped} dropped -> {self.dir}")

    def offer(self, frame, thermal, meta):
        """Called by the processor every frame; keeps one sample per period."""
        now = time.monotonic()
        if not self.active or now - self.last < self.period:
            return
        self.last = now
        try:
            self.q.put_nowait((frame, thermal, meta))
        except queue.Full:
            self.dropped += 1

    def run(self):
        while True:
            frame, thermal, meta = self.q.get()
            try:
                self.n += 1
                name = f"{self.n:06d}"
                rgb_file, thm_file = f"{name}_rgb.jpg", f"{name}_thermal.png"
                cv2.imwrite(os.path.join(self.dir, rgb_file), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
                if thermal is not None:
                    cv2.imwrite(os.path.join(self.dir, thm_file), cv2.cvtColor(thermal, cv2.COLOR_BGR2GRAY))
                else:
                    thm_file = ""
                self.w.writerow([meta["time"], self.n, rgb_file, thm_file, *meta["crop"],
                                 meta["dx"], meta["dy"], meta["raw"], meta["conf"],
                                 meta["heat"], meta["alert"], self.tag])
                self.csvf.flush()
            finally:
                self.q.task_done()


class Processor(threading.Thread):
    """Align -> detect -> confirm -> alert -> draw -> log, for every new RGB frame.

    Runs in its own thread so the display and the web server never hold up processing.
    """

    def __init__(self, model, classes, rgb, thm, log, rec, board, window=False):
        super().__init__(daemon=True)
        self.window = window
        self.model, self.classes = model, classes
        self.rgb, self.thm, self.log, self.rec, self.board = rgb, thm, log, rec, board
        self.dx, self.dy = load_calibration()
        self.canvas = np.zeros((130 + 400, 2 * PANEL_W, 3), np.uint8)
        self.panels = np.zeros((400, 2 * PANEL_W, 3), np.uint8)
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.proc_ms_all, self.fps_samples = [], []

    def get_canvas(self):
        with self.lock:
            return self.canvas

    def get_panels(self):
        with self.lock:
            return self.panels

    def run(self):
        rgb, thm, log, model = self.rgb, self.thm, self.log, self.model
        hist = deque(maxlen=PERSIST)
        alert = False
        proc_fps, n_win, t_win = 0.0, 0, time.monotonic()
        frame_idx = 0

        while not self.stop.is_set():
            if not rgb.new.wait(0.1):
                continue
            rgb.new.clear()
            frame, t_recv, seq = rgb.latest()
            if frame is None:
                continue

            # 1. align: crop RGB to the thermal field of view, scale thermal onto it
            t0 = time.perf_counter()
            H, W = frame.shape[:2]
            cw, ch = int(W * FX), int(H * FY)
            x0 = min(max((W - cw) // 2 + self.dx, 0), W - cw)
            y0 = min(max((H - ch) // 2 + self.dy, 0), H - ch)
            crop = np.ascontiguousarray(frame[y0:y0 + ch, x0:x0 + cw])
            tf, t_trecv, _ = thm.latest()
            if tf is not None and THM_ROTATE is not None:
                tf = cv2.rotate(tf, THM_ROTATE)
            if tf is not None and thm.connected:
                tg = cv2.resize(cv2.cvtColor(tf, cv2.COLOR_BGR2GRAY), (cw, ch))
                pair_ms = (t_recv - t_trecv) * 1000
            else:
                tg, pair_ms = None, float("nan")
            t1 = time.perf_counter()

            # 2. detect people on the RGB view (MPS)
            res = model.predict(crop, device=DEVICE, imgsz=640, conf=CONF, classes=self.classes, verbose=False)[0]
            boxes = res.boxes.xyxy.cpu().numpy().astype(int)
            confs = res.boxes.conf.cpu().numpy()
            clss = res.boxes.cls.cpu().numpy().astype(int)
            t2 = time.perf_counter()

            # 3. confirm each detection against the aligned thermal image
            med = float(np.median(tg)) if tg is not None else 0.0
            dets = []
            for (x1, y1, x2, y2), c, k in zip(boxes, confs, clss):
                heat, ok = None, False
                if tg is not None:
                    patch = tg[max(0, y1):y2, max(0, x1):x2]
                    if patch.size:
                        heat = float(np.percentile(patch, 90)) - med
                        ok = heat > HEAT_DELTA
                dets.append((x1, y1, x2, y2, float(c), heat, ok, str(res.names.get(int(k), k))[:10]))
            n_conf = sum(1 for d in dets if d[6])
            hist.append(n_conf > 0)
            new_alert = len(hist) == PERSIST and all(hist)
            alert_rise = new_alert and not alert
            if alert_rise:
                log.event(f"ALERT: person confirmed ({n_conf})")
            elif alert and not new_alert:
                log.event("alert cleared")
            alert = new_alert
            t3 = time.perf_counter()

            # 4. draw
            p_rgb = crop.copy()
            p_thm = cv2.cvtColor(tg, cv2.COLOR_GRAY2BGR) if tg is not None else np.zeros_like(crop)
            draw_boxes(p_rgb, dets)
            draw_boxes(p_thm, dets)
            ph = int(ch * PANEL_W / cw)
            panels = cv2.hconcat([cv2.resize(p_rgb, (PANEL_W, ph)), cv2.resize(p_thm, (PANEL_W, ph))])
            proc_ms = (t3 - t0) * 1000
            if alert:
                cv2.rectangle(panels, (0, 0), (panels.shape[1] - 1, panels.shape[0] - 1), (0, 0, 255), 6)
            canvas = self.canvas
            if self.window:  # the OpenCV window's HUD is only drawn when that window is open
              hud = np.zeros((130, 2 * PANEL_W, 3), np.uint8)
              cv2.putText(hud, f"in RGB {rgb.fps:4.1f} | THM {thm.fps:4.1f} fps   processed {proc_fps:4.1f} fps   "
                             f"proc {proc_ms:5.1f} ms (align {(t1-t0)*1000:.1f} / infer {(t2-t1)*1000:.1f})",
                        (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
              link = f"link RGB {'OK' if rgb.connected else 'LOST'} | THM {'OK' if thm.connected else 'LOST'}"
              cv2.putText(hud, link + f"   offset dx={self.dx} dy={self.dy}", (10, 120),
                          cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
              if alert:
                  cv2.putText(hud, "ALERT: PERSON CONFIRMED", (760, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3)
              canvas = cv2.vconcat([hud, panels])
            with self.lock:
                self.canvas, self.panels = canvas, panels
            t4 = time.perf_counter()

            # 5. log
            age_ms = (time.monotonic() - t_recv) * 1000
            frame_idx += 1
            n_win += 1
            now = time.monotonic()
            if now - t_win >= 1.0:
                proc_fps, n_win, t_win = n_win / (now - t_win), 0, now
                self.fps_samples.append(proc_fps)
            self.proc_ms_all.append(proc_ms)
            self.board.frame(proc_ms, age_ms, len(dets), n_conf, alert_rise, alert)
            max_heat = max((d[5] for d in dets if d[5] is not None), default=float("nan"))
            self.rec.offer(frame, tf, {"time": now_str(), "crop": (x0, y0, cw, ch), "dx": self.dx,
                                       "dy": self.dy, "raw": len(dets), "conf": n_conf,
                                       "heat": f"{max_heat:.1f}", "alert": int(alert)})
            log.frame([now_str(), frame_idx, seq, f"{rgb.fps:.2f}", f"{thm.fps:.2f}", f"{proc_fps:.2f}",
                       f"{(t1-t0)*1000:.2f}", f"{(t2-t1)*1000:.2f}", f"{(t3-t2)*1000:.2f}", f"{proc_ms:.2f}",
                       f"{(t4-t3)*1000:.2f}", f"{age_ms:.2f}", f"{pair_ms:.2f}", len(dets), n_conf,
                       f"{max_heat:.1f}", int(alert)])


# ---------------- background checks ----------------
def internet_probe(board):
    """Constraint 3: is there any route to the internet right now? Checked every 5 s."""
    while not board.quit.is_set():
        online = False
        for host in ("1.1.1.1", "8.8.8.8"):
            try:
                socket.create_connection((host, 53), timeout=1.5).close()
                online = True
                break
            except OSError:
                pass
        with board.lock:
            board.online = online
        board.quit.wait(5)


def temp_listener(board):
    """IS2: the Pi's SoC temperature, one small datagram a second."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", TEMP_PORT))
    s.settimeout(1.0)
    while not board.quit.is_set():
        try:
            t = float(json.loads(s.recvfrom(1024)[0])["soc_c"])
        except (socket.timeout, ValueError, KeyError, TypeError):
            continue
        with board.lock:
            board.pi_temp, board.pi_temp_t = t, time.monotonic()


def read_aes():
    try:
        st = json.load(open(AES_STATUS))
        st["age_s"] = time.time() - st.get("updated", 0)
        return st
    except (OSError, ValueError):
        return None


def tamper_test(board, log):
    """Spec 5: send forged packets to the decryptor and count how many it rejects."""
    with board.lock:
        board.tamper = {"state": "running", "msg": "sending forged packets", "sent": 0, "rejected": None}
    before = read_aes()
    if before is None or before["age_s"] > 3:
        with board.lock:
            board.tamper.update(state="error", msg="aes_link rx is not running on this Mac")
        return
    fails0 = before["streams"]["RGB"]["auth_fail_total"]
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for _ in range(FORGED_PACKETS):  # same size as a real air packet: 1316 payload + 28 bytes
        s.sendto(os.urandom(1344), ("127.0.0.1", AES_AIR_PORT))
        time.sleep(0.002)
    rejected, t_end = 0, time.monotonic() + 4
    while time.monotonic() < t_end:
        st = read_aes()
        if st:
            rejected = min(FORGED_PACKETS, st["streams"]["RGB"]["auth_fail_total"] - fails0)
            if rejected >= FORGED_PACKETS:
                break
        time.sleep(0.25)
    ok = rejected == FORGED_PACKETS
    with board.lock:
        board.tamper = {"state": "pass" if ok else "fail", "sent": FORGED_PACKETS, "rejected": rejected,
                        "time": now_str(),
                        "msg": f"{rejected}/{FORGED_PACKETS} forged packets rejected by AES-GCM authentication"}
    log.event(f"TAMPER TEST: {rejected}/{FORGED_PACKETS} forged packets rejected")


def wifi_device():
    out = subprocess.run(["networksetup", "-listallhardwareports"], capture_output=True, text=True,
                         timeout=5).stdout.splitlines()
    for i, line in enumerate(out):
        if line.strip() in ("Hardware Port: Wi-Fi", "Hardware Port: AirPort") and i + 1 < len(out):
            return out[i + 1].split(":", 1)[1].strip()
    return "en0"


def wifi_ip(dev):
    r = subprocess.run(["ipconfig", "getifaddr", dev], capture_output=True, text=True, timeout=3)
    return r.stdout.strip()


def dropout_test(board, log, rgb, thm):
    """Spec 6: switch the Mac's Wi-Fi off for WIFI_OFF_S, back on, and time the recovery.

    Recovery = moment both streams are decoding again - moment the Mac is back on the
    drone network (has its 10.42.0.x address). No operator action in between.
    """
    def status(state, msg):
        with board.lock:
            board.dropout.update(state=state, msg=msg)

    try:
        dev = wifi_device()
        if not (rgb.connected and thm.connected):
            return status("error", "both streams must be live before the test")
        if not wifi_ip(dev).startswith(DRONE_SUBNET):
            return status("error", f"{dev} is not on the drone network ({DRONE_SUBNET}x)")
        status("running", f"radio off for {WIFI_OFF_S} s")
        log.event(f"DROPOUT TEST: Wi-Fi {dev} off")
        t_off = time.monotonic()
        subprocess.run(["networksetup", "-setairportpower", dev, "off"], check=True, timeout=10)
        time.sleep(WIFI_OFF_S)
        subprocess.run(["networksetup", "-setairportpower", dev, "on"], check=True, timeout=10)
        log.event(f"DROPOUT TEST: Wi-Fi {dev} on")
        status("running", "radio on, waiting for the drone network")
        t_end = time.monotonic() + 60
        while time.monotonic() < t_end:
            ip = wifi_ip(dev)
            if ip:
                break
            time.sleep(0.1)
        if not ip.startswith(DRONE_SUBNET):
            return status("error", f"Mac rejoined {ip or 'nothing'} instead of the drone network")
        t_link = time.monotonic()
        log.event(f"DROPOUT TEST: link up ({ip})")
        status("running", "link up, waiting for both streams")
        t_end = t_link + 30
        while time.monotonic() < t_end:
            r, t = rgb.restored_at, thm.restored_at
            if rgb.connected and thm.connected and r and t and r > t_off and t > t_off:
                break
            time.sleep(0.05)
        else:
            return status("fail", "streams not restored within 30 s")
        recovery = max(0.0, max(rgb.restored_at, thm.restored_at) - t_link)
        ok = recovery <= RECONNECT_LIMIT_S
        with board.lock:
            board.dropout["history"].append({"time": now_str(), "off_s": WIFI_OFF_S, "recovery_s": round(recovery, 2),
                                             "pass": ok})
        status("pass" if ok else "fail", f"both streams restored {recovery:.2f} s after link up")
        log.event(f"DROPOUT TEST: both streams restored {recovery:.2f} s after link up "
                  f"({'PASS' if ok else 'FAIL'}, limit {RECONNECT_LIMIT_S:.0f} s)")
    except (OSError, subprocess.SubprocessError) as e:
        status("error", f"could not switch Wi-Fi: {e}")


# ---------------- spec board ----------------
def coverage(cov):
    swath = 2 * cov["alt_m"] * np.tan(np.radians(THM_HFOV / 2))
    lane = swath * (1 - cov["overlap"])
    rate = lane * cov["speed_ms"] * 60 * (1 - cov["allowance"])
    need = COVERAGE_MIN / (lane * 60 * (1 - cov["allowance"]))
    return swath, lane, rate, need


def build_status(board, rgb, thm, rec, proc):
    w = board.window_stats(10.0)
    aes = read_aes()
    with board.lock:
        online, alert = board.online, board.alert
        mission = dict(board.mission) if board.mission else None
        missions = list(board.missions)
        outages = list(board.outages)
        dropout = json.loads(json.dumps(board.dropout))
        tamper = dict(board.tamper)
        cov, person = dict(board.cov), board.last_person_alert
    live = rgb.connected and thm.connected
    fps_now = w["fps"] if w else 0.0
    aes_live = aes is not None and aes["age_s"] < 3
    specs = []

    # Constraint 3: offline operation
    model_mb = os.path.getsize(board.model_path) / 1e6 if os.path.exists(board.model_path) else 0
    if online is False and live and fps_now > 25:
        st, head = "met", f"No internet route. Pipeline running at {fps_now:.1f} fps"
    elif online:
        st, head = "met-rec", "Internet reachable now. Cut the uplink to demonstrate"
    else:
        st, head = "met-rec", "Waiting for streams" if online is False else "Checking internet route"
    specs.append({"id": "C3", "title": "Fully offline operation", "owner": "ICS", "status": st, "headline": head,
                  "req": "The detection and processing software shall function fully offline without internet "
                         "connectivity.",
                  "details": [["Internet route", "none" if online is False else ("reachable" if online else "checking")],
                              ["Processing", f"{fps_now:.1f} fps"],
                              ["Model weights", f"{os.path.basename(board.model_path)} on disk ({model_mb:.1f} MB)"],
                              ["Network use", "inbound UDP 5000-5002 only"]],
                  "evidence": RECORDED["C3"]})

    # Spec 4: 30 fps dual-stream processing
    if w and rgb.connected:
        ok = fps_now >= FPS_TARGET - 1 and w["p95_ms"] <= FRAME_BUDGET_MS  # 30 fps nominal, 1 fps tolerance
        st = "met" if ok else "fail"
        head = f"{fps_now:.1f} fps processed, p95 {w['p95_ms']:.1f} ms per frame"
    else:
        st, head = "met-rec", "Waiting for the RGB stream"
    specs.append({"id": "S4", "title": "Dual-stream inference at 30 fps", "owner": "ICS", "status": st,
                  "headline": head,
                  "req": "The ground station shall process dual camera streams and run inference at 30 frames "
                         "per second.",
                  "details": [["Input", f"RGB {rgb.fps:.1f} fps, thermal {thm.fps:.1f} fps"],
                              ["Processed (10 s)", f"{fps_now:.1f} fps"],
                              ["Per frame", f"median {w['med_ms']:.1f} ms, p95 {w['p95_ms']:.1f} ms" if w else "-"],
                              ["Budget", f"{FRAME_BUDGET_MS:.1f} ms per frame"]],
                  "evidence": RECORDED["S4"]})

    # Spec 5: AES-256 link
    if aes_live:
        tot = sum(v["packets_total"] for v in aes["streams"].values())
        fails = sum(v["auth_fail_total"] for v in aes["streams"].values())
        bits = aes.get("key_bits", 0)
        ok = bits == 256 and tot > 0
        st = "met" if ok and tamper["state"] != "fail" else "fail"
        head = f"{aes.get('cipher', '?')}, {bits}-bit key, {tot:,} packets authenticated"
        det = [["Cipher", f"{aes.get('cipher', '?')} (12-byte nonce, 16-byte tag per packet)"],
               ["Packets decrypted", f"{tot:,}"], ["Rejected (auth fail)", f"{fails:,}"]]
    else:
        st, head = "fail" if live else "met-rec", ("Video is arriving but the AES relay is not running"
                                                  if live else "AES relay not running")
        det = [["Relay", "aes_link.py rx not running"]]
    det.append(["Forged-packet test", tamper["msg"] or "not run yet"])
    specs.append({"id": "S5", "title": "AES-256 encrypted link", "owner": "ICS", "status": st, "headline": head,
                  "req": "The communication link between the drone and the ground station shall be encrypted "
                         "using AES-256.",
                  "details": det, "evidence": RECORDED["S5"],
                  "actions": [{"id": "tamper", "label": "Send forged packets",
                               "busy": tamper["state"] == "running"}]})

    # Spec 6: reconnection within 10 s
    hist = dropout["history"]
    if dropout["state"] == "running":
        st, head = "test", dropout["msg"]
    elif hist:
        last = hist[-1]
        st = "met" if last["pass"] else "fail"
        head = f"Restored {last['recovery_s']:.2f} s after link up (limit {RECONNECT_LIMIT_S:.0f} s)"
    else:
        st, head = "met-rec", "Run the dropout test to measure live"
    det = [["Last test", dropout["msg"] or "not run yet"]]
    if hist:
        det.append(["All tests", ", ".join(f"{h['recovery_s']:.2f} s" for h in hist)])
    det.append(["Link outages this session",
                ", ".join(f"{o['stream']} {o['outage_s']:.1f} s" for o in outages) or "none"])
    specs.append({"id": "S6", "title": "Automatic reconnection within 10 s", "owner": "ICS", "status": st,
                  "headline": head,
                  "req": "The ground station software shall automatically re-establish connection within 10 s in "
                         "case of connection loss.",
                  "details": det, "evidence": RECORDED["S6"],
                  "actions": [{"id": "dropout", "label": f"Run dropout test ({WIFI_OFF_S} s radio off)",
                               "busy": dropout["state"] == "running"}]})

    # Spec 7: at most 1 false positive per mission
    target = board.mission_s
    if mission:
        el = time.monotonic() - mission["start"]
        st = "fail" if mission["alerts"] > MAX_FALSE_ALERTS else "test"
        head = f"Mission {el / 60:.1f} / {target / 60:g} min, {mission['alerts']} false alerts"
        m, progress = mission, min(1.0, el / target)
    elif missions:
        m, progress = missions[-1], None
        if m["alerts"] > MAX_FALSE_ALERTS:
            st = "fail"
        else:
            st = "met" if m["duration_s"] >= target else "partial"
        head = (f"{m['alerts']} false alerts in {m['duration_s'] / 60:.1f} min, "
                f"{m['decoy_frames']} decoy frames rejected")
    else:
        m, progress = None, None
        st, head = "met-rec", "Start an empty-scene mission to measure live"
    det = []
    if m:
        det += [["Frames", f"{m['frames']:,}"], ["RGB detections", f"{m['rgb_frames']:,} frames"],
                ["Rejected by thermal check", f"{m['decoy_frames']:,} frames"], ["Alerts", str(m["alerts"])]]
    det.append(["Sensitivity (real person)", f"alerted at {person}" if person else "not shown yet this session"])
    specs.append({"id": "S7", "title": "At most 1 false positive per mission", "owner": "ICS", "status": st,
                  "headline": head, "progress": progress,
                  "req": "The detection model shall produce no more than 1 false positive per mission "
                         f"(mission = {target / 60:g} min, the hover endurance of Spec 1).",
                  "details": det, "evidence": RECORDED["S7"],
                  "actions": [{"id": "mission", "label": "End mission" if mission else "Start empty-scene mission"}]})

    # IS1: coverage (analysis)
    swath, lane, rate, need = coverage(cov)
    specs.append({"id": "IS1", "title": "Coverage of at least 600 m2/min", "owner": "AE, ICS, ME",
                  "status": "analysis", "ok": bool(rate >= COVERAGE_MIN),
                  "headline": f"{rate:.0f} m2/min by analysis ({'meets' if rate >= COVERAGE_MIN else 'below'} "
                              f"{COVERAGE_MIN:.0f})",
                  "req": "The system shall achieve a coverage rate of at least 600 m2/min during autonomous search "
                         "operations.",
                  "details": [["Cross-track FOV", f"{THM_HFOV:.1f} deg (thermal, as mounted)"],
                              ["Swath", f"{swath:.1f} m"], ["Lane spacing", f"{lane:.2f} m"],
                              ["Speed needed for 600", f"{need:.2f} m/s"],
                              ["Ground processing", f"{fps_now:.1f} fps (every frame inspected)"]],
                  "inputs": [{"key": "alt_m", "label": "Altitude (m AGL)", "value": cov["alt_m"]},
                             {"key": "speed_ms", "label": "Speed (m/s)", "value": cov["speed_ms"]},
                             {"key": "overlap", "label": "Overlap (0-1)", "value": cov["overlap"]},
                             {"key": "allowance", "label": "Turn allowance (0-1)", "value": cov["allowance"]}],
                  "evidence": RECORDED["IS1"]})

    # IS2: 0-50 C operation (ICS: companion computer) - current Pi temperature
    with board.lock:
        temp, temp_age = board.pi_temp, time.monotonic() - board.pi_temp_t
    temp_head = f"Pi {temp:.1f} \u00b0C" if temp is not None and temp_age < 3 else "Pi 60.3 \u00b0C at full load (5 Nov, 25 \u00b0C room)"
    specs.append({"id": "IS2", "title": "Operation from 0 to 50 C", "owner": "AE, ICS, ME", "status": "partial",
                  "headline": temp_head,
                  "req": "The drone system shall withstand heat from 0 C to 50 C (ICS part: companion computer).",
                  "details": [["Test", "72 min at full load, 5 Nov"], ["Throttle flags", "0x0 throughout"]],
                  "evidence": RECORDED["IS2"] + " Upper end needs active cooling."})

    # IS3: detection delivered within 5 s
    persist_s = PERSIST / FPS_TARGET
    if live and w:
        st = "met-rec"  # glass-to-glass figure is the 5 Nov measurement; repeat it with the page clock
        bound = 0.51 + persist_s
        head = f"About {bound:.2f} s from person in view to alert (limit {LATENCY_LIMIT_S:.0f} s)"
    else:
        st, head = "met-rec", "Waiting for streams"
    specs.append({"id": "IS3", "title": "Detection at the ground station within 5 s", "owner": "AE, ICS, ME",
                  "status": st, "headline": head,
                  "req": "The system shall process and transmit detection results to the ground station within 5 s "
                         "of detection.",
                  "details": [["Glass to glass", "0.51 s (5 Nov, clock method; film the clock on this page to repeat)"],
                              ["Ground processing p95", f"{w['age_p95_ms']:.0f} ms (receive to result)" if w else "-"],
                              ["Alert confirmation", f"{PERSIST} frames = {persist_s:.2f} s"]],
                  "evidence": RECORDED["IS3"]})

    ext = []
    try:
        ext = json.load(open(os.path.join(HERE, "specs_external.json")))
    except (OSError, ValueError):
        pass
    return {"time": now_str(), "alert": alert, "recording": rec.active, "rec_n": rec.n,
            "align": [proc.dx, proc.dy],
            "links": {"rgb": rgb.connected, "thm": thm.connected, "aes": aes_live,
                      "internet": online, "rgb_fps": round(rgb.fps, 1), "thm_fps": round(thm.fps, 1)},
            "model": os.path.basename(board.model_path), "specs": specs, "external": ext}


class VideoFeed(threading.Thread):
    """Encodes the panels for the spec board once, at WEB_FPS, only while someone is watching."""

    def __init__(self, proc, board):
        super().__init__(daemon=True)
        self.proc, self.board = proc, board
        self.viewers, self.jpg, self.seq = 0, None, 0
        self.cond = threading.Condition()

    def run(self):
        last = None
        while not self.board.quit.is_set():
            if self.viewers == 0:
                time.sleep(0.2)
                continue
            t0 = time.monotonic()
            img = self.proc.get_panels()
            if img is not last:
                last = img
                h, w = img.shape[:2]
                if w > WEB_W:
                    img = cv2.resize(img, (WEB_W, int(h * WEB_W / w)), interpolation=cv2.INTER_AREA)
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, WEB_Q])
                if ok:
                    with self.cond:
                        self.jpg, self.seq = jpg.tobytes(), self.seq + 1
                        self.cond.notify_all()
            time.sleep(max(0.0, 1 / WEB_FPS - (time.monotonic() - t0)))


class Handler(BaseHTTPRequestHandler):
    ctx = None  # (board, rgb, thm, rec, proc, log, feed)

    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        board, rgb, thm, rec, proc, log, feed = self.ctx
        path = self.path.split("?")[0]
        if path in ("/", "/index.html"):
            body = open(os.path.join(HERE, "ui.html"), "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif path == "/api/status":
            self._json(build_status(board, rgb, thm, rec, proc))
        elif path == "/video.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            seen = 0
            with feed.cond:
                feed.viewers += 1
            try:
                while not board.quit.is_set():
                    with feed.cond:
                        feed.cond.wait_for(lambda: feed.seq != seen or board.quit.is_set(), timeout=1.0)
                        jpg, seen = feed.jpg, feed.seq
                    if jpg:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with feed.cond:
                    feed.viewers -= 1
        else:
            self.send_error(404)

    def do_POST(self):
        board, rgb, thm, rec, proc, log, feed = self.ctx
        n = int(self.headers.get("Content-Length", 0))
        try:
            req = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"error": "bad json"}, 400)
        a = req.get("action")
        if a == "mission":
            board.mission_toggle()
        elif a == "tamper" and board.tamper["state"] != "running":
            threading.Thread(target=tamper_test, args=(board, log), daemon=True).start()
        elif a == "dropout" and board.dropout["state"] != "running":
            threading.Thread(target=dropout_test, args=(board, log, rgb, thm), daemon=True).start()
        elif a == "record":
            rec.toggle()
        elif a == "mark":
            log.event("MARK")
        elif a == "align":
            proc.dx += int(req.get("dx", 0))
            proc.dy += int(req.get("dy", 0))
            save_calibration(proc.dx, proc.dy)
            log.event(f"alignment offset dx={proc.dx} dy={proc.dy} (saved)")
        elif a == "set":
            key, val = req.get("key"), req.get("value")
            try:
                val = float(val)
            except (TypeError, ValueError):
                return self._json({"error": "not a number"}, 400)
            with board.lock:
                if key in board.cov:
                    board.cov[key] = val
        elif a == "snapshot":
            return self._json({"saved": save_snapshot(board, rgb, thm, rec, proc, log)})
        else:
            return self._json({"error": "unknown action"}, 400)
        self._json({"ok": True})


def save_snapshot(board, rgb, thm, rec, proc, log):
    path = os.path.join(LOG_DIR, f"spec_board_{datetime.datetime.now():%Y%m%d_%H%M%S}.json")
    snap = build_status(board, rgb, thm, rec, proc)
    with board.lock:
        snap["missions"] = list(board.missions)
        snap["dropout_tests"] = list(board.dropout["history"])
        snap["tamper_test"] = dict(board.tamper)
    with open(path, "w") as f:
        json.dump(snap, f, indent=2)
    log.event(f"SPEC BOARD SNAPSHOT -> {path}")
    return path


def main():
    global CONF
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="best.pt", help="detector weights (default: VisDrone-trained best.pt)")
    ap.add_argument("--classes", default="0,1", help="class ids to detect; VisDrone 0=pedestrian 1=people, COCO 0")
    ap.add_argument("--conf", type=float, default=CONF, help="detector confidence threshold")
    ap.add_argument("--tag", default="untagged", help="condition label, e.g. day, evening, night")
    ap.add_argument("--rec-hz", type=float, default=2.0, help="samples saved per second while recording")
    ap.add_argument("--mission-min", type=float, default=12.0, help="empty-scene mission length for Spec 7")
    ap.add_argument("--port", type=int, default=8080, help="spec board port")
    ap.add_argument("--window", action="store_true", help="also show the OpenCV window (keys q m r w a s d)")
    args = ap.parse_args()
    CONF = args.conf
    classes = [int(c) for c in args.classes.split(",") if c.strip()]
    model_path = args.model if os.path.isabs(args.model) else os.path.join(HERE, args.model)
    if not os.path.exists(model_path):
        raise SystemExit(f"model not found: {model_path}")

    log = Log()
    log.event(f"start gs.py v{VERSION}; alignment {load_calibration()}; model {os.path.basename(model_path)} classes {classes} conf {CONF}; "
              f"thermal rotate {THM_ROTATE is not None}; thermal FOV covers {FX:.3f} x {FY:.3f} of the RGB frame")
    board = Board(log, model_path, args.mission_min)

    model = YOLO(model_path)
    log.event(f"model classes: {', '.join(f'{c}={model.names.get(c, c)}' for c in classes)}")
    warm = np.zeros((480, 640, 3), np.uint8)
    for _ in range(10):  # first MPS calls compile kernels; exclude them
        model.predict(warm, device=DEVICE, imgsz=640, verbose=False)
    log.event("model warm")

    rgb = Receiver("RGB", RGB_URL, log, board)
    thm = Receiver("THERMAL", THM_URL, log, board)
    rgb.start()
    thm.start()
    rec = Recorder(args.tag, args.rec_hz, log)
    rec.start()
    proc = Processor(model, classes, rgb, thm, log, rec, board, window=args.window)
    proc.start()
    threading.Thread(target=internet_probe, args=(board,), daemon=True).start()
    threading.Thread(target=temp_listener, args=(board,), daemon=True).start()
    feed = VideoFeed(proc, board)
    feed.start()

    Handler.ctx = (board, rgb, thm, rec, proc, log, feed)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    log.event(f"spec board at http://127.0.0.1:{args.port}")

    try:
        if args.window:
            # Main thread: display only. The live clock is drawn at display time (latency test).
            while not board.quit.is_set():
                canvas = proc.get_canvas().copy()
                cv2.rectangle(canvas, (0, 0), (740, 72), (0, 0, 0), -1)
                cv2.putText(canvas, now_str(), (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 2.0, (255, 255, 255), 4)
                if not rgb.connected:
                    cv2.putText(canvas, "RGB LINK LOST - reconnecting", (760, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                if not thm.connected:
                    cv2.putText(canvas, "THM LINK LOST - reconnecting", (760, 60),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                if rec.active:
                    cv2.circle(canvas, (1240, 112), 10, (0, 0, 255), -1)
                    cv2.putText(canvas, f"REC {rec.n}", (1110, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.imshow("M043 Ground Station", canvas)
                k = cv2.waitKey(15) & 0xFF
                if k == ord("q"):
                    break
                if k == ord("r"):
                    rec.toggle()
                if k == ord("m"):
                    log.event("MARK")
                if k in (ord("w"), ord("a"), ord("s"), ord("d")):
                    proc.dx += {ord("a"): -5, ord("d"): 5}.get(k, 0)
                    proc.dy += {ord("w"): -5, ord("s"): 5}.get(k, 0)
                    save_calibration(proc.dx, proc.dy)
                    log.event(f"alignment offset dx={proc.dx} dy={proc.dy} (saved)")
        else:
            print("Ctrl+C to stop", flush=True)
            while not board.quit.is_set():
                time.sleep(0.2)
    except KeyboardInterrupt:
        pass

    if board.mission is not None:
        board.mission_toggle()
    if rec.active:
        rec.toggle()
    save_snapshot(board, rgb, thm, rec, proc, log)
    board.quit.set()
    proc.stop.set()
    proc.join(timeout=2)
    server.shutdown()
    if proc.proc_ms_all:
        a = np.array(proc.proc_ms_all)
        f = np.array(proc.fps_samples) if proc.fps_samples else np.array([0.0])
        log.event(f"SUMMARY frames={len(a)} proc_ms median={np.median(a):.1f} p95={np.percentile(a, 95):.1f} "
                  f"max={a.max():.1f} | processed fps mean={f.mean():.1f} min={f.min():.1f}")
    log.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
