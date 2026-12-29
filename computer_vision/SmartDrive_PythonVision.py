#!/usr/bin/env python3
"""
SmartDrive Vision - camera verification for harsh braking.

Runs on the laptop. Reads the phone camera (Iriun / IruCam feed), detects
humans, animals, cars and bikes in front of the car using YOLOv8, and
answers the ESP32 when harsh braking is reported:
    object ahead  -> EMERGENCY BRAKE, no penalty
    no object     -> penalty stays on the ESP32 score

Usage:
    python SmartDrive_PythonVision.py --find-camera
    python SmartDrive_PythonVision.py --camera 1 --esp http://192.168.1.6
"""

import argparse
import collections
import csv
import os
import sys
import threading
import time
from datetime import datetime

import cv2
import requests
from ultralytics import YOLO

# ============================================================
#                          SETTINGS
# ============================================================
CAMERA_INDEX   = 0                       # find yours with --find-camera
ESP32_URL      = "http://192.168.1.10"    # IP shown in ESP32 Serial Monitor
MODEL_PATH     = "yolov8n.pt"            # downloaded automatically on first run
CONF_THRESH    = 0.45
IMG_SIZE       = 640
FRONT_LEFT     = 0.20                    # "in front" band, fraction of frame width
FRONT_RIGHT    = 0.80
MIN_BOX_HEIGHT = 0.10                    # object must fill at least 10% of frame height
MIN_HITS       = 3                       # in-front detections needed for "object ahead"
LOOK_BACK_S    = 2.0                     # camera history kept before the brake report
LOOK_AHEAD_S   = 1.2                     # keep watching this long after the report
POLL_S         = 0.15                    # ESP32 polling interval
HTTP_TIMEOUT_S = 0.8
LOG_FILE       = "brake_verdicts.csv"

# COCO class IDs used by YOLOv8 -> SmartDrive categories
TARGETS = {
    0:  "Human",
    1:  "Bike",   3:  "Bike",                       # bicycle, motorcycle
    2:  "Car",    5:  "Car",    7:  "Car",          # car, bus, truck
    14: "Animal", 15: "Animal", 16: "Animal", 17: "Animal", 18: "Animal",
    19: "Animal", 20: "Animal", 21: "Animal", 22: "Animal", 23: "Animal",
}
COLORS = {
    "Human":  (0, 255, 255),
    "Animal": (0, 165, 255),
    "Car":    (255, 128, 0),
    "Bike":   (255, 0, 255),
}
FONT = cv2.FONT_HERSHEY_SIMPLEX


# ============================================================
#                    SHARED STATE (thread-safe)
# ============================================================
class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None
        self.fps = 0.0
        self.cam_ok = False
        self.esp_ok = False
        self.esp_status = "waiting for ESP32"
        self.hits = collections.deque()         # (monotonic_time, label, conf)
        self.last_verdict = "none yet"
        self.stop = threading.Event()


ST = State()


# ============================================================
#                      CAMERA HELPERS
# ============================================================
def open_camera(index):
    backend = cv2.CAP_DSHOW if sys.platform.startswith("win") else cv2.CAP_ANY
    return cv2.VideoCapture(index, backend)


def find_camera():
    """Shows each camera index so you can pick the phone feed."""
    print("Scanning camera indexes 0-5.")
    print("Press any key to go to the next camera, or 'q' to quit.")
    for idx in range(6):
        cap = open_camera(idx)
        if not cap.isOpened():
            cap.release()
            continue
        ok, frame = cap.read()
        if ok:
            name = f"camera index {idx}"
            print(f"Found {name} ({frame.shape[1]}x{frame.shape[0]})")
            cv2.imshow(name, frame)
            key = cv2.waitKey(0) & 0xFF
            cv2.destroyAllWindows()
            if key == ord("q"):
                cap.release()
                break
        cap.release()
    cv2.destroyAllWindows()
    print("When the phone view appears, use: --camera <that index>")


# ============================================================
#                  THREAD 1: CAMERA + YOLO DETECTION
# ============================================================
def camera_loop():
    print("[camera] loading YOLO model...")
    model = YOLO(MODEL_PATH)

    cap = open_camera(CAMERA_INDEX)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 960)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 540)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        print(f"[camera] cannot open index {CAMERA_INDEX}. Run with --find-camera.")
        return

    with ST.lock:
        ST.cam_ok = True
    print(f"[camera] streaming from index {CAMERA_INDEX}")

    fps_t0 = time.monotonic()
    fps_n = 0

    while not ST.stop.is_set():
        ok, frame = cap.read()
        if not ok:
            with ST.lock:
                ST.cam_ok = False
            time.sleep(0.2)
            continue

        now = time.monotonic()
        h, w = frame.shape[:2]
        result = model.predict(frame, imgsz=IMG_SIZE, conf=CONF_THRESH, verbose=False)[0]

        annotated = frame.copy()
        x_left = int(FRONT_LEFT * w)
        x_right = int(FRONT_RIGHT * w)
        cv2.rectangle(annotated, (x_left, 0), (x_right, h - 1), (90, 90, 90), 1)

        new_hits = []
        for box in result.boxes:
            cls = int(box.cls[0])
            if cls not in TARGETS:
                continue
            bx1, by1, bx2, by2 = [int(v) for v in box.xyxy[0].tolist()]
            conf = float(box.conf[0])
            label = TARGETS[cls]

            cx = ((bx1 + bx2) / 2.0) / w
            box_h = (by2 - by1) / h
            in_front = (FRONT_LEFT <= cx <= FRONT_RIGHT) and (box_h >= MIN_BOX_HEIGHT)

            color = COLORS[label] if in_front else (120, 120, 120)
            cv2.rectangle(annotated, (bx1, by1), (bx2, by2), color, 2)
            cv2.putText(annotated, f"{label} {conf:.2f}", (bx1, max(by1 - 6, 14)),
                        FONT, 0.5, color, 2)

            if in_front:
                new_hits.append((now, label, conf))

        fps_n += 1
        if now - fps_t0 >= 1.0:
            fps = fps_n / (now - fps_t0)
            fps_n = 0
            fps_t0 = now
            with ST.lock:
                ST.fps = fps

        with ST.lock:
            ST.frame = annotated
            ST.hits.extend(new_hits)
            cutoff = now - 10.0
            while ST.hits and ST.hits[0][0] < cutoff:
                ST.hits.popleft()

    cap.release()


# ============================================================
#                THREAD 2: ESP32 POLLING
# ============================================================
def esp_loop():
    seen_id = None
    while not ST.stop.is_set():
        try:
            r = requests.get(f"{ESP32_URL}/api/status", timeout=HTTP_TIMEOUT_S)
            r.raise_for_status()
            d = r.json()

            dist_txt = f"{d['dist']:.1f} cm" if d.get("dist", -1) >= 0 else "no reading"
            with ST.lock:
                ST.esp_ok = True
                ST.esp_status = f"score {d['score']} | trip {d['trip']['st']} | ahead {dist_txt}"

            pend = d.get("pend")
            if pend and pend["id"] != seen_id:
                seen_id = pend["id"]
                t_seen = time.monotonic()
                print(f"[brake] harsh braking reported (id {seen_id}). Checking camera...")
                threading.Thread(target=decide, args=(pend, t_seen), daemon=True).start()

        except (requests.RequestException, ValueError, KeyError):
            with ST.lock:
                ST.esp_ok = False

        time.sleep(POLL_S)


# ============================================================
#                  DECISION AND VERDICT
# ============================================================
def send_verdict(bid, emergency):
    params = {"id": bid, "emg": 1 if emergency else 0}
    for _ in range(2):                          # one retry
        try:
            r = requests.get(f"{ESP32_URL}/api/verdict", params=params,
                             timeout=HTTP_TIMEOUT_S)
            if r.status_code == 200:
                return True
            if r.status_code == 409:            # ESP32 already applied penalty (too late)
                return False
        except requests.RequestException:
            time.sleep(0.1)
    return False


def decide(pend, t_seen):
    bid = pend["id"]
    remaining_s = pend["ms"] / 1000.0

    # Wait for the look-ahead window, but never past the ESP32 deadline.
    wait_until = min(t_seen + LOOK_AHEAD_S, t_seen + remaining_s - 0.6)
    delay = wait_until - time.monotonic()
    if delay > 0:
        time.sleep(delay)

    now = time.monotonic()
    start = t_seen - LOOK_BACK_S
    with ST.lock:
        window = [h for h in ST.hits if start <= h[0] <= now]

    counts = collections.Counter(label for _, label, _ in window)
    emergency = len(window) >= MIN_HITS
    sent = send_verdict(bid, emergency)

    if emergency and sent:
        decision = "EMERGENCY - NO PENALTY"
    elif emergency and not sent:
        decision = "NOT DELIVERED - ESP32 penalty applied"
    else:
        decision = "PENALTY APPLIED"

    record(bid, decision, counts, sent)


def record(bid, decision, counts, sent):
    summary = ", ".join(f"{k} x{v}" for k, v in counts.most_common()) or "none"
    line = f"#{bid} {decision} | objects ahead: {summary}"
    print(f"[verdict] {line}")

    with ST.lock:
        ST.last_verdict = line

    new_file = not os.path.exists(LOG_FILE)
    with open(LOG_FILE, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(["time", "event_id", "decision", "objects_ahead", "sent_to_esp32"])
        w.writerow([datetime.now().isoformat(timespec="seconds"), bid,
                    decision, summary, sent])


# ============================================================
#                   DISPLAY OVERLAY
# ============================================================
def draw_panel(frame):
    with ST.lock:
        fps, cam, esp = ST.fps, ST.cam_ok, ST.esp_ok
        status, verdict = ST.esp_status, ST.last_verdict

    rows = [
        (f"Camera: {'LIVE' if cam else 'NOT FOUND'}   {fps:.1f} fps",
         (0, 255, 0) if cam else (0, 0, 255)),
        (f"ESP32: {'ONLINE' if esp else 'OFFLINE'}   {status}",
         (0, 255, 0) if esp else (0, 0, 255)),
        (f"Last verdict: {verdict}", (255, 255, 255)),
    ]
    y = 24
    for text, color in rows:
        cv2.putText(frame, text, (10, y), FONT, 0.55, (0, 0, 0), 4)
        cv2.putText(frame, text, (10, y), FONT, 0.55, color, 1)
        y += 24


# ============================================================
#                           MAIN
# ============================================================
def main():
    global CAMERA_INDEX, ESP32_URL

    ap = argparse.ArgumentParser(description="SmartDrive camera verification")
    ap.add_argument("--find-camera", action="store_true", help="show camera indexes")
    ap.add_argument("--camera", type=int, help="camera index (phone feed)")
    ap.add_argument("--esp", help="ESP32 URL, e.g. http://192.168.1.6")
    args = ap.parse_args()

    if args.find_camera:
        find_camera()
        return
    if args.camera is not None:
        CAMERA_INDEX = 0
    if args.esp:
        ESP32_URL = args.esp.rstrip("/")

    print(f"Camera index : {CAMERA_INDEX}")
    print(f"ESP32 URL    : {ESP32_URL}")
    print(f"Verdict log  : {LOG_FILE}")
    print("Press 'q' in the video window to quit.")

    threading.Thread(target=camera_loop, daemon=True).start()
    threading.Thread(target=esp_loop, daemon=True).start()

    cv2.namedWindow("SmartDrive Vision", cv2.WINDOW_NORMAL)
    try:
        while True:
            with ST.lock:
                frame = None if ST.frame is None else ST.frame.copy()
            if frame is not None:
                draw_panel(frame)
                cv2.imshow("SmartDrive Vision", frame)
            else:
                time.sleep(0.03)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        ST.stop.set()
        time.sleep(0.3)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()