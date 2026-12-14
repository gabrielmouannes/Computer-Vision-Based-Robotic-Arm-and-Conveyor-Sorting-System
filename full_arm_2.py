#!/usr/bin/env python3
import argparse
import math
import select
import sys
import termios
import threading
import tty
import time
from time import sleep, monotonic
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
from gpiozero import AngularServo, Device, Motor
try:
    from gpiozero.pins.pigpio import PiGPIOFactory
    Device.pin_factory = PiGPIOFactory()
except Exception:
    print("pigpio not running -> software PWM (servos WILL jitter)")

SPEED      = 30
GRIP_SPEED = 25
UPDATE_DT  = 0.01
GRIP_SETTLE = 0.3

START = {"base": 10, "shoulder": 140, "elbow": 130, "gripper": 90}

GRIP_OPEN   = 175
GRIP_CLOSED = 120
SHOULDER_DOWN = 110
SHOULDER_UP   = 140
BASE_PICK  = 10
BASE_PLACE = {"red": 100, "green": 150, "blue": 180}

PINS = {"base": "BOARD8", "shoulder": "BOARD10",
        "elbow": "BOARD12", "gripper": "BOARD16"}

PULSE = {
    "base":     (0.0005, 0.0025),
    "shoulder": (0.0005, 0.0025),
    "elbow":    (0.0005, 0.0025),
    "gripper":  (0.0005, 0.0025),
}

FRAME_W, FRAME_H = 960, 540
PORT = 8000
FRAME_AREA = FRAME_W * FRAME_H

MIN_AREA = 0.003 * FRAME_AREA
MAX_AREA = 0.40 * FRAME_AREA
MIN_FILL = 0.60
MIN_SOLIDITY = 0.90
MAX_ASPECT = 4.0
MIN_SIDE = 20
MAX_CORNERS = 8
APPROX_EPS = 0.04
STABLE_FRAMES = 3

LOOSE_COLORS = {"green"}
LOOSE_MIN_FILL = 0.45
LOOSE_MIN_SOLIDITY = 0.70
LOOSE_MAX_CORNERS = 14
CAMERA_FPS = 5

DETACH_WHILE_WAITING = ["base", "gripper"]

BELT_MAX_V = 70
BELT_MAX_S = 110
BELT_MIN_AREA = 0.05 * FRAME_AREA

COLOR_RANGES = {
    "red": [
        (np.array([0, 140, 90]), np.array([10, 255, 255])),
        (np.array([170, 140, 90]), np.array([179, 255, 255])),
    ],
    "green": [(np.array([25, 80, 60]), np.array([90, 255, 255]))],
    "blue": [(np.array([95, 140, 60]), np.array([130, 255, 255]))],
}

MOTOR_IN1, MOTOR_IN2, MOTOR_ENA = 20, 16, 21
BELT_SPEED = 0.4

X_MIN, X_MAX = 143.75, 181.25
RESTART_FRAMES = 5
NO_BRICK_FRAMES = 3
HOLD_MARGIN = 40
HOLD_TIMEOUT = 3.0
CAMERA_FPS_BELT = 15

cv2.setNumThreads(1)

BOX_COLORS = {"red": (0, 0, 255), "green": (0, 200, 0), "blue": (255, 0, 0)}
KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
BIG_KERNEL = cv2.getStructuringElement(cv2.MORPH_RECT, (25, 25))

latest = {"view": None, "mask": None, "stable": None}
lock = threading.Lock()
arm_busy = threading.Event()
stop = threading.Event()


servos, current = {}, {}
for name, pin in PINS.items():
    lo, hi = PULSE[name]
    servos[name] = AngularServo(pin, min_angle=0, max_angle=180,
                                min_pulse_width=lo, max_pulse_width=hi,
                                initial_angle=START[name])
    current[name] = START[name]

belt_motor = Motor(forward=MOTOR_IN1, backward=MOTOR_IN2, enable=MOTOR_ENA, pwm=True)
belt_motor.stop()
belt_running = False


def belt_run():
    global belt_running
    if not belt_running:
        belt_motor.forward(BELT_SPEED)
        belt_running = True
        print("Belt RUN (pick window clear)", flush=True)


def belt_stop(reason=""):
    global belt_running
    if belt_running:
        belt_motor.stop()
        belt_running = False
        print(f"Belt STOP {reason}", flush=True)


def ease(t):
    return 0.5 - 0.5 * math.cos(math.pi * t)


def move_to(speed=None, **targets):
    speed = speed or SPEED
    targets = {n: max(0, min(180, a)) for n, a in targets.items()}
    start = {n: current[n] for n in targets}
    biggest = max(abs(targets[n] - start[n]) for n in targets)
    if biggest == 0:
        return
    duration = (math.pi / 2) * biggest / speed
    t0 = monotonic()
    while True:
        t = min(1.0, (monotonic() - t0) / duration)
        k = ease(t)
        for n in targets:
            current[n] = start[n] + (targets[n] - start[n]) * k
            servos[n].angle = current[n]
        if t >= 1.0:
            break
        sleep(UPDATE_DT)


def wait_for_color():
    """Block until the camera has a stable brick; return its color (leftmost)."""
    print("Waiting for a brick on the belt...", flush=True)
    for n in DETACH_WHILE_WAITING:
        servos[n].detach()
    while not stop.is_set():
        with lock:
            names = latest["stable"]
        if names:
            for n in DETACH_WHILE_WAITING:
                servos[n].angle = current[n]
            sleep(0.3)
            return names[0]
        sleep(0.1)
    return None


def key_watcher():
    """Press q (no Enter needed) -> finish the current cycle, then stop."""
    while not stop.is_set():
        r, _, _ = select.select([sys.stdin], [], [], 0.2)
        if r and sys.stdin.read(1).lower() == "q":
            print("\nq pressed -> finishing this cycle, then stopping", flush=True)
            stop.set()


def arm_loop():
    sleep(1)
    cycle = 0
    while not stop.is_set():
        color = wait_for_color()
        if color is None:
            break
        cycle += 1
        print(f"Cycle {cycle}: {color} -> base {BASE_PLACE[color]}", flush=True)
        arm_busy.set()
        move_to(gripper=GRIP_OPEN, speed=GRIP_SPEED)
        move_to(shoulder=SHOULDER_DOWN)
        move_to(gripper=GRIP_CLOSED, speed=GRIP_SPEED)
        sleep(GRIP_SETTLE)
        move_to(shoulder=SHOULDER_UP)
        move_to(base=BASE_PLACE[color])
        move_to(gripper=GRIP_OPEN, speed=GRIP_SPEED)
        arm_busy.clear()
        move_to(base=BASE_PICK, gripper=START["gripper"])
    print("Done")


def find_belt(hsv):
    """Return the belt outline (convex hull) or None."""
    dark = cv2.inRange(hsv, (0, 0, 0), (179, BELT_MAX_S, BELT_MAX_V))
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, BIG_KERNEL)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, KERNEL)
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    biggest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(biggest) < BELT_MIN_AREA:
        return None
    return cv2.convexHull(biggest)


def check_brick(contour, area, loose=False):
    """Return True if the shape looks like a Lego brick."""
    min_fill = LOOSE_MIN_FILL if loose else MIN_FILL
    min_solidity = LOOSE_MIN_SOLIDITY if loose else MIN_SOLIDITY
    max_corners = LOOSE_MAX_CORNERS if loose else MAX_CORNERS
    if not (MIN_AREA <= area <= MAX_AREA):
        return False
    (_, _), (rw, rh), _ = cv2.minAreaRect(contour)
    short, long_ = min(rw, rh), max(rw, rh)
    if short < MIN_SIDE or long_ / short > MAX_ASPECT:
        return False
    if area / (rw * rh) < min_fill:
        return False
    hull = cv2.convexHull(contour)
    if area / cv2.contourArea(hull) < min_solidity:
        return False
    approx = cv2.approxPolyDP(hull, APPROX_EPS * cv2.arcLength(hull, True), True)
    return 4 <= len(approx) <= max_corners


def detect(frame_bgr):
    """Return (accepted, rejected, mask, belt)."""
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame_bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    belt = find_belt(hsv)
    accepted, rejected = [], []
    all_mask = np.zeros(frame_bgr.shape[:2], np.uint8)
    if belt is None:
        return accepted, rejected, all_mask, None

    for name, ranges in COLOR_RANGES.items():
        mask = None
        for lo, hi in ranges:
            part = cv2.inRange(hsv, lo, hi)
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
        all_mask = cv2.bitwise_or(all_mask, mask)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < 300:
                continue
            rect = cv2.minAreaRect(c)
            cx, cy = rect[0]
            if cv2.pointPolygonTest(belt, (float(cx), float(cy)), False) < 0:
                continue
            box = cv2.boxPoints(rect).astype(np.int32)
            if check_brick(c, area, loose=name in LOOSE_COLORS):
                M = cv2.moments(c)
                mcx = M["m10"] / M["m00"] if M["m00"] else float(cx)
                accepted.append((int(cx), name, box, mcx))
            else:
                rejected.append(box)

    accepted.sort(key=lambda a: a[0])
    return accepted, rejected, all_mask, belt


def camera_loop(cam, args):
    history = []
    next_print = time.time()
    belt_warned = False
    empty_count = RESTART_FRAMES
    holding = False
    last_seen = 0.0
    no_brick_count = 0

    while True:
        if arm_busy.is_set():
            belt_stop("(arm moving)")
            empty_count = 0
            holding = False
            history = []
            with lock:
                latest["stable"] = None
            time.sleep(0.05)
            continue
        t_frame = time.time()
        frame = cam.capture_array()
        accepted, rejected, mask, belt = detect(frame)
        lo_x, hi_x = (X_MIN - HOLD_MARGIN, X_MAX + HOLD_MARGIN) if holding else (X_MIN, X_MAX)
        names = [n for _, n, _, mcx in accepted if lo_x <= mcx <= hi_x]

        if names:
            hit = next(a for a in accepted if lo_x <= a[3] <= hi_x)
            belt_stop(f"({hit[1]} brick at cx = {hit[3]:.2f} px)")
            holding = True
            last_seen = time.time()
            empty_count = 0
        elif holding:
            if time.time() - last_seen > HOLD_TIMEOUT:
                holding = False
                print("No brick near the window any more -> restarting belt", flush=True)
        elif accepted:
            no_brick_count = 0
            empty_count += 1
            if empty_count >= RESTART_FRAMES and not stop.is_set():
                belt_run()
        else:
            no_brick_count += 1
            if no_brick_count >= NO_BRICK_FRAMES:
                belt_stop("(no brick on the belt)")

        history.append(names)
        history = history[-STABLE_FRAMES:]
        stable = (len(history) == STABLE_FRAMES and all(h == names for h in history)
                  and not belt_running)

        view = frame.copy()
        if belt is None:
            cv2.putText(view, "belt not found", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        elif args.show_belt:
            cv2.polylines(view, [belt], True, (255, 255, 0), 1)
        for box in rejected:
            cv2.polylines(view, [box], True, (150, 150, 150), 1)
        cv2.line(view, (int(X_MIN), 0), (int(X_MIN), FRAME_H), (0, 255, 255), 1)
        cv2.line(view, (int(round(X_MAX)), 0), (int(round(X_MAX)), FRAME_H), (0, 255, 255), 1)
        cv2.putText(view, "BELT RUNNING" if belt_running else "BELT STOPPED",
                    (10, FRAME_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 200, 0) if belt_running else (0, 0, 255), 2)
        for _, name, box, mcx in accepted:
            cv2.polylines(view, [box], True, BOX_COLORS[name], 3)
            cv2.drawMarker(view, (int(round(mcx)), int(box[:, 1].mean())),
                           (255, 255, 255), cv2.MARKER_CROSS, 16, 2)
            tx, ty = box[:, 0].min(), max(15, box[:, 1].min() - 6)
            cv2.putText(view, name, (int(tx), int(ty)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, BOX_COLORS[name], 2)

        now = time.time()
        if now >= next_print:
            if belt is None:
                if not belt_warned:
                    print("belt not found (is the black belt in view?)", flush=True)
                    belt_warned = True
                next_print = now + args.interval
            elif stable:
                belt_warned = False
                print(" -> ".join(names) if names else "nothing detected", flush=True)
                next_print = now + args.interval

        ok1, jpg_view = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        ok2, jpg_mask = cv2.imencode(".jpg", mask, [cv2.IMWRITE_JPEG_QUALITY, 70])
        with lock:
            latest["stable"] = names if (stable and belt is not None) else None
            if ok1:
                latest["view"] = jpg_view.tobytes()
            if ok2:
                latest["mask"] = jpg_mask.tobytes()
        fps = CAMERA_FPS_BELT if belt_running else CAMERA_FPS
        time.sleep(max(0.0, 1.0 / fps - (time.time() - t_frame)))


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        key = "mask" if self.path.startswith("/mask") else "view"
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        try:
            while True:
                with lock:
                    jpg = latest[key]
                if jpg:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                                     + jpg + b"\r\n")
                time.sleep(0.066)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *args):
        pass


def start_camera(index):
    from picamera2 import Picamera2

    if not Picamera2.global_camera_info():
        raise SystemExit("No camera found. Run: rpicam-hello --list-cameras")
    cam = Picamera2(index)
    config = cam.create_video_configuration(
        main={"size": (FRAME_W, FRAME_H), "format": "RGB888"},
        raw={"size": (2304, 1296)})
    cam.configure(config)
    cam.start()
    try:
        cam.set_controls({"ScalerCrop": cam.camera_properties["ScalerCropMaximum"]})
    except Exception:
        pass
    try:
        from libcamera import controls
        cam.set_controls({"AfMode": controls.AfModeEnum.Continuous})
    except Exception:
        pass
    time.sleep(2)
    return cam


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interval", type=float, default=5.0,
                        help="seconds between printed lines (default 5)")
    parser.add_argument("--show-belt", action="store_true",
                        help="draw the outline of the belt the script found")
    parser.add_argument("--camera", type=int, default=0)
    args = parser.parse_args()

    cam = start_camera(args.camera)
    threading.Thread(target=camera_loop, args=(cam, args), daemon=True).start()
    server = ThreadingHTTPServer(("", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    print(f"Running. View: http://<raspberry-pi-ip>:{PORT}   Mask: http://<raspberry-pi-ip>:{PORT}/mask")
    print("Press q to stop after the current cycle (Ctrl+C = stop now).")
    print(f"Pick window: {X_MIN} <= cx <= {X_MAX} px (yellow lines).")

    old_term = None
    if sys.stdin.isatty():
        old_term = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        threading.Thread(target=key_watcher, daemon=True).start()
    try:
        arm_loop()
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        stop.set()
        belt_motor.stop()
        belt_motor.close()
        if old_term is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_term)
        for s in servos.values():
            s.detach()
        cam.stop()


if __name__ == "__main__":
    main()