"""Measures how the truck moves per command, with the overhead camera.

For each trial: take a steady pose (median of several frames while standing),
send the command over COM6, wait until the truck has stopped, take the pose
again. Reports distance along the heading, sideways drift and turn angle.

Safety: the truck must stay inside a rectangle of the image (the box floor).
Before each command the script predicts the worst-case travel; if that could
leave the rectangle it first drives the truck toward the middle. It never
drives when it cannot see the marker. Neutral ("n") is always sent at the end.

Combined drive bits (forward+left etc.) have no timed console command in the
research firmware, so they are sent as raw frames ("frame 01 05 00") followed
by "n" from the PC.

Usage:  .venv\\Scripts\\python.exe tools\\calibrate.py [--port COM6] [--out calib.csv]
"""
import argparse
import csv
import math
import time

import cv2
import numpy as np
import serial

import track

# Allowed area for the marker centre, in image pixels (cardboard box floor
# minus half a truck length). Check with a snapshot if the box moves.
X_MIN, X_MAX = 90, 850
Y_MIN, Y_MAX = 110, 490
MAX_SPEED = 2.5       # px per ms, upper bound before a command has been measured
                      # (after the motor speed change fwd 250 ms moved ~600 px)

# (name, console command or raw frame bits, duration ms); short ones first, so
# longer ones can use the movement measured for the short ones.
TRIALS = (
    [("left", "left", 150), ("right", "right", 150)] +
    [(c, c, d) for d in (60, 100, 150, 200) for c in ("fwd", "back")] +
    [("left", "left", 300), ("right", "right", 300)] +
    [("fwd+left", "01 05 00", 150), ("fwd+right", "01 09 00", 150),
     ("back+left", "01 06 00", 150), ("back+right", "01 0A 00", 150)] +
    [("left", "left", 600), ("right", "right", 600)] +
    [("fwd+left", "01 05 00", 300), ("fwd+right", "01 09 00", 300),
     ("back+left", "01 06 00", 300), ("back+right", "01 0A 00", 300)] +
    [(c, c, 300) for c in ("fwd", "back")]
)
REPEATS = 3
# Worst-case speed before a command has been measured. Turns on the spot move
# the truck less than 2 cm, curves a few cm.
START_SPEED = {"left": 0.15, "right": 0.15, "fwd+left": 0.4, "fwd+right": 0.4,
               "back+left": 0.4, "back+right": 0.4}
STRAIGHT = {"fwd": 1, "back": -1}


class Truck:
    def __init__(self, port):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0.05
        self.s.dtr = self.s.rts = False          # don't reset the ESP32 on open
        self.s.open()

    def send(self, cmd, ms):
        """Console command with its own timer (fwd/back/left/right), or raw
        frame bits held for ms by the PC."""
        self.s.reset_input_buffer()
        if cmd[0].isalpha():
            self.s.write(f"{cmd} {ms}\r\n".encode())
            time.sleep(ms / 1000)
        else:
            self.s.write(f"frame {cmd}\r\n".encode())
            time.sleep(ms / 1000)
            self.stop()

    def stop(self):
        self.s.write(b"n\r\n")

    def close(self):
        self.stop()
        time.sleep(0.2)
        self.s.close()


class Camera:
    def __init__(self):
        self.cap = track.open_camera(0, 1280, 720, exposure=-8)
        self.det = track.make_detector()

    def pose(self, n=9, tries=40):
        """Median pose over n frames that see the truck, or None."""
        xs, ys, hs = [], [], []
        for _ in range(tries):
            ok, f = self.cap.read()
            if not ok:
                continue
            c, ids, _ = self.det.detectMarkers(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
            if ids is None or 0 not in ids.flatten():
                continue
            k = list(ids.flatten()).index(0)
            (x, y), h = track.pose(c[k].reshape(4, 2))
            xs.append(x); ys.append(y); hs.append(h)
            if len(xs) >= n:
                break
        if len(xs) < 3:
            return None
        # circular median of the heading: unwrap around the first value
        h0 = hs[0]
        hs = [h0 + ((h - h0 + 180) % 360 - 180) for h in hs]
        return float(np.median(xs)), float(np.median(ys)), float(np.median(hs)) % 360

    def settle(self, s=0.6):
        t = time.time()
        while time.time() - t < s:
            self.cap.read()


def inside(x, y, margin):
    return X_MIN + margin <= x <= X_MAX - margin and Y_MIN + margin <= y <= Y_MAX - margin


def safe(p, name, ms, speed):
    """fwd/back: the end point along the heading (plus 20 % sideways) must be
    inside. Other commands: a circle of the worst-case travel must be inside."""
    reach = speed.get(name, START_SPEED.get(name, MAX_SPEED)) * ms
    if name in STRAIGHT:
        t = math.radians(p[2])
        sgn = STRAIGHT[name]
        ex, ey = p[0] + sgn * reach * math.cos(t), p[1] - sgn * reach * math.sin(t)
        return inside(p[0], p[1], 0) and inside(ex, ey, 0.2 * reach)
    return inside(p[0], p[1], reach)


def recentre(truck, cam, p, speed):
    """Drive fwd or back toward the point of the heading line nearest the
    middle. Returns False if that would not help (truck points past the middle)."""
    cx, cy = (X_MIN + X_MAX) / 2, (Y_MIN + Y_MAX) / 2
    hx, hy = math.cos(math.radians(p[2])), -math.sin(math.radians(p[2]))
    toward = (cx - p[0]) * hx + (cy - p[1]) * hy        # px along the heading
    if abs(toward) < 40:
        return False
    cmd = "fwd" if toward > 0 else "back"
    # aim for about half the way with the worst-case speed, so it never overshoots
    v = speed.get(cmd, MAX_SPEED)
    ms = int(min(300, max(60, 0.5 * abs(toward) / v)) // 10 * 10)
    print(f"    recentre: {cmd} {ms} (at {p[0]:.0f},{p[1]:.0f} heading {p[2]:.0f})")
    truck.send(cmd, ms)
    cam.settle()
    return True


def align(truck, cam, p):
    """Turn on the spot until the heading is along the box's long side (the
    image x axis), so straight trials have the most room. Returns False if
    already aligned."""
    err = (-p[2] + 180) % 360 - 180            # to 0 deg
    if abs(err) > 90:
        err = (180 - p[2] + 180) % 360 - 180   # to 180 deg
    if abs(err) < 15:
        return False
    cmd, rate = ("left", 0.08) if err > 0 else ("right", 0.06)
    ms = int(min(600, max(100, 0.8 * abs(err) / rate)) // 10 * 10)
    print(f"    align: {cmd} {ms} (heading {p[2]:.0f})")
    truck.send(cmd, ms)
    cam.settle()
    return True


def delta(p0, p1):
    """Movement in the truck's own frame at p0: along (+ = forward),
    side (+ = to the truck's left), turn (+ = counter-clockwise = left)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    t = math.radians(p0[2])
    fx, fy = math.cos(t), -math.sin(t)        # forward, in image coords (y down)
    lx, ly = -math.sin(t), -math.cos(t)       # left, in image coords
    along = dx * fx + dy * fy
    side = dx * lx + dy * ly
    turn = (p1[2] - p0[2] + 180) % 360 - 180
    return along, side, turn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--out", default="calib.csv")
    ap.add_argument("--px-per-cm", type=float, default=14.5)
    a = ap.parse_args()

    cam = Camera()
    truck = Truck(a.port)
    rows = []
    speed = {}                 # name -> px per ms upper bound, learned from the trials
    try:
        for rep in range(REPEATS):
            for name, cmd, ms in TRIALS:
                p0 = cam.pose()
                for _ in range(8):
                    if p0 is None or safe(p0, name, ms, speed):
                        break
                    if name in STRAIGHT and align(truck, cam, p0):
                        pass
                    elif not recentre(truck, cam, p0, speed) and not align(truck, cam, p0):
                        break
                    p0 = cam.pose()
                if p0 is None:
                    raise SystemExit("cannot see the truck: stopping")
                if not safe(p0, name, ms, speed):
                    print(f"  skip {name} {ms}: no room ({p0[0]:.0f},{p0[1]:.0f})")
                    continue
                truck.send(cmd, ms)
                cam.settle()
                p1 = cam.pose()
                if p1 is None:
                    raise SystemExit("lost the truck after the move: stopping")
                along, side, turn = delta(p0, p1)
                v = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / ms
                speed[name] = max(speed.get(name, 0), 1.5 * v + 0.05)
                print(f"  {name:10s} {ms:4d} ms: along {along / a.px_per_cm:+6.1f} cm  "
                      f"sideways {side / a.px_per_cm:+5.1f} cm  turn {turn:+6.1f} deg   "
                      f"now ({p1[0]:.0f},{p1[1]:.0f})")
                rows.append(dict(name=name, ms=ms, along_cm=along / a.px_per_cm,
                                 side_cm=side / a.px_per_cm, turn_deg=turn,
                                 x0=p0[0], y0=p0[1], h0=p0[2], x1=p1[0], y1=p1[1], h1=p1[2]))
    finally:
        truck.close()
        cam.cap.release()
        if rows:
            with open(a.out, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader(); w.writerows(rows)
            print("wrote", a.out)

    print("\nAverages (along + = forward, sideways + = left, turn + = left/counter-clockwise):")
    for name, cmd, ms in TRIALS:
        r = [x for x in rows if x["name"] == name and x["ms"] == ms]
        if r:
            print(f"  {name:10s} {ms:4d} ms: along {np.mean([x['along_cm'] for x in r]):+6.1f} cm  "
                  f"sideways {np.mean([x['side_cm'] for x in r]):+5.1f} cm  "
                  f"turn {np.mean([x['turn_deg'] for x in r]):+6.1f} deg   (n={len(r)})")


if __name__ == "__main__":
    main()
