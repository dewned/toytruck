"""Drive the truck along a path: click points in the camera window, the truck
drives through them in order.

Control loop, one short pulse at a time (the truck turns on the spot):
  1. wait until the truck has stopped, take a steady pose (median of frames)
  2. close enough to the current point -> next point (or done after the last)
  3. heading error large -> turn on the spot (left/right pulse sized from the
     measured turn rates)
     else -> drive forward (pulse sized from the distance)
     If the target is behind the truck, it reverses instead of turning round.
  4. back to 1
Pulse lengths come from pulse_model.py, which learns from every pulse how far
it really went (or how far it turned) and saves that to pulse_model.json.

Safety: targets are clamped to the box area (limits from calibrate.py), every
pulse is checked against the box before it is sent, and the truck is stopped
("n") if the marker is lost, on Space, on quit and on any error.

Points along the way only need to be passed within WAYPOINT_PX; the last one
is reached within ARRIVE_PX.

Usage:
    .venv\\Scripts\\python.exe tools\\drive_to.py
        left click   add a point to the path (the truck starts if it is waiting)
        right click  clear the path and stop
        Backspace    remove the last point not yet reached
        l            loop: after the last point, start again from the first
        Space        stop (pause);  Enter = go on
        q / Esc      quit
    .venv\\Scripts\\python.exe tools\\drive_to.py --path "400,250 700,380 500,300" --headless
        drive one path without a window, then exit (for tests)
"""
import argparse
import math
import time

import cv2
import serial

import track
from calibrate import X_MIN, X_MAX, Y_MIN, Y_MAX
from pulse_model import PulseModel

MAX_SPEED = 1.3        # px per ms: worst case for the box check (200 ms -> 240 px measured max)

ARRIVE_PX = 25         # done when the marker centre is this close (~1.7 cm)
WAYPOINT_PX = 40       # points along the way: passing this close is enough
ALIGN_DEG = 15         # turn first if the heading error is larger than this...
ALIGN_FAR_DEG = 25     # ...or this, when the target is far (>200 px): small errors fix themselves
REVERSE_DEG = 135      # target behind (error above this): reverse instead
NEAR_PX = 150          # nearer than this: reverse whenever the target is behind the side line
SETTLE_S = 0.45        # wait after a pulse ends: coasting + camera latency
MAX_STEPS = 60


def wrap(a):
    return (a + 180) % 360 - 180


def inside(x, y, margin=0):
    return X_MIN + margin <= x <= X_MAX - margin and Y_MIN + margin <= y <= Y_MAX - margin


def clamp_target(x, y):
    return min(max(x, X_MIN), X_MAX), min(max(y, Y_MIN), Y_MAX)


class Link:
    """Console commands over COM6; the firmware sends neutral after ms."""

    def __init__(self, port):
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = port, 115200, 0
        self.s.dtr = self.s.rts = False          # don't reset the ESP32
        self.s.open()

    def send(self, cmd, ms=None):
        line = cmd if ms is None else f"{cmd} {ms}"
        self.s.write((line + "\r\n").encode())

    def stop(self):
        self.send("n")

    def drain(self):
        """Read the board's replies (keeps its output from backing up) and
        return lines that report a problem."""
        n = self.s.in_waiting
        if not n:
            return []
        self.buf = getattr(self, "buf", "") + self.s.read(n).decode(errors="replace")
        *lines, self.buf = self.buf.split("\n")
        bad = ("not connected", "did not accept", "error")
        return [l.strip() for l in lines if any(b in l.lower() for b in bad)]

    def close(self):
        try:
            self.stop()
            time.sleep(0.1)
        finally:
            self.s.close()


class Controller:
    """State machine, fed one frame at a time so the window stays live."""

    def __init__(self, link, model, log=print):
        self.link, self.model, self.log = link, model, log
        self.last = None             # (cmd, ms, pose before) of the pulse in flight
        self.path = []               # points (x, y), in driving order
        self.index = 0               # the point being driven to
        self.loop = False
        self.state = "idle"          # idle | settle | measure | done
        self.until = 0.0
        self.samples = []
        self.steps = 0               # pulses on the current leg
        self.status = "click points to make a path"

    @property
    def target(self):
        if self.state in ("settle", "measure") and self.index < len(self.path):
            return self.path[self.index]
        return None

    def _start(self):
        self.state, self.until, self.samples, self.steps, self.last = "settle", 0.0, [], 0, None
        tx, ty = self.path[self.index]
        self.status = f"to point {self.index + 1}/{len(self.path)} ({tx:.0f},{ty:.0f})"
        self.log(self.status)

    def add_point(self, x, y):
        self.path.append(clamp_target(x, y))
        if self.state == "done":             # finished: go on to the new point
            self.index = len(self.path) - 1
        if self.state in ("idle", "done") and self.index < len(self.path):
            self._start()

    def remove_last(self):
        if len(self.path) > self.index + 1:  # never the point being driven to
            self.path.pop()
            self.log(f"removed the last point ({len(self.path)} left)")

    def resume(self):
        if self.state == "idle" and self.index < len(self.path):
            self._start()

    def clear(self):
        self.cancel("path cleared")
        self.path, self.index = [], 0

    def toggle_loop(self):
        self.loop = not self.loop
        self.log(f"loop {'on' if self.loop else 'off'}")
        if self.loop and self.state == "done" and self.path:
            self.index = 0
            self._start()

    def cancel(self, why="stopped"):
        self.link.stop()
        self.state, self.status = "idle", why
        self.last = None
        self.log(why)

    def feed(self, pose_now):
        """pose_now: (x, y, heading) of this frame, or None."""
        if self.state in ("idle", "done"):
            return
        now = time.time()
        if self.state == "settle":
            if now >= self.until:
                self.state, self.samples, self.t_measure = "measure", [], now
            return
        # measure: collect a few poses while standing still
        if pose_now is not None:
            self.samples.append(pose_now)
        if len(self.samples) < 5:
            if now - self.t_measure > 1.5:
                self.cancel("lost the marker: stopped")
            return
        xs = sorted(p[0] for p in self.samples)
        ys = sorted(p[1] for p in self.samples)
        h0 = self.samples[0][2]
        hs = sorted(h0 + wrap(p[2] - h0) for p in self.samples)
        self.step((xs[2], ys[2], hs[2] % 360))

    def learn(self, p):
        """Compare the pose after the last pulse with the pose before it."""
        if self.last is None:
            return
        cmd, ms, (x0, y0, h0) = self.last
        self.last = None
        if cmd in ("fwd", "back"):
            t = math.radians(h0)
            along = (p[0] - x0) * math.cos(t) - (p[1] - y0) * math.sin(t)
            got = along if cmd == "fwd" else -along
            r = self.model.learn_drive(cmd, ms, got)
            if r and r[0] == "outlier":
                self.log(f"      OUTLIER {cmd} {ms} ms: expected {r[1]:.0f} px, got {got:.0f} "
                         f"(late stop over Bluetooth?) - not learned")
            elif r:
                self.log(f"      learned {cmd} {ms} ms: expected {r[0]:.0f} px, got {got:.0f}, now {r[1]:.0f}")
        else:
            turned = wrap(p[2] - h0)
            r = self.model.learn_turn(cmd, ms, turned)
            if r:
                self.log(f"      learned {cmd}: {abs(turned):.0f} deg in {ms} ms, "
                         f"rate {r[0] * 1000:.0f} -> {r[1] * 1000:.0f} deg/s")

    def step(self, p):
        self.learn(p)
        x, y, h = p
        tx, ty = self.path[self.index]
        dist = math.hypot(tx - x, ty - y)
        last = self.index == len(self.path) - 1 and not self.loop
        if dist <= (ARRIVE_PX if last else WAYPOINT_PX):
            self.log(f"  reached point {self.index + 1}/{len(self.path)} "
                     f"({dist:.0f} px off, {self.steps} steps)")
            self.index += 1
            if self.index >= len(self.path):
                if not self.loop:
                    self.state, self.status = "done", f"path done: {len(self.path)} points"
                    self.log(self.status)
                    return
                self.index = 0
            self.steps = 0
            tx, ty = self.path[self.index]
            self.status = f"to point {self.index + 1}/{len(self.path)} ({tx:.0f},{ty:.0f})"
            return self.step(p)              # same pose, next point
        self.steps += 1
        if self.steps > MAX_STEPS:
            self.cancel(f"gave up after {MAX_STEPS} steps ({dist:.0f} px off)")
            return

        bearing = math.degrees(math.atan2(-(ty - y), tx - x)) % 360
        err = wrap(bearing - h)
        direction = "fwd"
        # target behind: reverse toward it. Near the target, take whichever of
        # fwd/back needs the smaller turn: turning on the spot is slow and
        # swings the marker (on the cab) around
        reverse_deg = 90 if dist < NEAR_PX else REVERSE_DEG
        if abs(err) > reverse_deg:
            direction, err = "back", wrap(err + 180)

        limit = ALIGN_FAR_DEG if dist > 200 else ALIGN_DEG
        # near the target a sideways error can't be fixed by turning less than
        # needed: allow a wider cone when the miss distance is small
        miss = dist * math.sin(math.radians(abs(err)))
        if abs(err) > limit and miss > ARRIVE_PX * 0.8:
            cmd = "left" if err > 0 else "right"
            ms = self.model.turn_ms(cmd, err)
            what = f"{self.index + 1}/{len(self.path)}: turn {cmd} {ms} ms (error {err:+.0f} deg)"
        else:
            cmd = direction
            # the along-heading distance is what a straight pulse can cover
            ahead = dist * math.cos(math.radians(err))
            sgn = 1 if cmd == "fwd" else -1
            t = math.radians(h)
            ms = None
            for option in self.model.drive_options(cmd, ahead, ARRIVE_PX * 0.6):
                reach = MAX_SPEED * option          # worst case, for the box check
                ex, ey = x + sgn * reach * math.cos(t), y - sgn * reach * math.sin(t)
                if inside(ex, ey):
                    ms = option
                    break
            if ms is None:
                # even the shortest pulse could, at worst, leave the box: only
                # go if the target itself is that close (targets are inside)
                if dist > 70:
                    self.cancel(f"no safe move toward the target from ({x:.0f},{y:.0f}): stopped")
                    return
                ms = self.model.drive_options(cmd, 0, 0)[-1]
            expect = self.model.travel[cmd][ms]
            what = f"{self.index + 1}/{len(self.path)}: {cmd} {ms} ms ({dist:.0f} px to go, expect {expect:.0f})"

        self.link.send(cmd, ms)
        self.last = (cmd, ms, p)
        self.status = what
        self.log(f"  step {self.steps:2d} at ({x:.0f},{y:.0f}) h {h:.0f}: {what}")
        self.state, self.until = "settle", time.time() + ms / 1000 + SETTLE_S


def detect(det, frame):
    c, ids, _ = det.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
    if ids is None or 0 not in ids.flatten():
        return None, None
    k = list(ids.flatten()).index(0)
    corners = c[k].reshape(4, 2)
    (x, y), h = track.pose(corners)
    return (float(x), float(y), h), corners


def draw(frame, ctl, pose, corners):
    cv2.rectangle(frame, (X_MIN, Y_MIN), (X_MAX, Y_MAX), (120, 120, 120), 1)
    if corners is not None:
        track.draw(frame, {0: (corners, pose[:2], pose[2])}, 0, 0)
    pts = [(int(x), int(y)) for x, y in ctl.path]
    for i, pt in enumerate(pts):
        done = i < ctl.index and not (ctl.loop and ctl.state != "done")
        colour = (110, 110, 110) if done else (0, 255, 255)
        if i:
            cv2.line(frame, pts[i - 1], pt, colour, 1)
        cv2.drawMarker(frame, pt, colour, cv2.MARKER_CROSS, 18, 2)
        cv2.putText(frame, str(i + 1), (pt[0] + 8, pt[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
    if ctl.loop and len(pts) > 1:
        cv2.line(frame, pts[-1], pts[0], (0, 160, 160), 1)
    if ctl.target is not None:
        tx, ty = int(ctl.target[0]), int(ctl.target[1])
        last = ctl.index == len(ctl.path) - 1 and not ctl.loop
        cv2.circle(frame, (tx, ty), ARRIVE_PX if last else WAYPOINT_PX, (0, 255, 255), 1)
        if pose is not None:
            cv2.line(frame, (int(pose[0]), int(pose[1])), (tx, ty), (0, 200, 255), 2)
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(frame, ctl.status + ("   [loop]" if ctl.loop else ""), (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--exposure", type=int, default=-8)
    ap.add_argument("--path", "--target", dest="path",
                    help='points "x,y x,y ..." in image pixels: drive them at start')
    ap.add_argument("--headless", action="store_true", help="no window (needs --path)")
    a = ap.parse_args()
    if a.headless and not a.path:
        raise SystemExit("--headless needs --path")

    cap = track.open_camera(0, 1280, 720, exposure=a.exposure)
    det = track.make_detector()
    link = Link(a.port)
    model = PulseModel.load()
    print("pulse model at start:\n" + model.summary())
    ctl = Controller(link, model)
    win = "drive_to (click = add point, right click = clear, l = loop, Space = stop, q = quit)"
    if not a.headless:
        def on_mouse(ev, x, y, *_):
            if ev == cv2.EVENT_LBUTTONDOWN:
                ctl.add_point(x, y)
            elif ev == cv2.EVENT_RBUTTONDOWN:
                ctl.clear()
        cv2.namedWindow(win)
        cv2.setMouseCallback(win, on_mouse)
    if a.path:
        for pt in a.path.replace(";", " ").split():
            x, y = (float(v) for v in pt.split(","))
            ctl.path.append(clamp_target(x, y))
        ctl.resume()

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                ctl.cancel("no frame from camera: stopped")
                break
            pose, corners = detect(det, frame)
            for problem in link.drain():
                ctl.cancel(f"board: {problem}")
            ctl.feed(pose)
            if a.headless:
                if ctl.state in ("done", "idle"):
                    break
                continue
            cv2.imshow(win, draw(frame, ctl, pose, corners))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord(" "):
                ctl.cancel()
            elif key in (13, 10):
                ctl.resume()
            elif key == 8:
                ctl.remove_last()
            elif key == ord("l"):
                ctl.toggle_loop()
    finally:
        link.close()
        model.save()
        print("pulse model saved:\n" + model.summary())
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
