"""Drive the truck to a point: click in the camera window, the truck goes there.

Control loop, one short pulse at a time (the truck turns on the spot):
  1. wait until the truck has stopped, take a steady pose (median of frames)
  2. close enough to the target -> done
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

Usage:
    .venv\\Scripts\\python.exe tools\\drive_to.py
        left click = drive there, Space = stop, q / Esc = quit
    .venv\\Scripts\\python.exe tools\\drive_to.py --target 500,300 --headless
        drive to one point without a window, then exit (for tests)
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
        self.target = None
        self.state = "idle"          # idle | settle | measure | done
        self.until = 0.0
        self.samples = []
        self.steps = 0
        self.status = "click a point"

    def set_target(self, x, y):
        self.target = clamp_target(x, y)
        self.state, self.until, self.samples, self.steps = "settle", 0.0, [], 0
        self.last = None
        self.status = f"target {self.target[0]:.0f},{self.target[1]:.0f}"
        self.log(self.status)

    def cancel(self, why="stopped"):
        self.link.stop()
        self.target, self.state, self.status = None, "idle", why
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
            if r:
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
        tx, ty = self.target
        dist = math.hypot(tx - x, ty - y)
        if dist <= ARRIVE_PX:
            self.state, self.status = "done", f"arrived ({dist:.0f} px off) in {self.steps} steps"
            self.log(self.status)
            return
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
            what = f"turn {cmd} {ms} ms (error {err:+.0f} deg)"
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
            what = f"{cmd} {ms} ms ({dist:.0f} px to go, expect {expect:.0f})"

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
    if ctl.target is not None:
        tx, ty = int(ctl.target[0]), int(ctl.target[1])
        cv2.drawMarker(frame, (tx, ty), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
        cv2.circle(frame, (tx, ty), ARRIVE_PX, (0, 255, 255), 1)
        if pose is not None:
            cv2.line(frame, (int(pose[0]), int(pose[1])), (tx, ty), (0, 255, 255), 1)
    cv2.rectangle(frame, (0, 0), (frame.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(frame, ctl.status, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)
    return frame


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM6")
    ap.add_argument("--exposure", type=int, default=-8)
    ap.add_argument("--target", help="x,y in image pixels: drive there at start")
    ap.add_argument("--headless", action="store_true", help="no window (needs --target)")
    a = ap.parse_args()
    if a.headless and not a.target:
        raise SystemExit("--headless needs --target")

    cap = track.open_camera(0, 1280, 720, exposure=a.exposure)
    det = track.make_detector()
    link = Link(a.port)
    model = PulseModel.load()
    print("pulse model at start:\n" + model.summary())
    ctl = Controller(link, model)
    win = "drive_to (click = go, Space = stop, q = quit)"
    if not a.headless:
        cv2.namedWindow(win)
        cv2.setMouseCallback(win, lambda ev, x, y, *_: ev == cv2.EVENT_LBUTTONDOWN and ctl.set_target(x, y))
    if a.target:
        tx, ty = (float(v) for v in a.target.split(","))
        ctl.set_target(tx, ty)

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
    finally:
        link.close()
        model.save()
        print("pulse model saved:\n" + model.summary())
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
