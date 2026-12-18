"""Learned model of how far each drive pulse moves the truck and how fast it turns.

Drive pulses: for fwd and back separately, a table of pulse lengths with the
expected travel (px along the heading) and its typical deviation. Each
measured pulse updates its own entry (moving average) and nudges the other
entries by the same ratio a little, so one surprise teaches the whole table.

Turns: degrees per ms for left and right, as a moving average.

The model is saved to pulse_model.json next to this file, so the next run
starts from what the last one learned. Delete the file to start from the
calibration values again.
"""
import json
import math
import os

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pulse_model.json")

DRIVE_MS = [60, 80, 100, 130, 160, 200]
# Starting values: calibrate.py after the motor speed change (100 ms ~70 px,
# 200 ms ~130 px); 80/130/160 interpolated, so they are guesses until learned.
START_TRAVEL = {60: 40, 80: 55, 100: 70, 130: 85, 160: 100, 200: 130}   # px, calibrated 2026-12-18
START_TURN = {"left": 0.095, "right": 0.100}      # deg per ms

ALPHA = 0.35          # weight of a new measurement on its own entry
SHARE = 0.15          # how much a measured ratio moves the other entries
OUTLIER_FACTOR = 2.5  # a pulse that goes this much further than expected is not learned
MIN_TURN_MS, MAX_TURN_MS = 60, 800   # turning on the spot barely moves the truck


class PulseModel:
    def __init__(self):
        self.travel = {d: {ms: float(START_TRAVEL[ms]) for ms in DRIVE_MS} for d in ("fwd", "back")}
        self.dev = {d: {ms: 0.3 * START_TRAVEL[ms] for ms in DRIVE_MS} for d in ("fwd", "back")}
        self.count = {d: {ms: 0 for ms in DRIVE_MS} for d in ("fwd", "back")}
        self.turn = dict(START_TURN)
        self.turn_count = {"left": 0, "right": 0}
        self.outliers = 0             # this run only

    # ---- choosing pulses -------------------------------------------------
    def drive_options(self, direction, dist, tolerance):
        """Pulse lengths from longest to shortest that should not overshoot:
        expected travel plus half its deviation stays within dist + tolerance.
        The shortest pulse is always included last, as a fallback."""
        fits = [ms for ms in DRIVE_MS
                if self.travel[direction][ms] + 0.5 * self.dev[direction][ms] <= dist + tolerance]
        fits.sort(reverse=True)
        if DRIVE_MS[0] not in fits:
            fits.append(DRIVE_MS[0])
        return fits

    def turn_ms(self, cmd, degrees):
        """Pulse for a turn of `degrees` (aims a little short to avoid overshoot)."""
        ms = 0.9 * abs(degrees) / self.turn[cmd]
        return int(min(MAX_TURN_MS, max(MIN_TURN_MS, ms)))

    # ---- learning --------------------------------------------------------
    def learn_drive(self, direction, ms, observed):
        """observed: px travelled along the starting heading (sign already
        matched to the direction, so normally positive)."""
        if observed <= 0 or ms not in self.travel[direction]:
            return None
        t, d = self.travel[direction], self.dev[direction]
        before = t[ms]
        if observed > OUTLIER_FACTOR * before + 30:
            # e.g. 80 ms expected 34 px, went 177: neutral probably arrived late
            # over Bluetooth. Not something the pulse length explains.
            self.outliers += 1
            return "outlier", before
        ratio = min(2.0, max(0.5, observed / before))
        d[ms] += ALPHA * (abs(observed - before) - d[ms])
        t[ms] += ALPHA * (observed - before)
        for other in DRIVE_MS:
            if other != ms:
                t[other] *= ratio ** SHARE
        # keep the table increasing with pulse length
        for a, b in zip(DRIVE_MS, DRIVE_MS[1:]):
            t[b] = max(t[b], t[a] + 1)
        self.count[direction][ms] += 1
        return before, t[ms]

    def learn_turn(self, cmd, ms, observed_deg):
        """observed_deg: signed turn, + = left. Ignored if it went the wrong way."""
        sgn = 1 if cmd == "left" else -1
        got = sgn * observed_deg
        if got <= 0:
            return None
        before = self.turn[cmd]
        self.turn[cmd] += ALPHA * (got / ms - before)
        self.turn_count[cmd] += 1
        return before, self.turn[cmd]

    # ---- storage ---------------------------------------------------------
    def save(self, path=PATH):
        data = {
            "travel": {d: {str(k): round(v, 1) for k, v in t.items()} for d, t in self.travel.items()},
            "dev": {d: {str(k): round(v, 1) for k, v in t.items()} for d, t in self.dev.items()},
            "count": {d: {str(k): v for k, v in t.items()} for d, t in self.count.items()},
            "turn": {k: round(v, 4) for k, v in self.turn.items()},
            "turn_count": self.turn_count,
        }
        with open(path, "w") as f:
            json.dump(data, f, indent=1)

    @classmethod
    def load(cls, path=PATH):
        m = cls()
        if not os.path.exists(path):
            return m
        try:
            with open(path) as f:
                data = json.load(f)
            for name in ("travel", "dev", "count"):
                table = getattr(m, name)
                for d in table:
                    for k, v in data.get(name, {}).get(d, {}).items():
                        if int(k) in table[d]:
                            table[d][int(k)] = v
            m.turn.update(data.get("turn", {}))
            m.turn_count.update(data.get("turn_count", {}))
        except (OSError, ValueError) as e:
            print(f"pulse model: could not read {path} ({e}); starting fresh")
        return m

    def summary(self):
        lines = []
        for d in ("fwd", "back"):
            parts = [f"{ms}:{self.travel[d][ms]:.0f}+-{self.dev[d][ms]:.0f}"
                     f"{'*' if self.count[d][ms] else ''}" for ms in DRIVE_MS]
            lines.append(f"  {d:4s} ms:px  " + "  ".join(parts))
        lines.append(f"  turn  left {self.turn['left'] * 1000:.0f} deg/s (n={self.turn_count['left']})"
                     f"  right {self.turn['right'] * 1000:.0f} deg/s (n={self.turn_count['right']})")
        lines.append("  (* = learned from at least one pulse)")
        return "\n".join(lines)
