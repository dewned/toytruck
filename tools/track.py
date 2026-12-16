"""Live tracking of the toys' ArUco markers with the overhead webcam.

Shows the camera image with each marker's outline, centre and heading arrow,
and the position (pixels and cm) and heading (degrees) as text.

Markers come from tools/make_marker.py (DICT_4X4_50): ID 0 = dump truck,
ID 1 = excavator. The marker's top edge points to the toy's front.

Heading: 0 deg = toward the right edge of the image, 90 deg = toward the top
(counter-clockwise, like a map).

Usage:
    .venv\\Scripts\\python.exe tools\\track.py [--camera 0] [--px-per-cm 14.5]
    .venv\\Scripts\\python.exe tools\\track.py --headless 60     (no window; test)

Keys in the window: q / Esc = quit, s = save a snapshot (track_<time>.png).
"""
import argparse
import math
import time

import cv2
import numpy as np

NAMES = {0: "truck", 1: "excavator"}
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def make_detector():
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX  # steadier heading
    p.minMarkerPerimeterRate = 0.01   # allow small markers (~25 px wide at 1280 px)
    return cv2.aruco.ArucoDetector(DICT, p)


def pose(c):
    """c: 4x2 corners in the order top-left, top-right, bottom-right, bottom-left
    of the printed marker. Returns centre (x, y) and heading in degrees."""
    centre = c.mean(axis=0)
    front = (c[0] + c[1]) / 2        # middle of the marker's top edge
    dx, dy = front - centre
    heading = math.degrees(math.atan2(-dy, dx)) % 360   # image y points down
    return centre, heading


def open_camera(index, width, height, exposure=None, focus=None):
    """exposure: DirectShow value, time = 2**exposure s (-6 = 16 ms, -8 = 4 ms,
    -9 = 2 ms); None = automatic. focus: fixed focus value (LifeCam 0..40,
    steps of 5); None = autofocus."""
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise SystemExit(f"camera {index} did not open (is another program using it?)")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # full frame rate over USB
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if exposure is None:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.75)     # DirectShow: 0.75 = auto
    else:
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)     # 0.25 = manual
        cap.set(cv2.CAP_PROP_EXPOSURE, exposure)
    if focus is None:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 1)
    else:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        cap.set(cv2.CAP_PROP_FOCUS, focus)
    # The LifeCam takes ~20 frames to apply a new exposure; until then frames
    # still have the previous setting (measured: brightness 34 -> 86 at -8).
    for _ in range(30):
        cap.read()
    return cap


def draw(frame, tracks, fps, seen_rate):
    for mid, (corners, centre, heading) in tracks.items():
        pts = corners.astype(np.int32)
        cv2.polylines(frame, [pts], True, (0, 255, 0), 2)
        cx, cy = int(centre[0]), int(centre[1])
        size = np.linalg.norm(corners[0] - corners[1])
        length = max(40, 1.5 * size)
        tip = (int(cx + length * math.cos(math.radians(heading))),
               int(cy - length * math.sin(math.radians(heading))))
        cv2.arrowedLine(frame, (cx, cy), tip, (0, 0, 255), 2, tipLength=0.3)
        cv2.circle(frame, (cx, cy), 3, (0, 0, 255), -1)
        cv2.putText(frame, NAMES.get(mid, f"id {mid}"), (cx + 10, cy + 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    y = 25
    cv2.putText(frame, f"{fps:4.1f} fps   seen {seen_rate:3.0f} %", (10, y),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
    return frame


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--px-per-cm", type=float, default=14.5,
                    help="image scale on the floor (14.5 measured with the ruler at 1280x720)")
    ap.add_argument("--exposure", default="-8",
                    help="manual exposure, 2**N s: -8 = 4 ms (default), -9 = 2 ms, or 'auto'. "
                         "Auto picks long exposures that blur a moving truck: in a test drive "
                         "it found the marker in 0 of 74 frames, -8 in 71 of 74. Needs room light")
    ap.add_argument("--focus", type=int, default=None,
                    help="fixed focus 0..40 (default: autofocus, which can hunt)")
    ap.add_argument("--record", metavar="FILE.avi", default=None,
                    help="also save the raw camera video, to study dropouts afterwards")
    ap.add_argument("--headless", type=int, metavar="N", default=0,
                    help="no window: process N frames, print results, exit")
    a = ap.parse_args()

    exposure = None if a.exposure == "auto" else int(a.exposure)
    cap = open_camera(a.camera, a.width, a.height, exposure, a.focus)
    writer = None
    det = make_detector()
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f"camera {a.camera}: {w}x{h}")

    seen = []                 # last 30 frames: was the truck found?
    t_prev = time.time()
    fps = 0.0
    last_print = 0.0
    n = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("no frame from camera")
                break
            n += 1
            if a.record:
                if writer is None:
                    writer = cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*"MJPG"), 30,
                                             (frame.shape[1], frame.shape[0]))
                writer.write(frame)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = det.detectMarkers(gray)

            tracks = {}
            if ids is not None:
                for c, mid in zip(corners, ids.flatten()):
                    c = c.reshape(4, 2)
                    centre, heading = pose(c)
                    tracks[int(mid)] = (c, centre, heading)

            seen.append(0 in tracks)
            seen = seen[-30:]
            now = time.time()
            fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-6)) if fps else 1.0 / max(now - t_prev, 1e-6)
            t_prev = now

            # one console line per 0.5 s (and every frame in headless mode)
            if a.headless or now - last_print > 0.5:
                last_print = now
                parts = []
                for mid, (_, (x, y), hd) in sorted(tracks.items()):
                    parts.append(f"{NAMES.get(mid, mid)}: x {x:6.1f} px ({x / a.px_per_cm:5.1f} cm) "
                                 f"y {y:6.1f} px ({y / a.px_per_cm:5.1f} cm) heading {hd:5.1f} deg")
                print(f"{fps:4.1f} fps  " + ("   ".join(parts) if parts else "no marker"))

            if a.headless:
                if n >= a.headless:
                    break
                continue

            cv2.imshow("track (q = quit, s = snapshot)", draw(frame, tracks, fps, 100 * sum(seen) / len(seen)))
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                name = time.strftime("track_%Y%m%d_%H%M%S.png")
                cv2.imwrite(name, frame)
                print("saved", name)
    finally:
        if writer is not None:
            writer.release()
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
