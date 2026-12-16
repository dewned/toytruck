"""Makes an A4 PDF of ArUco markers to tape on the toys.

Dictionary DICT_4X4_50: 4x4 data cells, the coarsest type, so it is the
easiest to detect when the marker is only ~40 pixels wide in the camera image.
ID 0 = dump truck, ID 1 = excavator.

Each marker is printed at three sizes (side of the black square); each has a
white margin as wide as one cell, which the detector needs. Tape it with
the marker's top edge (as printed) toward the toy's front: then the tracker
reads the heading straight from the marker. Print at 100 %
("actual size"), then measure the 100 mm check line to confirm the scale.

Usage:  .venv\\Scripts\\python.exe tools\\make_marker.py [out.pdf]
"""
import sys
import cv2
from PIL import Image, ImageDraw, ImageFont

DPI = 600
MM = DPI / 25.4                      # pixels per mm
PAGE_W, PAGE_H = round(210 * MM), round(297 * MM)
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
CELLS = 6                            # 4 data cells + 1 black border cell each side
MARKERS = [(0, "dump truck"), (1, "excavator")]
SIZES_MM = [25, 30, 35]


def marker_img(marker_id, side_mm):
    """Black square of side_mm, plus a white margin one cell wide."""
    cell = round(side_mm * MM / CELLS)
    side = cell * CELLS
    m = cv2.aruco.generateImageMarker(DICT, marker_id, side, borderBits=1)
    img = Image.new("L", (side + 2 * cell, side + 2 * cell), 255)
    img.paste(Image.fromarray(m), (cell, cell))
    return img, cell


def font(size_mm):
    try:
        return ImageFont.truetype("arial.ttf", round(size_mm * MM))
    except OSError:
        return ImageFont.load_default()


def main(out):
    page = Image.new("L", (PAGE_W, PAGE_H), 255)
    d = ImageDraw.Draw(page)
    f_title, f_text = font(6), font(3.5)

    x0 = round(15 * MM)
    y = round(15 * MM)
    d.text((x0, y), "ArUco markers  (DICT_4X4_50)", font=f_title, fill=0)
    y += round(10 * MM)
    d.text((x0, y), "Print at 100 % / actual size. The line below must measure 100 mm.",
           font=f_text, fill=0)
    y += round(7 * MM)
    d.line([(x0, y), (x0 + round(100 * MM), y)], fill=0, width=round(0.4 * MM))
    for k in range(11):              # tick every 10 mm
        x = x0 + round(k * 10 * MM)
        d.line([(x, y - round(2 * MM)), (x, y + round(2 * MM))], fill=0, width=round(0.3 * MM))
    y += round(12 * MM)

    for marker_id, name in MARKERS:
        d.text((x0, y), f"ID {marker_id}  -  {name}", font=f_title, fill=0)
        y += round(11 * MM)
        x = x0
        row_h = 0
        for side_mm in SIZES_MM:
            img, cell = marker_img(marker_id, side_mm)
            page.paste(img, (x, y))
            # light cut line around the white margin
            d.rectangle([x, y, x + img.width - 1, y + img.height - 1], outline=170,
                        width=round(0.2 * MM))
            d.text((x, y + img.height + round(2 * MM)),
                   f"{side_mm} mm (cut {side_mm + 2 * side_mm / CELLS:.0f} mm)",
                   font=f_text, fill=0)
            x += img.width + round(15 * MM)
            row_h = max(row_h, img.height)
        y += row_h + round(18 * MM)

    d.text((x0, y), "Tape it flat on top of the toy with the marker's TOP edge "
           "(as printed here) toward the toy's front.", font=f_text, fill=0)
    page.save(out, "PDF", resolution=DPI)
    print("wrote", out)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "aruco_markers.pdf")
