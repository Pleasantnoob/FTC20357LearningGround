"""
Makes the robot pictures Panels draws on the field (Utility/PanelsDraw.java).

Panels can't rotate a picture, so this makes one copy every STEP_DEG degrees, already turned
and laid out in field coordinates (picture right = field +x, picture down = field +y; Panels'
own field transform does the rest, same as for circles). Center of each picture = the robot's
pose point.

Run after changing robot-top.png or the sizes below (needs Pillow: pip install pillow):
    python tools/robot-sprites/make_sprites.py
Writes TeamCode/src/main/assets/team/robot/robot_000.png ... robot_355.png and sprites.txt.
"""
import math
import os

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.join(HERE, "robot-top.png")  # top-down CAD render, transparent background
OUT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "TeamCode", "src", "main", "assets", "team", "robot")

# The picture: FRONT (intake, +x) at the TOP, robot's left on the picture's left.
WIDTH_IN = 14.0             # left-right, the whole picture width
BASE_IN = 14.0              # drivetrain base is 14 x 14; the intake sticks out past it to ~19 in
POSE_FROM_BACK_IN = BASE_IN / 2  # pose point = center of the base, measured from the back edge

STEP_DEG = 5
PX_PER_IN = 4               # sent picture resolution (the field shows ~3-5 px per inch)
SUPERSAMPLE = 4


def main():
    src = Image.open(SOURCE).convert("RGBA")
    w, h = src.size
    k = w / WIDTH_IN                       # source pixels per inch
    length_in = h / k
    c0, r0 = w / 2.0, h - POSE_FROM_BACK_IN * k   # pose point in source pixels

    # Square big enough for any heading: farthest picture corner from the pose point.
    front = length_in - POSE_FROM_BACK_IN
    reach = max(math.hypot(front, WIDTH_IN / 2), math.hypot(POSE_FROM_BACK_IN, WIDTH_IN / 2))
    size_in = math.ceil(2 * reach)
    n = size_in * PX_PER_IN
    big = n * SUPERSAMPLE
    s = size_in / big                      # inches per output pixel (before downscale)
    o = s / 2 - size_in / 2

    os.makedirs(OUT, exist_ok=True)
    total = 0
    for deg in range(0, 360, STEP_DEG):
        t = math.radians(deg)
        cos, sin = math.cos(t), math.sin(t)
        # Output pixel (u, v) -> field offset d -> robot frame (fwd, left) -> source pixel (c, r):
        # c = c0 - k*left, r = r0 - k*fwd, fwd = cos*dx + sin*dy, left = -sin*dx + cos*dy.
        a, b, cc = k * sin * s, -k * cos * s, c0 + k * sin * o - k * cos * o
        d, e, f = -k * cos * s, -k * sin * s, r0 - k * cos * o - k * sin * o
        img = src.transform((big, big), Image.AFFINE, (a, b, cc, d, e, f), resample=Image.BICUBIC)
        img = img.resize((n, n), Image.LANCZOS)
        img = img.quantize(colors=96, method=Image.Quantize.FASTOCTREE)  # ~4x smaller files
        path = os.path.join(OUT, "robot_%03d.png" % deg)
        img.save(path, optimize=True)
        total += os.path.getsize(path)

    with open(os.path.join(OUT, "sprites.txt"), "w", encoding="utf-8") as fh:
        fh.write("step_deg=%d\nsize_in=%d\n" % (STEP_DEG, size_in))
    print("%d pictures, %d x %d in (%d px), %.0f KB total, robot %.1f x %.1f in"
          % (360 // STEP_DEG, size_in, size_in, n, total / 1024, WIDTH_IN, length_in))


if __name__ == "__main__":
    main()
