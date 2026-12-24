"""
What angle to mount the Limelight at so it reads the hive tags, for each mounting height.

    python tools/camera_angle.py
    python tools/camera_angle.py --height 11     more detail for one height

Tilt is degrees up from level, camera facing the same way as the shooter. It tries every tilt from
spots all around the front of a tipped-up CELL, with the robot aimed within 12 degrees of it, and
counts how often it sees all 4 tags of the UP cell without seeing the DOWN cell behind it.

Numbers: manual section 9 (pivot height, cell size, 30 degree tilt), the FTC SDK's tag layout,
Limelight's docs for the 3A (54.5 x 42 degrees). Worked out, not measured on a hive.
"""
import math, sys

H_FOV, V_FOV = 54.5, 42.0
PIVOT_UP, TILT = 43.95, 30.0
# along the see-saw from the pivot, and up from it: the cell opening's middle, then the tags [SDK: 5.622 back, 7.1874 down]
OPEN_ALONG, OPEN_UP = 18.84 / 2 + 12.04, 5.62
TAG_ALONG, TAG_UP = OPEN_ALONG - 5.622, OPEN_UP - 7.1874
TAG_X = (-6.5, -2.75, 2.75, 6.5)
TAG = 3.25
MAX_SLANT = 60  # degrees off straight-on where tags stop reading well
MARGIN = 0.94   # stay this far inside the picture


def tags(up):
    """Tag centers (across, out toward the robot from the pivot, height) and the way they face."""
    s, c = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
    if up:   # this end is toward the robot
        out, h, face = TAG_ALONG * c - TAG_UP * s, PIVOT_UP + TAG_ALONG * s + TAG_UP * c, (0, s, -c)
    else:    # the other end, tipped down, on the far side of the pivot
        out, h, face = -(TAG_ALONG * c + TAG_UP * s), PIVOT_UP - TAG_ALONG * s + TAG_UP * c, (0, s, -c)
    return [(x, out, h) for x in TAG_X], face


def sees(cam, heading, tilt, tag, face):
    """Camera at (across, out, height), heading 0 = straight at the hive. Is the whole tag readable?"""
    dx, dy, dz = tag[0] - cam[0], cam[1] - tag[1], tag[2] - cam[2]
    fwd, right = dy * math.cos(heading) + dx * math.sin(heading), dx * math.cos(heading) - dy * math.sin(heading)
    c, s = math.cos(tilt), math.sin(tilt)
    z, up = fwd * c + dz * s, dz * c - fwd * s
    if z <= 5: return False
    dist = math.sqrt(dx * dx + dy * dy + dz * dz)
    slant = math.degrees(math.acos(max(-1, min(1, (-dx * face[0] + dy * face[1] - dz * face[2]) / dist))))
    half = TAG / 2 * 1.2 / z
    return (slant < MAX_SLANT and abs(right / z) + half < MARGIN * math.tan(math.radians(H_FOV / 2))
            and abs(up / z) + half < MARGIN * math.tan(math.radians(V_FOV / 2)))


UP, DOWN = tags(True), tags(False)


def spots():
    """Camera distance from the cell opening, how far off to the side, and how far off the aim is."""
    for d in range(24, 92, 4):
        for side in range(-40, 41, 10):
            for aim in (-12, -6, 0, 6, 12):
                yield d, side, aim


def score(height, tilt, pick=lambda d: True):
    n = up = clean = 0
    out0 = OPEN_ALONG * math.cos(math.radians(TILT)) - OPEN_UP * math.sin(math.radians(TILT))
    for d, side, aim in spots():
        if not pick(d): continue
        a = math.radians(side)
        cam = (d * math.sin(a), out0 + d * math.cos(a), height)
        heading = -a + math.radians(aim)
        u = all(sees(cam, heading, math.radians(tilt), t, UP[1]) for t in UP[0])
        dn = any(sees(cam, heading, math.radians(tilt), t, DOWN[1]) for t in DOWN[0])
        n += 1; up += u; clean += u and not dn
    return up / n, clean / n


def best(height):
    s = {t: score(height, t) for t in range(5, 71)}
    top = max(v[1] for v in s.values())
    good = [t for t in s if s[t][1] > top - 0.03]
    return max(s, key=lambda t: s[t][1]), good[0], good[-1], s


if __name__ == "__main__":
    print(f"UP cell tags {UP[0][0][2]:.1f} in off the floor, {UP[0][0][1]:.1f} in out from the pivot. "
          f"DOWN cell tags {DOWN[0][0][2]:.1f} in up.\n")
    if "--height" in sys.argv:
        h = float(sys.argv[sys.argv.index("--height") + 1])
        b = best(h)[0]
        print("tilt   sees all 4 UP tags   ...and not the DOWN cell")
        for t in range(b - 20, b + 16, 4):
            u, c = score(h, t); print(f"{t:4}   {u:18.0%}   {c:24.0%}")
        print(f"\nAt {b} degrees, by distance from the cell:")
        for d in range(24, 92, 8):
            u, c = score(h, b, lambda x: x in (d, d + 4)); print(f"  {d}-{d + 4} in: UP {u:4.0%}   clean {c:4.0%}")
    else:
        print("height   best tilt   fine between   sees all 4 UP tags   ...and not the DOWN cell")
        for h in range(4, 19, 2):
            b, lo, hi, s = best(h)
            print(f"{h:4} in   {b:6} deg   {lo:4} to {hi:2}   {s[b][0]:18.0%}   {s[b][1]:24.0%}")
