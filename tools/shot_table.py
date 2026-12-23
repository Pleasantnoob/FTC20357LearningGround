"""
What flywheel speed and launch angle each distance needs, before anyone has shot at a real hive.

    python tools/shot_table.py                      the table
    python tools/shot_table.py --angle 70           for one fixed launch angle
    python tools/shot_table.py --fit 3350 96 70     one test shot at 3350 rpm, launch angle 70 degrees, first
                                                    bounce 96 in from the robot: works out GRIP

Everything measured or from the manual is marked. The rest are GUESSES: change them and rerun.
"""
import math, sys

WHEEL_MM = 72            # what the team says is on it
EXIT_HEIGHT = 14.0       # GUESS: floor to where the pollen leaves the robot (in)
TRANSFER_RPM = 1620      # motor
TRANSFER_ROLLER = 2.0    # GUESS: transfer roller diameter (in)
TRANSFER_LOADED = 0.8    # GUESS: how much of its free speed it keeps while pushing
GRIP = 0.80              # GUESS: 1 = the pollen leaves rolling, at half the wheel's edge speed (the most a
                         # one-wheel shooter can do). --fit works it out from one shot.
POLLEN_KG = 0.030        # GUESS (only matters for air drag)
POLLEN_R = 1.4           # manual

# The up CELL, side on, from the manual (figures 9-9 to 9-11): pivot 43.95 in up, tipped 30 degrees,
# opening 14 in tall from 53.5 to 65.6 in up. That puts the middle of the opening 15.8 in out from the
# pivot, almost exactly over the CELL center our code aims at (15.4). Distances below are to there.
OPEN_LOW, OPEN_HIGH = (-3.5, 53.5), (3.5, 65.6)  # (in past the middle of the opening, in up)

G = 386.1
DRAG = 0.5 * 1.2 * 0.47 * math.pi * (POLLEN_R * 0.0254) ** 2 / POLLEN_KG * 0.0254  # per inch


def transfer_speed():
    """How fast the transfer pushes pollen into the flywheel (in/s). Half the roller's edge speed, since it rolls."""
    return math.pi * TRANSFER_ROLLER * TRANSFER_RPM * TRANSFER_LOADED / 60 / 2


def ball_speed(rpm, push=True):
    """in/s leaving the robot. The flywheel adds energy to what the transfer already gave it, up to rolling."""
    most = math.pi * WHEEL_MM / 25.4 * rpm / 60 / 2
    start = transfer_speed() if push else 0
    return min(most, math.hypot(start, GRIP * most))


def rpm_for(speed, push=True):
    lo, hi = 0, 20000
    while hi - lo > 1:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ball_speed(mid, push) < speed else (lo, mid)
    return hi


def goes_in(v, angle, dist):
    """Does it cross the opening going in, clear of both edges? -1 = short, 1 = long."""
    x, y = -dist, EXIT_HEIGHT
    vx, vy = v * math.cos(math.radians(angle)), v * math.sin(math.radians(angle))
    (x0, y0), (x1, y1) = OPEN_LOW, OPEN_HIGH
    length = math.hypot(x1 - x0, y1 - y0)
    nx, ny = (y1 - y0) / length, -(x1 - x0) / length  # into the CELL
    was, dt = None, 0.001
    while y > 0 and x < 40:
        s = (x - x0) * nx + (y - y0) * ny
        if was is not None and was < 0 <= s:
            along = ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / length
            if along < POLLEN_R: return -1
            return 1 if along > length - POLLEN_R else 0
        was = s
        d = DRAG * math.hypot(vx, vy)
        vx -= d * vx * dt
        vy -= (G + d * vy) * dt
        x += vx * dt
        y += vy * dt
    return -1


def window(angle, dist):
    """(slowest, fastest) ball speed that goes in, or None."""
    good = [v for v in range(150, 420, 2) if goes_in(v, angle, dist) == 0]
    return (good[0], good[-1]) if good else None


def fit(rpm, dist, angle):
    a = math.radians(angle)
    v = math.sqrt(G * dist * dist / (2 * math.cos(a) ** 2 * (EXIT_HEIGHT + dist * math.tan(a))))
    most = math.pi * WHEEL_MM / 25.4 * rpm / 60 / 2
    grip = math.sqrt(max(0, v * v - transfer_speed() ** 2)) / most
    print(f"It left at {v / 12:.1f} ft/s, {v / most:.0%} of the most this wheel can do. Set GRIP = {grip:.2f}")


def row(angle, dists):
    out = []
    for d in dists:
        w = window(angle, d)
        out.append(f"{rpm_for(sum(w) / 2):9.0f}" if w and rpm_for(sum(w) / 2) < 5000 else "        -")
    return "".join(out)


def main():
    global GRIP
    if "--fit" in sys.argv:
        return fit(*map(float, sys.argv[sys.argv.index("--fit") + 1:][:3]))
    dists = range(18, 67, 6)
    print(f"{WHEEL_MM} mm wheel, leaves {EXIT_HEIGHT:.0f} in up, grip {GRIP}, transfer pushes it in at {transfer_speed() / 12:.1f} ft/s")
    print("\nFlywheel rpm for each distance (floor inches, center of the robot to the CELL opening)")
    print("  launch angle" + "".join(f"{d:6d} in" for d in dists))
    angles = [float(sys.argv[sys.argv.index("--angle") + 1])] if "--angle" in sys.argv else range(56, 81, 4)
    for a in angles:
        print(f"      {a:3.0f} deg   " + row(a, dists))
    a = angles[0] if len(angles) == 1 else 72
    lo, hi = window(a, 30)
    print(f"\nAt {a:.0f} degrees from 30 in it needs {(lo + hi) / 24:.1f} ft/s, and anything from {rpm_for(lo):.0f} to {rpm_for(hi):.0f} rpm goes in.")
    print(f"  without the transfer's push:   {rpm_for((lo + hi) / 2, False):.0f} rpm")
    print(f"  with a 96 mm wheel:            {rpm_for((lo + hi) / 2) * WHEEL_MM / 96:.0f} rpm or a bit more")
    keep = GRIP
    for GRIP in (0.6, 0.7, 0.9):
        print(f"  if the grip is really {GRIP}:     {rpm_for((lo + hi) / 2):.0f} rpm")
    GRIP = keep


if __name__ == "__main__":
    main()
