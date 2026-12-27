"""
Replays matches the robot recorded (Utility/MatchLog) and points out what cost time.

    python tools/matchlog/matchlog.py              get new logs off the robot, open the replay
    python tools/matchlog/matchlog.py --no-pull    just the ones already on this laptop
    python tools/matchlog/matchlog.py a.mlog ...   only these files
    add --csv to also write each run as a spreadsheet, --no-open to not open the browser

Logs are kept in matches/ (not in git). Plug in the hub's USB-C or join the robot's Wi-Fi to get new ones.
"""
import csv, datetime, glob, json, math, os, re, struct, subprocess, sys, webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
KEEP = os.path.join(ROOT, "matches")
HUB = "/sdcard/FIRST/data"
LOST, FEEDING, READY, ON_TARGET, FLOWER_DOWN, NO_RPM = 1, 2, 4, 8, 16, 32
LEFT_BUMPER = 16


# ---------------- Getting and reading logs ----------------

def adb_path():
    for line in open(os.path.join(ROOT, "local.properties"), encoding="utf8"):
        if line.startswith("sdk.dir="):
            sdk = line[8:].strip().replace("\\\\", "\\").replace("\\:", ":")
            return os.path.join(sdk, "platform-tools", "adb.exe" if os.name == "nt" else "adb")
    raise OSError("no sdk.dir in local.properties")


def pull():
    os.makedirs(KEEP, exist_ok=True)
    try:
        adb = adb_path()
        run = lambda *a: subprocess.run([adb, *a], capture_output=True, text=True, timeout=60).stdout
        if "\tdevice" not in run("devices"):
            run("connect", "192.168.43.1:5555")
        if "\tdevice" not in run("devices"):
            return print("Robot not connected, using the logs already here.")
        new = [f.strip() for f in run("shell", f"ls {HUB}/*.mlog").splitlines() if f.strip().endswith(".mlog")]
        new = [f for f in new if not os.path.exists(os.path.join(KEEP, os.path.basename(f)))]
        for f in new:
            run("pull", f, KEEP)
        print(f"{len(new)} new log(s) from the robot.")
    except (OSError, subprocess.TimeoutExpired) as e:
        print(f"Couldn't get logs from the robot ({e}). Using the ones already here.")


def read(path):
    """One run: name, alliance, start time, rows as dicts, events as (time, text). A cut-off end is fine."""
    data = open(path, "rb").read()
    a, b = data.index(b"\n"), data.index(b"\n", data.index(b"\n") + 1)
    kind, name, alliance, stamp = data[:a].decode().split(",")
    if kind != "MATCHLOG 1":
        raise ValueError(f"{path}: made by a different version ({kind})")
    cols = data[a + 1:b].decode().split(",")
    row = struct.Struct(f">{len(cols)}f")
    rows, events, i = [], [], b + 1
    while i < len(data):
        tag, i = data[i], i + 1
        if tag == 0:
            if i + row.size > len(data):
                break
            rows.append(dict(zip(cols, row.unpack_from(data, i))))
            i += row.size
        else:
            if i + 2 > len(data):
                break
            n = struct.unpack_from(">H", data, i)[0]
            t, _, text = data[i + 2:i + 2 + n].decode("utf8", "replace").partition(",")
            if text:
                events.append((float(t), text))
            i += 2 + n
    for r in rows:
        r["flags"], r["buttons"] = int(r["flags"]), int(r["buttons"])
        r["speed"] = math.hypot(r["vx"], r["vy"])
    return dict(file=os.path.basename(path), name=name, alliance=alliance, start=datetime.datetime.strptime(stamp, "%Y%m%d_%H%M%S"), rows=rows, events=events)


# ---------------- What happened ----------------

def spans(rows, on):
    """[(first row, last row)] for every stretch where on(row) is true."""
    out, first = [], None
    for i, r in enumerate(rows):
        if on(r) and first is None:
            first = i
        elif not on(r) and first is not None:
            out.append((first, i - 1))
            first = None
    if first is not None:
        out.append((first, len(rows) - 1))
    return out


def middle(v):
    v = sorted(v)
    return v[len(v) // 2] if v else 0


def volleys(rows):
    out = []
    for a, b in spans(rows, lambda r: r["flags"] & FEEDING):
        first, last, part = rows[a], rows[b], rows[a:b + 1]
        if last["t"] - first["t"] < 0.2:
            continue
        # asked for = the trigger went down, or in an auto the last time it stopped driving
        ask = a
        if first["lt"] > 0.1:
            while ask > 0 and rows[ask - 1]["lt"] > 0.1:
                ask -= 1
        counts = [(r["t"], r["shots"]) for r in part]
        fired = int(max(n for _, n in counts))
        ends = [t for (t, n), (_, was) in zip(counts[1:], counts) if n > was]
        out.append(dict(t=first["t"], end=last["t"], shots=fired, wait=first["t"] - rows[ask]["t"], x=first["x"], y=first["y"],
                        took=ends[-1] - first["t"] if ends else last["t"] - first["t"],
                        dip=max(0, first["rpm_target"] - min(r["rpm"] for r in part)), target=first["rpm_target"],
                        distance=first["distance"], aim=first["aim_error"], on_target=bool(first["flags"] & ON_TARGET)))
    return out


WHEELS = {"lf": "Left front", "lb": "Left back", "rf": "Right front", "rb": "Right back"}


def wheels_and_pods(rows):
    """Findings about one odd wheel, or an odometry pod that isn't reading."""
    find, dead, t0 = [], [], rows[0]["t"]
    if "lf_amps" in rows[0]:
        hard = [r for r in rows if min(abs(r[w]) for w in WHEELS) > 0.4]
        if len(hard) > 100:
            amps = {w: middle([abs(r[w + "_amps"]) for r in hard]) for w in WHEELS}
            said = ", ".join(f"{WHEELS[w].lower()} {a:.1f}" for w, a in amps.items())
            for w, a in amps.items():
                rest = middle([amps[o] for o in amps if o != w])
                if rest > 0.3 and (a < 0.5 * rest or a > 2 * rest):
                    find.append((2, hard[0]["t"], f"{WHEELS[w]} pulls {a:.1f} A, the others about {rest:.1f}: "
                                 + ("slipping, or not touching the floor." if a < rest else "rubbing or stuck.") + f" ({said})"))
    # The Pinpoint takes the pod's offset out while turning. If the leftover speed is always 0, that pod never moved.
    if sum(b["t"] - a["t"] for a, b in zip(rows, rows[1:]) if abs(b["turn_rate"]) > 45) > 2:  # it's on the floor
        for pod, part in (("forward", lambda r, c, s: r["vx"] * c + r["vy"] * s), ("sideways", lambda r, c, s: r["vy"] * c - r["vx"] * s)):
            v = [(math.radians(r["turn_rate"]), part(r, math.cos(math.radians(r["heading"])), math.sin(math.radians(r["heading"])))) for r in rows if not r["flags"] & LOST]
            k = sum(w * s for w, s in v) / (sum(w * w for w, _ in v) or 1)
            left = sorted(abs(s - k * w) for w, s in v)
            if left and left[int(len(left) * .995)] < 0.6:
                dead.append(pod)
                find.append((2, t0, f"The {pod} odometry pod never moved. Check its cable at the Pinpoint, and that its wheel touches the floor."))
        if "sideways" not in dead:
            told = []  # sideways speed (turning removed) in the direction it was told to strafe
            for a, b in zip(rows, rows[15:]):  # the robot takes a moment to follow
                push = (a["lb"] + a["rf"] - a["lf"] - a["rb"]) / 4
                if abs(push) > .3 and abs(b["turn_rate"]) < 45 and not b["flags"] & LOST:
                    c, s, w = math.cos(math.radians(b["heading"])), math.sin(math.radians(b["heading"])), math.radians(b["turn_rate"])
                    told.append((b["vy"] * c - b["vx"] * s - k * w) * (1 if push > 0 else -1))
            real = [v for v in told if abs(v) > 3]
            if len(real) > 100 and sum(v < 0 for v in real) > .8 * len(real):
                find.append((2, t0, "The sideways odometry pod reads backwards when strafing. Run setup step 2 (Odometry). "
                             "If the robot itself strafes the wrong way, check the mecanum wheels first."))
    return find


def study(run):
    """Numbers for the table, and findings as (how bad 0-2, when, what)."""
    rows, find = run["rows"], []
    if len(rows) < 10:
        return dict(summary={}, findings=[(1, 0, "Too short to say anything.")], volleys=[])
    t0, t1 = rows[0]["t"], rows[-1]["t"]
    gaps = [(b["t"] - a["t"]) * 1000 for a, b in zip(rows, rows[1:])]
    order = sorted(gaps)
    shots = volleys(rows)
    resets = [t for t, e in run["events"] if e.startswith("position reset")]

    # loop
    slow = [(g, rows[i]["t"]) for i, g in enumerate(gaps) if g > 100]
    if slow:
        g, t = max(slow)
        find.append((1 if g < 300 else 2, t, f"The code froze for {g:.0f} ms ({len(slow)} time(s) over 100 ms). The robot keeps doing the last thing during that."))
    if middle(gaps) > 25:
        find.append((1, t0, f"Loops usually take {middle(gaps):.0f} ms. Under 20 is good."))

    # position
    jumps = []
    for a, b in zip(rows, rows[1:]):
        jump = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        if jump > 4 + 100 * (b["t"] - a["t"]) and not any(abs(b["t"] - r) < 0.3 for r in resets):
            jumps.append((jump, b["t"]))
    if jumps:
        find.append((2, jumps[0][1], f"Position jumped {max(jumps)[0]:.0f} in in one loop ({len(jumps)} time(s)). Check the Pinpoint cable, or a camera fix moved it."))
    for a, b in spans(rows, lambda r: r["flags"] & LOST):
        find.append((2, rows[a]["t"], f"No position for {rows[b]['t'] - rows[a]['t']:.1f} s: the Pinpoint stopped answering."))
    if resets:
        find.append((0, resets[0], f"Driver reset the position {len(resets)} time(s). It may be drifting."))

    # shooting
    blind = spans(rows, lambda r: r["flags"] & NO_RPM)  # no rpm, so shots and dips can't be counted
    for v in shots:
        if v["shots"] < 4 and not blind:
            find.append((1, v["t"], f"Volley counted {v['shots']} shots, not 4 (missed count, empty, or let go early)."))
        if v["wait"] > 1.2:
            find.append((1, v["t"] - v["wait"], f"Waited {v['wait']:.1f} s from trigger to feeding. Hold LB (aim) on the way there so the wheel is already spinning."))
        if v["shots"] >= 4 and v["took"] > 1.5:
            find.append((1, v["t"], f"4 shots took {v['took']:.1f} s."))
        if not v["on_target"] and abs(v["aim"]) > 4:
            find.append((1, v["t"], f"Started shooting {abs(v['aim']):.0f} deg off target."))
        if v["target"] and v["dip"] > 500 and not blind:
            find.append((1, v["t"], f"Wheel dropped {v['dip']:.0f} rpm during the volley. The later shots go shorter."))
    if blind:
        find.append((2, rows[blind[0][0]]["t"], f"Flywheel encoder wasn't reading ({len(blind)} time(s)). Shot on guessed power. Check its cable."))
    waits = [b["t"] - a["end"] for a, b in zip(shots, shots[1:])]

    # aiming with LB
    locks = []
    for a, b in spans(rows, lambda r: r["buttons"] & LEFT_BUMPER):
        got = next((r["t"] for r in rows[a:b + 1] if r["flags"] & ON_TARGET), None)
        if got is not None:
            locks.append(got - rows[a]["t"])
        elif rows[b]["t"] - rows[a]["t"] > 1.5:
            find.append((1, rows[a]["t"], f"Aimed for {rows[b]['t'] - rows[a]['t']:.1f} s without locking on (last error {rows[b]['aim_error']:.0f} deg)."))

    # driving
    power = lambda r: (abs(r["lf"]) + abs(r["lb"]) + abs(r["rf"]) + abs(r["rb"])) / 4
    for a, b in spans(rows, lambda r: power(r) > 0.35 and r["speed"] < 4 and abs(r["turn_rate"]) < 25 and not r["flags"] & LOST):
        if rows[b]["t"] - rows[a]["t"] > 0.6:
            find.append((1, rows[a]["t"], f"Wheels pushing but not moving for {rows[b]['t'] - rows[a]['t']:.1f} s: against a wall, a robot or the frame."))
    still = [(rows[a]["t"], rows[b]["t"]) for a, b in spans(rows, lambda r: r["speed"] < 2 and abs(r["turn_rate"]) < 10 and not r["flags"] & FEEDING)]
    idle = sum(b - a for a, b in still if b - a > 1)
    if still and run["name"] == "TeleOp":
        a, b = max(still, key=lambda s: s[1] - s[0])
        if b - a > 4:
            find.append((0, a, f"Sat still for {b - a:.0f} s without shooting (longest)."))

    find += wheels_and_pods(rows)

    # battery
    volts = [r["battery"] for r in rows]
    if min(volts) < 10:
        low = min(rows, key=lambda r: r["battery"])
        find.append((1 if min(volts) > 9 else 2, low["t"], f"Battery dipped to {min(volts):.1f} V. Use a fresher one."))
    for t, e in run["events"]:
        m = re.search(r"(\d+) dropped", e)
        if m and int(m[1]):
            find.append((0, t, f"The log itself skipped {m[1]} loops (hub storage was slow)."))

    fired = sum(v["shots"] for v in shots)
    summary = {
        "length (s)": round(t1 - t0, 1), "volleys": len(shots), "shots counted": fired,
        "wait to feed (s)": round(middle([v["wait"] for v in shots]), 2), "time for a volley (s)": round(middle([v["took"] for v in shots]), 2),
        "between volleys (s)": round(middle(waits), 1), "aim lock (s)": round(middle(locks), 2), "standing still (s)": round(idle, 1),
        "driven (ft)": round(sum(r["speed"] * g / 1000 for r, g in zip(rows, gaps)) / 12), "top speed (in/s)": round(max(r["speed"] for r in rows)),
        "lowest battery (V)": round(min(volts), 1), "loop (ms)": round(middle(gaps), 1), "95% of loops under (ms)": round(order[int(len(order) * .95)], 1),
    }
    return dict(summary=summary, findings=sorted(find, key=lambda f: (-f[0], f[1])), volleys=shots)


def pair(runs):
    """Match number for each run: a TeleOp belongs to the auto that started up to 3 minutes before it."""
    runs.sort(key=lambda r: (r["start"], r["file"]))
    n, auto = 0, None
    for r in runs:
        tele = r["name"] == "TeleOp"
        if not (tele and auto and 0 <= (r["start"] - auto["start"]).total_seconds() < 180 and r["alliance"] == auto["alliance"]):
            n += 1
        r["match"], auto = n, None if tele else r


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not args:
        if "--no-pull" not in sys.argv:
            pull()
        args = glob.glob(os.path.join(KEEP, "*.mlog"))
    runs = []
    for f in args:
        try:
            runs.append(read(f))
        except (ValueError, struct.error, UnicodeDecodeError) as e:
            print(f"Skipping {os.path.basename(f)}: {e}")
    runs = [r for r in runs if r["rows"]]
    if not runs:
        sys.exit("No match logs yet. Run an auto or MainDrive with the match log on.")
    pair(runs)
    page = []
    for r in runs:
        s = study(r)
        print(f"\nMatch {r['match']}  {r['name']}  {r['alliance']}  {r['start']:%b %d %H:%M}")
        print("  " + ", ".join(f"{k} {v}" for k, v in s["summary"].items()))
        for _, t, what in s["findings"][:12]:
            print(f"  {t:6.1f} s  {what}")
        if "--csv" in sys.argv:
            os.makedirs(KEEP, exist_ok=True)
            with open(os.path.join(KEEP, r["file"][:-5] + ".csv"), "w", newline="") as o:
                w = csv.DictWriter(o, r["rows"][0].keys())
                w.writeheader()
                w.writerows(r["rows"])
        # the page gets 25 rows a second, plus the slowest loop in each so spikes still show
        slim, last, worst = [], -1, 0
        for a, b in zip([r["rows"][0]] + r["rows"], r["rows"]):
            worst = max(worst, (b["t"] - a["t"]) * 1000)
            if b["t"] - last >= 0.04:
                slim.append([round(v, 3) for v in (b["t"], b["x"], b["y"], b["heading"], b["speed"], b["rpm_target"], b["rpm"], b["battery"], b["aim_error"], worst, b["flags"], b["intake"], b["transfer"], *(b.get(w + "_amps", 0) for w in WHEELS))])
                last, worst = b["t"], 0
        page.append(dict(title=f"Match {r['match']}: {r['name']} {r['alliance'].lower()}", when=f"{r['start']:%b %d %H:%M}", rows=slim, events=r["events"], **s))
    text = json.dumps(page).replace("</", "<\\/")
    html = open(os.path.join(HERE, "page.html"), encoding="utf8").read().replace("/*DATA*/null", text)
    os.makedirs(KEEP, exist_ok=True)
    dest = os.path.join(KEEP, "replay.html")
    open(dest, "w", encoding="utf8").write(html)
    print("\nReplay: " + dest)
    if "--no-open" not in sys.argv:
        webbrowser.open("file:///" + dest.replace("\\", "/"))


if __name__ == "__main__":
    main()
