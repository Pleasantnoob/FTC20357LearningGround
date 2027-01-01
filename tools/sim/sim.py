"""
Runs the real robot code on this laptop: no hub, no field.

    python tools/sim/sim.py              both garden autos, then opens the replay
    python tools/sim/sim.py --teleop     mashes TeleOp's buttons for 40 s, with and without broken sensors
    python tools/sim/sim.py --all        starts and stops every OpMode, checks the camera math, then pulls cables out
    python tools/sim/sim.py --setup      breaks wheels and pods: do setup steps 1 and 2 name the right one?
    python tools/sim/sim.py --log-cost   how long the match log holds up the loop

The FTC SDK's own hub code runs on a pretend Control Hub and Expansion Hub (src/sim/Hubs.java), with
the robot's real ports, the time each hub command takes, and our code slowed to Control Hub speed.
So loop times are close to the robot's (the shooter tuner: 16 ms here, 14.8 ms on the robot).

Build the project once first (./gradlew :TeamCode:compileDebugJavaWithJavac). Needs Python and Java.
Good for: how long an auto takes, does it clip a wall or the hive frame, does the code crash or keep
driving when a cable falls out, how many hub commands a loop sends.
Not good for: whether pollen goes in, or how well a pickup works. Those are assumed to work.
"""
import csv, glob, json, math, os, re, shutil, subprocess, sys, tempfile, webbrowser, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
GRADLE = os.path.join(os.path.expanduser("~"), ".gradle", "caches", "modules-2", "files-2.1")
WORK = os.path.join(tempfile.gettempdir(), "biobuzz-sim")
FIELD, FRONT, BACK, HALF = 141.5, 12.1, 7.0, 7.0
FRAME = [(46.0, 51.3, 48.6, 90.2), (92.9, 51.3, 95.5, 90.2)]  # hive frame sides (Field.FRAME_*)
AUTOS = ["teamcode.OpModes.Auto.Garden.RedGarden", "teamcode.OpModes.Auto.Garden.BlueGarden"]


def libraries():
    """Every library jar the robot code needs, out of the Gradle cache."""
    lib = os.path.join(WORK, "lib")
    os.makedirs(lib, exist_ok=True)
    jars = []
    for group in ("org.firstinspires.ftc", "com.pedropathing", "com.pedropathing.ivy", "com.acmerobotics.slothboard",
                  "org.jetbrains.kotlin", "com.google.code.gson", "com.google.guava", "com.jakewharton.threetenabp", "org.threeten"):
        for f in glob.glob(os.path.join(GRADLE, group, "**", "*"), recursive=True):
            if f.endswith(".jar") and "sources" not in f:
                jars.append(f)
            elif f.endswith(".aar"):
                out = os.path.join(lib, group + "-" + os.path.basename(f)[:-4] + ".jar")
                if not os.path.isfile(out):
                    with zipfile.ZipFile(f) as z, open(out, "wb") as o:
                        o.write(z.read("classes.jar"))
                jars.append(out)
    return jars


def classpath():
    os.chdir(ROOT)
    here = ("\\\\?\\" if os.name == "nt" else "") + ROOT  # Windows refuses paths over 260 characters without this
    built = os.path.join(here, "TeamCode", "build", "intermediates", "javac", "debug", "compileDebugJavaWithJavac", "classes")
    if not os.path.isdir(built):
        sys.exit("Build the project first: ./gradlew :TeamCode:compileDebugJavaWithJavac")
    robot = os.path.join(WORK, "robot")
    shutil.rmtree(robot, ignore_errors=True)
    shutil.copytree(built, robot)
    ids = os.path.join(WORK, "R.jar")  # numbers Android's build gives every text and picture; the SDK looks them up
    shutil.copy(glob.glob(os.path.join(here, "TeamCode", "build", "intermediates", "compile_and_runtime*_r_class_jar", "debug", "**", "R.jar"), recursive=True)[0], ids)
    sdk = os.environ.get("ANDROID_HOME") or os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~/Library")), "Android", "Sdk")
    out = os.path.join(WORK, "classes")
    os.makedirs(out, exist_ok=True)
    cp = os.pathsep.join([out, robot, ids] + libraries() + glob.glob(os.path.join(sdk, "platforms", "*", "android.jar"))[-1:])
    args = os.path.join(WORK, "classpath.txt")  # the list is too long for a Windows command line
    with open(args, "w") as f:
        f.write('-cp "' + cp.replace("\\", "/") + '"')
    src = glob.glob(os.path.join("tools", "sim", "src", "**", "*.java"), recursive=True)
    r = subprocess.run(["javac", "-nowarn", "-d", out, "@" + args] + src, capture_output=True, text=True)
    if r.returncode:
        sys.exit(r.stderr)
    return "@" + args


def outline(x, y, h):
    c, s = math.cos(h), math.sin(h)
    return [(x + f * c - l * s, y + f * s + l * c) for f, l in ((FRONT, HALF), (FRONT, -HALF), (-BACK, -HALF), (-BACK, HALF))]


def overlap(robot, box):
    """Do these two convex shapes touch? (separating axis)"""
    x0, y0, x1, y1 = box
    other = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    for shape in (robot, other):
        for i in range(4):
            ax, ay = shape[i][1] - shape[(i + 1) % 4][1], shape[(i + 1) % 4][0] - shape[i][0]
            a = [px * ax + py * ay for px, py in robot]
            b = [px * ax + py * ay for px, py in other]
            if max(a) < min(b) or max(b) < min(a):
                return False
    return True


def report(name, rows):
    print("\n" + name)
    if not rows:
        return print("  never got going")
    steps, wall, frame, side = [], 0, set(), 0
    for r in rows:
        if not r["doing"]:
            continue  # still in INIT
        t, x, y, h = (float(r[k]) for k in "txyh")
        pts = outline(x, y, h)
        wall = max([wall] + [max(-px, px - FIELD, -py, py - FIELD) for px, py in pts])
        side = max([side] + [(FIELD / 2 - px if "Blue" in name else px - FIELD / 2) for px, _ in pts])
        if any(overlap(pts, b) for b in FRAME):
            frame.add(r["doing"])
        if r["doing"] and (not steps or steps[-1][0] != r["doing"]):
            steps.append([r["doing"], t, t, wall])
        elif steps:
            steps[-1][2] = t
    for s, a, b, _ in steps:
        print(f"  {a:5.1f} s  {s:<18}{b - a:4.1f} s")
    print(f"  into a wall: {wall:.1f} in   hive frame: {', '.join(frame) or 'clear'}   over the center line: {side:.1f} in")


def run(cp, jobs):
    """[(java class, args, {property: value})] all at once. Returns their output."""
    ps = [subprocess.Popen(["java"] + [f"-D{k}={v}" for k, v in p.items()] + [cp, c] + a, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
          for c, a, p in jobs]
    return [p.communicate()[0].strip() for p in ps]


def autos(cp):
    props = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
    files = [os.path.join(WORK, c.split(".")[-1] + ".csv") for c in AUTOS]
    data = {}
    for out, c, f in zip(run(cp, [("sim.RunAuto", [c, f], props) for c, f in zip(AUTOS, files)]), AUTOS, files):
        rows = list(csv.DictReader(open(f)))
        report(c.split(".")[-1], rows)
        print("  " + out)
        data[c.split(".")[-1]] = [[float(r["t"]), float(r["x"]), float(r["y"]), float(r["h"]), r["doing"], int(r["rpm"]), int(r["balls"])] for r in rows][::2]
    page = open(os.path.join(HERE, "replay.html"), encoding="utf8").read().replace("/*DATA*/null", json.dumps(data))
    dest = os.path.join(WORK, "replay.html")
    open(dest, "w", encoding="utf8").write(page)
    print("\nReplay: " + dest)
    if "--no-open" not in sys.argv:
        webbrowser.open("file:///" + dest.replace("\\", "/"))


def teleop(cp):
    faults = ["", "pinpoint0", "pinpointDead", "encoder"]
    for f, out in zip(faults, run(cp, [("sim.MashTeleOp", [], {"fault": f, "seed": i + 1}) for i, f in enumerate(faults)])):
        print(f"\n{f or 'everything working'}:\n" + out)


def setup(cp):
    """Setup steps 1 and 2 on a robot with something wrong: (fault, words the answer has to contain)."""
    x = "wheel isn't doing its part"
    faults = [("nothing wrong", ""), ("wrong lf_motor", "front left " + x), ("wrong rf_motor", "front right " + x), ("wrong lb_motor", "back left " + x),
              ("wrong rb_motor", "back right " + x), ("slip lf_motor", "front left " + x), ("slip rb_motor", "back right " + x),
              ("wrong all", "All four"), ("lf_motor rf_motor", "two front"), ("lb_motor rb_motor", "two back"), ("lf_motor lb_motor", "on its left"),
              ("podY-back motors", ""), ("nopinpoint", "odometry computer"), ("camera", ""), ("progress", "PASS FAIL The forward pod doesn't read. FAIL Back left"),
              ("pods fine", ""), ("pod X-back", ""), ("pod Y-back", ""), ("pods X-back Y-back", ""), ("pods moved", ""), ("pods moved Y-back", ""),
              ("pod X-dead", "forward pod"), ("pod Y-dead", "sideways pod")]
    faults = [("motors " + f if f.startswith("podY-back") else f, want) for f, want in faults]
    print("Setup steps 1 and 2 with something wrong:")
    for i in range(0, len(faults), 11):
        for out in run(cp, [("teamcode.pedro.procedures.SetupCheck", list(f), {}) for f in faults[i:i + 11]]):
            print("  " + out)


def everything(cp):
    ops = []
    for f in glob.glob(os.path.join("TeamCode", "src", "main", "java", "**", "*.java"), recursive=True):
        text = open(f, encoding="utf8").read()
        if re.search(r"^@(TeleOp|Autonomous)", text, re.M):
            ops.append(re.search(r"^package (.*);", text, re.M)[1] + "." + os.path.basename(f)[:-5])
    print("Every OpMode, nobody touching it:")
    for i in range(0, len(ops), 6):  # a few at a time, or they slow each other down
        for o, out in zip(ops[i:i + 6], run(cp, [("sim.RunAny", [o, "4"], {}) for o in ops[i:i + 6]])):
            print("  " + (out.splitlines()[0] if ": ok" in out else o + "\n" + out))
    print("\n" + run(cp, [("sim.CameraCheck", [], {})])[0].strip())
    print("\nCable out 3 s in (should stop or carry on, never crash or drive off):")
    tele, garden, park = "teamcode.OpModes.TeleOp.MainDrive", AUTOS[0], "teamcode.OpModes.Auto.Park.RedGardensPark"
    jobs = [("sim.RunAny", [tele, "8"], {"fault": "expansionHub"}), ("sim.RunAny", [tele, "4"], {"fault": "noExpansion"}),
            ("sim.RunAny", [garden, "4"], {"fault": "noExpansion"})]
    jobs += [("sim.RunAuto", [o, os.path.join(WORK, f"fault{i}.csv")], {"fault": f})
             for i, (o, f) in enumerate([(garden, "expansionHub"), (garden, "pinpointDead"), (park, "pinpointDead"), (garden, "encoder")])]
    for (_, a, p), out in zip(jobs, run(cp, jobs)):
        line = next((l for l in out.splitlines() if ": " in l), out)
        end = re.search(r"ended (-?[0-9.]+) (-?[0-9.]+)", line)
        off = end and not all(0 < float(v) < FIELD for v in end.groups())
        print(f"  {p['fault']:<13}{line}{'   DROVE OFF THE FIELD' if off else ''}")


if __name__ == "__main__":
    cp = classpath()
    if "--all" in sys.argv:
        everything(cp)
    elif "--setup" in sys.argv:
        setup(cp)
    elif "--log-cost" in sys.argv:
        print(run(cp, [("sim.LogCost", [], {"cpu": 1})])[0])
    else:
        (teleop if "--teleop" in sys.argv else autos)(cp)
