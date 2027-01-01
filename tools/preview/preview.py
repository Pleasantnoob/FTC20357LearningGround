"""
Try the setup page with NO robot: a pretend robot on this laptop.

    python tools/preview/preview.py            normal
    python tools/preview/preview.py --crash    the robot hits something when it drives
    python tools/preview/preview.py --wheel    a wheel is on the wrong corner

Then open (use 127.0.0.1, not localhost):
    Setup page:     http://127.0.0.1:10158
    FTC Dashboard:  http://127.0.0.1:8080/dash

The setup page is the real one, straight from TeamCode/src/main/assets/pedro, so edits show on
reload. FTC Dashboard's page comes from its library in the Gradle cache (build the project once).
Everything behind them is pretend: it plays the same screens as the Java in pedro/procedures and
sends made-up live numbers through the same socket. When a step changes in the Java, change it
here too. It doesn't run our Java. Ctrl+C to stop. Only standard Python, nothing to install.
"""
import base64, glob, hashlib, http.server, json, math, os, random, select, socket, socketserver, struct, sys, tempfile, threading, time, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
SETUP_PAGE = os.path.join(os.path.dirname(os.path.dirname(HERE)), "TeamCode", "src", "main", "assets", "pedro")
CACHE = os.path.join(tempfile.gettempdir(), "biobuzz-preview")
GRADLE = os.path.join(os.path.expanduser("~"), ".gradle", "caches", "modules-2", "files-2.1")
CRASH = "--crash" in sys.argv
WHEEL = "--wheel" in sys.argv
TILE = 141.5 / 6

def unpack_dash():
    """FTC Dashboard's page out of its library, once."""
    dest = os.path.join(CACHE, "dash")
    if os.path.isfile(os.path.join(dest, "index.html")):
        return
    found = glob.glob(os.path.join(GRADLE, "com.acmerobotics.slothboard", "dashboard", "*", "*", "dashboard-*.aar"))
    if not found:
        print("FTC Dashboard's library isn't here yet (build the project once). The setup page works anyway.")
        return
    with zipfile.ZipFile(max(found, key=os.path.getmtime)) as z:
        for n in z.namelist():
            if n.startswith("assets/dash/") and not n.endswith("/") and ".." not in n:
                out = os.path.join(dest, *n[len("assets/dash/"):].split("/"))
                os.makedirs(os.path.dirname(out), exist_ok=True)
                with open(out, "wb") as f:
                    f.write(z.read(n))

# ---------------------------------------------------------------------------------------------
# Minimal websocket (text frames only)
# ---------------------------------------------------------------------------------------------
def rx(c, n):
    b = b""
    while len(b) < n:
        x = c.recv(n - len(b))
        if not x:
            raise ConnectionError
        b += x
    return b

def ws_open(c):
    req = b""
    while b"\r\n\r\n" not in req:
        x = c.recv(4096)
        if not x:
            raise ConnectionError
        req += x
    key = [l.split(b":", 1)[1].strip() for l in req.split(b"\r\n") if l.lower().startswith(b"sec-websocket-key:")][0]
    acc = base64.b64encode(hashlib.sha1(key + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").digest())
    c.sendall(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + acc + b"\r\n\r\n")

def ws_send(c, obj, lock=None):
    data = json.dumps(obj).encode()
    n = len(data)
    hdr = bytes([0x81, n]) if n < 126 else bytes([0x81, 126]) + struct.pack(">H", n) if n < 65536 else bytes([0x81, 127]) + struct.pack(">Q", n)
    if lock:
        with lock:
            c.sendall(hdr + data)
    else:
        c.sendall(hdr + data)

def ws_recv(c):
    """Next JSON message, or None when the page closes the socket."""
    while True:
        h = rx(c, 2)
        n = h[1] & 127
        if n == 126:
            n = struct.unpack(">H", rx(c, 2))[0]
        elif n == 127:
            n = struct.unpack(">Q", rx(c, 8))[0]
        mask = rx(c, 4) if h[1] & 128 else b"\0\0\0\0"
        p = bytes(x ^ mask[i % 4] for i, x in enumerate(rx(c, n)))
        op = h[0] & 15
        if op == 8:
            return None
        if op == 1:
            return json.loads(p)

def ws_server(port, handler):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port))
    srv.listen()
    def serve(c):
        try:
            ws_open(c)
            handler(c)
        except (ConnectionError, OSError, IndexError, ValueError):
            pass
        finally:
            c.close()
    while True:
        c, _ = srv.accept()
        threading.Thread(target=serve, args=(c,), daemon=True).start()

# ---------------------------------------------------------------------------------------------
# Live numbers. Each sim is a generator: yields a dict every 0.05 s and returns when the step ends
# by itself. Names match pedro/Live.java.
# ---------------------------------------------------------------------------------------------
DT = 0.05
def noise(k): return random.gauss(0, k)
def clamp(v, a, b): return max(a, min(b, v))
def pose(x, y, h): return {"pose x (in)": round(x, 3), "pose y (in)": round(y, 3), "pose heading (deg)": round(h, 2)}

class Hit(Exception): pass

def body(segments, turned=False):
    """Drives (forward, left, turn, seconds, status) powers through a simple robot model, with the crash numbers."""
    x = y = h = vf = vl = w = 0.0
    total, done = sum(s[3] for s in segments), 0.0
    for f, l, r, sec, status in segments:
        for _ in range(int(sec / DT)):
            was = math.hypot(vf, vl)
            vf += (f * 75 - vf) * 0.2 + noise(.15); vl += (l * 59 - vl) * 0.2 + noise(.15); w += (r * 330 - w) * 0.25
            hit = CRASH and math.hypot(x, y) > 5 and abs(f) + abs(l) > 0
            if hit: vf = vl = 0.0
            g = max(0, was - math.hypot(vf, vl)) / DT / 386
            if hit: g = max(g, 1.9)
            a = math.radians(h)
            x += (vf * math.cos(a) - vl * math.sin(a)) * DT; y += (vf * math.sin(a) + vl * math.cos(a)) * DT; h += w * DT
            done += DT
            wob = math.radians(h)
            d = dict(pose(x + .1 * (math.cos(wob) - 1), y + .1 * math.sin(wob), h), status=status, progress=done / total,
                     **{"speed (in/s)": abs(math.hypot(vf, vl)), "turn rate (deg/s)": w, "forward (power)": f, "left (power)": l,
                        "turn (power)": r, "slowing (g)": g, "limit: crash (g)": 1.3})
            if turned: d["turned (deg)"] = h
            if hit:
                yield dict(d, status="STOPPED: The robot hit something")
                raise Hit(f"The robot hit something, so it stopped itself. Speed 0 in/s, slowing {g:.1f} g. Move it clear and run this again.")
            yield d

COUNT = [(0, 0, 0, 1, f"Stand clear. It moves in {i}") for i in (3, 2, 1)]
def moves(p=.3): return [m for f, l, r, a, b in ((p, 0, 0, "Driving forward", "Driving back"), (0, p, 0, "Driving left", "Driving right"), (0, 0, p, "Turning left", "Turning right"))
                         for m in ((f, l, r, .8, a), (0, 0, 0, .5, a), (-f, -l, -r, .8, b), (0, 0, 0, .5, b))]
def drive_around(): return body(COUNT + moves() + [(0, 0, 0, .1, "Done")])
def drive_and_spin(): return body(COUNT + [m for i in (0, 1) for m in moves()[:8] + [(0, 0, -.3, 11, "Spinning"), (0, 0, 0, 1.5, "Fixed it. Checking again" if i == 0 else "Done")]], True)

def each_wheel():
    for i, n in enumerate(("Front left", "Front right", "Back left", "Back right")):
        for j in range(44):
            t = j * DT; on = t < 1.5
            yield {"status": n + (" is spinning" if on else " done"), "progress": (i + t / 2.2) / 4,
                   "motor (A)": (.8 + 2.6 * math.exp(-t * 7) + noise(.05)) if on else abs(noise(.02))}

def rollers_each():
    for i, n in enumerate(("intake", "transfer")):
        for j in range(30):
            yield {"status": "Running the " + n, "progress": (i + j / 30) / 2, n + " (A)": 1.1 + 3 * math.exp(-j / 3) + noise(.08)}

def both(status, i, t_):
    for j in range(40):
        yield {"status": status, "progress": j / 40, "intake (A)": i + 3.5 * math.exp(-j / 3) + noise(.12), "transfer (A)": t_ + 3 * math.exp(-j / 3) + noise(.12)}

def try_it():
    t = over = 0.0
    while over < .2:
        t += DT
        n = int(t / 1.5); bump = 1.5 * math.exp(-((t % 1.5) - .3) ** 2 / .01) if 0 < n < 5 else 0
        full = n >= 4 and t % 1.5 > .4 or n > 4
        i = 1.6 + bump + (5.4 if full else 0) + noise(.12); tr = 1.3 + bump * .6 + (3.8 if full else 0) + noise(.12)
        over = over + DT if i > 4.6 else 0
        yield {"status": "Feed it pollen", "intake (A)": i, "transfer (A)": tr, "limit: intake (A)": 4.6, "limit: transfer (A)": 3.4}
    yield {"status": "FULL: it stopped itself", "intake (A)": i, "transfer (A)": tr}

def wheel_at(power, sec, rpm=0.0, status="", base=0.0, span=1.0):
    for j in range(int(sec / DT)):
        rpm += (max(0, (power - .106) / .000169) - rpm) * DT / .6
        yield {"status": status, "progress": base + span * j * DT / sec, "speed (rpm)": rpm + noise(12), "power (%)": power * 100}
    return rpm

def seven_speeds():
    rpm = 0.0
    for i in range(7):
        rpm = yield from wheel_at(.25 + .1 * i, 2.5, rpm, f"Speed {i + 1} of 7", i / 7, 1 / 7)

def hold_speed(target=3000):
    rpm = 0.0
    for j in range(140):
        pw = clamp(.106 + .000169 * target + .0015 * (target - rpm), 0, 1); rpm += ((pw - .106) / .000169 - rpm) * DT / .9
        yield {"status": "At speed" if abs(target - rpm) < 50 else "Speeding up", "progress": j / 140, "speed (rpm)": rpm + noise(9), "limit: target (rpm)": target, "power (%)": pw * 100}

def shots(target=3000):
    """Shoot 4: spins up, waits for it to be steady, feeds 4 with the boost, stops by itself."""
    rpm, fed, n, nxt, steady, t, last = 0.0, False, 0, 0.0, 0.0, 0.0, 0.0
    while n < 4 or t - last < .4:
        t += DT
        pw = clamp(.106 + .000169 * target + .0015 * (target - rpm) + (.4 if fed and target - rpm > 20 else 0), 0, 1)
        rpm += ((pw - .106) / .000169 - rpm) * DT / 1.36
        steady = steady + DT if abs(target - rpm) < 60 else 0
        if not fed and steady > .4: fed, nxt = True, t + .15
        if fed and n < 4 and t > nxt: rpm -= 300; n += 1; nxt, last = t + .3, t
        yield {"status": "Feeding" if fed else "Speeding up", "shots": n, "speed (rpm)": rpm + noise(9), "limit: target (rpm)": target, "power (%)": pw * 100}

def turret(a, b, status):
    t = 0.0
    while True:
        t += DT
        yield {"status": status, "servo (deg)": 350 * ((a + b) / 2 + (b - a) / 2 * math.sin(2 * math.pi * t / 8)), "limit: center (deg)": 175, "hub (A)": .42 + noise(.02)}

def cam_check():
    for j in range(80):
        yield {"status": "Connected, no tags in view" if j < 15 else "It sees tags [34, 35, 36, 37]", "progress": j / 80, "frames": int(j * 4.5)}

def cam_push():
    t, looks = 0.0, 0
    while looks < 40:
        t += DT
        n = int(t / .47); h = 25 * math.sin(n * .2)
        if int((t - DT) / .47) != n: looks += 1
        yield dict(pose(6 * math.sin(n * .11), 9 * math.sin(n * .13), h), status="Looking around", progress=looks / 40, looks=looks, **{"turned (deg)": min(50, looks * 2)})

def cam_drift():
    t = 0.0
    while True:
        t += DT
        k = (t % 9) / 9; a = 2 * math.pi * k; fixes = int(t / 9); err = 2.2 * k
        x, y = 30 * math.sin(a) + err, 18 * (1 - math.cos(a)) - err * .6
        yield dict(pose(x, y, 50 * math.sin(a)), status="Face the cell and hold still" if t < 1 else "Hold still to check" if k > .92 else "Got it. Push it around, then come back",
                   **{"drift (in)": 0 if not fixes else 2.6, "fixes": fixes})

def cells():
    for j in range(100): yield {"status": "No tags in view" if j < 12 else "It sees tags [30, 31, 32, 33, 34, 35, 36, 37]", "progress": j / 100}

def laps():
    d = TILE
    for i in range(6):
        a, b = (0, d) if i % 2 == 0 else (d, 0); x = a; v = 0.0
        for j in range(44):
            was = v; v = 95 * math.sin(math.pi * clamp(j / 24, 0, 1)) / 2.0 * .42; x = b + (a - b) * (1 - clamp(j / 24, 0, 1)) ** 2 * (1 + 2 * clamp(j / 24, 0, 1))
            hit = CRASH and i == 0 and x > 9
            dd = dict(pose(x + noise(.03), .5 * math.sin(j / 7) + i * .08, noise(.2)), status="Driving" if j < 26 else "Settling", progress=i / 6,
                      **{"goal x": b, "goal y": 0, "off by (in)": abs(x - b) + .2, "speed (in/s)": v, "slowing (g)": 2.4 if hit else max(0, was - v) / DT / 386, "limit: crash (g)": 1.3})
            if hit:
                yield dict(dd, status="STOPPED: The robot hit something")
                raise Hit("The robot hit something, so it stopped itself. Speed 3 in/s, slowing 2.4 g. Move it clear and run this again.")
            yield dd

# ---------------------------------------------------------------------------------------------
# The screens, in step with pedro/procedures/*.java
# ---------------------------------------------------------------------------------------------
def text(brief, more): return f"{brief}\n---\n{more}"
def step(title, brief, more, sim, stop=True): return {"type": "step", "title": title, "message": text(brief, more), "sim": sim, "stop": stop}
def inputs(name, desc, *fields): return {"type": "inputs", "inputs": {"name": name, "description": desc, "fields": list(fields)}}
def num(n, v, kind="DOUBLE"): return {"id": n, "name": n, "type": kind, "defaultValue": v}
def pick(n, v, *opts): return {"id": n, "name": n, "type": "ENUM", "defaultValue": v, "options": [{"name": a, "displayName": b} for a, b in opts]}
NUMBERS = "Plug the laptop in and tell Claude to read the results. It puts the new numbers in the code"
def done(results, saved=""): return {"type": "complete", "results": {**results, "Saved on the robot": saved}, "resultCode": {}}
BAD_WHEEL = "The front left wheel isn't doing its part. It's slipping, or it's the wrong mecanum wheel for that corner. Look at the robot from above: the rollers on the four wheels should make an X."
WENT = (("CORRECT", "In / up (right)"), ("BACKWARDS", "Out / down (backwards)"), ("STILL", "Didn't move"))
SPUN = (("FORWARD", "Forward"), ("BACKWARD", "Backward"), ("WRONG", "Wrong wheel / nothing"))

TUNERS = [
    ("motors", "1. Drive motors", text("It drives a little by itself and checks every wheel. 15 seconds.", "drives"), [
        step("It drives a little", "Put it on the floor with 3 ft clear all around, unplug the laptop, and stand back. It drives forward, back, left, right, and turns both ways, slowly.",
             "You don't have to do anything. It ends up about where it started. If it hits something it stops itself, and Stop works at any time.", drive_around),
        *([inputs("What did it do?", text("The odometry and the wheels don't agree, so go by what you saw.", "The intake side is the front. Its left is your left if you sat on it facing the intake."),
                  pick("First move (told: forward)", "AS_TOLD", ("AS_TOLD", "Forward (intake side first)"), ("OPPOSITE", "Backward"), ("TWISTED", "It turned or went sideways")),
                  pick("Third move (told: left)", "AS_TOLD", ("AS_TOLD", "To its left"), ("OPPOSITE", "To its right"), ("TWISTED", "It turned or barely moved"))),
           step("Spin each wheel", BAD_WHEEL + " To find out why, set the robot on a box so the wheels are off the floor. Each wheel spins by itself: front left, front right, back left, back right.",
                "On the floor it would drag itself sideways. Keep fingers away from the wheels.", each_wheel),
           inputs("Which way did they turn?", text("Pick what each wheel did.", "Forward means it would roll the robot toward the intake side."),
                  *[pick(n, "FORWARD", *SPUN) for n in ("Front left", "Front right", "Back left", "Back right")]),
           {"type": "error", "message": "The motors are fine, so it's the wheels. " + BAD_WHEEL}] if WHEEL else
          [done({"Everything plugged in": "PASS", "Battery": "PASS: 12.8 V", "Wheel effort": "PASS", "Drives straight": "PASS", "Motors": "PASS"})]),
    ]),
    ("odom", "2. Odometry", text("It drives and spins by itself to learn where it is. About 1 minute.", "drives"), [
        step("It drives and spins", "Put it on the floor with 3 ft clear all around, unplug the laptop, and stand back. It drives a little, then spins 3 times.",
             "A spinning robot shouldn't change position. If the trail draws a circle, the numbers for the pods are off. Then it fixes them and does it all again, up to 3 times. If it hits something it stops itself.", drive_and_spin),
        done({"Forward": "PASS: read 12.4 in", "Sideways": "PASS: read 9.1 in", "Spinning": "PASS: 0.12 in circle (under 0.5 is good)", "Fixed": "the pod positions. In use now, and saved for the code"}, NUMBERS),
    ]),
    ("intake", "3. Intake + transfer", "Finds the stall current, so it can tell when it's holding 4 pollen.", [
        step("Run each roller", "Hands clear, no pollen. The intake runs, then the transfer.", "Half power, a second and a half each. Watch which way each one pulls.", rollers_each),
        inputs("Which way did they go?", text("The intake should pull in. The transfer should lift up.", "If one went backwards, the results say which direction to flip."),
               pick("Intake", "CORRECT", *WENT), pick("Transfer", "CORRECT", *WENT)),
        step("Run empty", "No pollen in the robot. Both rollers run for 2 seconds.", "This is the normal current while collecting. The other half of the answer comes from the next step.", lambda: both("Running empty", 1.6, 1.3)),
        step("Run full", "Load 4 pollen and block the top so they can't get out. The rollers push against them for 2 seconds.",
             "The motors stall on purpose here, so the current jumps. Two seconds won't hurt them. Keep fingers out.", lambda: both("Pushing against 4 pollen", 7.1, 5.2)),
        step("Try it", "Empty the robot, keep the top blocked, then feed it pollen one at a time. It should stop itself at 4.",
             "This is exactly what matches use. The dashed lines are the new limits; it stops when a motor stays over its line for 200 ms. Press Stop if it never does.", try_it),
        inputs("Did it stop at 4?", text("It called itself full after 6.6 s.", "Too early: raise Intake.STALL_MS so a pollen squeezing past doesn't count. Too late: run this again."),
               pick("Stopped", "YES", ("YES", "Yes, at 4 pollen"), ("EARLY", "Too early"), ("LATE", "Too late or never"))),
        done({"Intake direction": "PASS", "Transfer direction": "PASS", "Intake current": "1.6 A empty, 7.1 A full", "Transfer current": "1.3 A empty, 5.2 A full", "Stops at 4 pollen": "PASS"}),
    ]),
    ("fly", "4. Flywheel", "Gets it to hold the right speed. About 2 minutes.", [
        step("Spin it up", "Keep clear of the flywheel, nothing loaded. It spins at 30% for 3 seconds.", "Checks that the speed sensor reads, and reads the right way.", lambda: wheel_at(.3, 3, 0.0, "Spinning at 30%")),
        step("7 speeds", "Nothing loaded. It goes from slow to fast in 7 steps, 42 seconds.",
             "At each step it notes how much power that speed took. Those points should make a straight line, and the line tells the robot how much power any speed needs.", seven_speeds),
        inputs("Test speed", text("What speed should it hold?", "Use one you really shoot at."), num("Speed (rpm)", 3000, "INT")),
        step("Hold 3000 rpm", "Nothing loaded. It should climb to the dashed line and stay there.",
             "Past the line and back is overshoot. Never reaching it means too little power (kV). Bouncing around it means kP is too high.", hold_speed),
        step("Shoot 4", "It shoots! Aim it at the hive from where you'd really shoot, load 4 pollen, press Start.",
             "It spins up to 3000 rpm, then both rollers feed with 40% extra power. The speed line should stay near the dashed one. No pollen? Press Start, then Stop, to skip.", shots),
        inputs("How many went in?", text("Counted 4 in 0.86 s. Wheel speed at each: 2990, 2935, 2918, 2907 rpm.", "Each volley is saved with its speeds, times and your answer, so keep going: about 5 at each setting is enough to see which is best."),
               num("Went in", 0, "INT"), pick("Then", "DONE", ("AGAIN", "Shoot 4 more"), ("DONE", "Done")), num("Speed (rpm)", 3000, "INT"), num("Boost (%)", 40, "DOUBLE")),
        done({"Speed sensor": "PASS: 1148 rpm at 30% power", "Power fit": "PASS: all speeds within 0.8% power of the line", "Gets up to speed": "PASS: in 1.6 s",
              "Holds speed": "PASS: average 3001 rpm, wobbles 38 rpm", "Volleys": "1 shot, 3 of 4 went in", "Fastest 4": "0.86 s at 3000 rpm with 40% boost, slowest pollen 93 rpm under"}),
    ]),
    ("turret", "5. Turret", text("Holds both servos at 175 while you put the gear on, then sweeps it.", "optional"), [
        step("Hold 175", "Turret gear off first. Both servos go to 175 and hold. Put the gear on facing straight forward, then press Stop.",
             "175 is the middle of their 350 degrees, so the turret can turn the same amount both ways.", lambda: turret(.5, .5, "Holding 175")),
        step("Sweep", "Slowly turns 90 degrees each way. Watch the wires. Press Stop when you've seen both sides.",
             "Stop right away if a wire gets tight or it buzzes hard (the two servos are fighting). It should go left first. If it goes right first, Turret.invertDirection has to be flipped.", lambda: turret(.243, .757, "Sweeping")),
        inputs("How was the sweep?", text("Did it turn freely both ways?", "If it buzzed, check each servo alone in TuningStation."),
               pick("Sweep", "GOOD", ("GOOD", "Smooth, wires fine"), ("WIRES", "Wires pulled or it hit something"), ("FIGHT", "Buzzed or barely moved"))),
        done({"Sweep": "PASS"}),
    ]),
    ("cam", "6. Camera", text("Finds where the Limelight is mounted, so tags can fix odometry drift.", "drives optional"), lambda job: [
        step("Check the camera", "Point the robot at the tipped-up cell. This just listens to the camera for 4 seconds.", "The Limelight takes about 20 seconds to boot after the robot turns on.", cam_check),
        *({"MOUNT": [
            step("It looks around", "Put the robot 4 ft in front of the tipped-up cell, facing it, with 2 ft clear around it. Stand back. It nudges itself around in small steps for a minute or two.",
                 "It stops after every nudge to look at the tags. It stays within about a foot of where it started.", cam_push),
            done({"Connection": "PASS: 90 frames a second", "Fit": "PASS: within 0.31 in over 44 looks", "Camera is": "6.4 in in front of center, 0.3 in left, 11.2 in up", "Camera points": "0.8 degrees left, 41.3 up, rolled -0.4", "Tilt": "PASS"})],
           "DRIFT": [
            step("Drift test", "Hold still facing the tipped-up cell for 2 seconds, push the robot all around, come back to face it, and hold still again. Repeat, then press Stop.",
                 "The first look remembers where the tags are. Every look after that shows how far odometry has drifted, and fixes it. A jump in the trail is a fix.", cam_drift),
            done({"Connection": "PASS: 90 frames a second", "Tag looks": "2 after the first", "Biggest drift it saw": "2.60 in", "Camera agrees": "CHECK: over 2 in. Slipping wheel, or the camera mount is off"})],
           "CELLS": [
            step("Look at the hives", "Put the robot where it shoots from, facing a tipped-up cell. It looks for 5 seconds.", "Up close it also sees the tipped-down cell behind it. This checks that it can tell them apart.", cells),
            inputs("Which cells are up?", text("Look at the hives.", "Up = tipped up, opening high."),
                   pick("Red hive", "AUDIENCE", ("AUDIENCE", "Audience side"), ("FAR", "Far side")), pick("Blue hive", "FAR", ("AUDIENCE", "Audience side"), ("FAR", "Far side"))),
            done({"Connection": "PASS: 90 frames a second", "Red hive": "PASS: got it right", "Blue hive": "couldn't see it from here"})]}[job]),
    ]),
    ("path", "7. Path following", text("Teaches Pedro how fast it drives and brakes. Do this last, and again if the robot gets heavier.", "drives"), [
        inputs("How much room?", text("Clear floor in front of the robot and to its left. More is better.",
               "It gets up to full speed, and coasts a couple of feet past the distance you type. Under 48 in, it may not reach top speed and the numbers come out low. If it hits something it stops itself."), num("Distance (in)", 48.0)),
        step("Full speed forward", "It drives 48 in forward at FULL speed, then coasts.", "Finds its top speed.", lambda: body([(1, 0, 0, .9, ""), (0, 0, 0, .8, "")]), False),
        step("Full speed left", "It drives 48 in to its left at FULL speed, then coasts.", "Sideways is slower on mecanum wheels, so it gets its own number.", lambda: body([(0, 1, 0, 1, ""), (0, 0, 0, .8, "")]), False),
        step("Coast forward", "It speeds up forward, cuts power and rolls to a stop.", "Finds how fast it slows down by itself.", lambda: body([(1, 0, 0, .6, ""), (0, 0, 0, 1, "")]), False),
        step("Coast left", "It speeds up to its left, cuts power and rolls to a stop.", "Finds how fast it slows down sideways.", lambda: body([(0, 1, 0, .7, ""), (0, 0, 0, 1, "")]), False),
        step("Spin and brake", "It spins left and right at 12 speeds. About a minute.", "Finds how far it keeps turning after the power is cut.", lambda: body([seg for i in range(1, 7) for seg in ((0, 0, i / 6 * (-1) ** i, .5, ""), (0, 0, 0, .4, ""))]), False),
        step("Quick spin", "One short spin, about a second.", "Finds how hard to correct when it points the wrong way.", lambda: body([(0, 0, .6, .5, ""), (0, 0, 0, .5, "")]), False),
        step("Brake forward", "It drives forward and back at many speeds. Keep 36 in clear in front, and a tile behind.", "Finds how far ahead it has to start braking.", lambda: body([seg for i in range(1, 7) for seg in ((i / 6 * (-1) ** i, 0, 0, .4, ""), (0, 0, 0, .4, ""))]), False),
        step("Brake sideways", "It drives left and right at many speeds. Keep 36 in clear on both sides.", "Finds how far ahead it has to start braking, sideways.", lambda: body([seg for i in range(1, 7) for seg in ((0, i / 6 * (-1) ** i, 0, .4, ""), (0, 0, 0, .4, ""))]), False),
        step("Nudge forward", "It drives 1 to 2 ft forward and stops.", "Finds how hard to correct when it is short of the target.", lambda: body([(.6, 0, 0, .5, ""), (0, 0, 0, .7, "")]), False),
        step("Nudge left", "It drives 1 to 2 ft to its left and stops.", "Finds how hard to correct when it is off to the side.", lambda: body([(0, .7, 0, .5, ""), (0, 0, 0, .7, "")]), False),
        done({"maxAchievableForwardVelocity": "75.18740978308978", "maxAchievableStrafeVelocity": "59.26722020586541", "naturalForwardDeceleration": "41.2", "naturalStrafeDeceleration": "68.9",
              "headingBrakingLinearCoefficient": "0.071", "headingBrakingQuadraticCoefficient": "0.0032", "heading kP": "2.14", "forwardBrakingLinearCoefficient": "0.093", "forwardBrakingQuadraticCoefficient": "0.0011",
              "strafeBrakingLinearCoefficient": "0.081", "strafeBrakingQuadraticCoefficient": "0.0013", "forwardTranslational Primary kP": "0.12", "forwardTranslational Secondary kP": "0.21",
              "strafeTranslational Primary kP": "0.15", "strafeTranslational Secondary kP": "0.24", "coast kV": "0.0131", "brake kV": "0.0118"}),
    ]),
    ("test", "8. Test drive", text("Does it end up where it's told? Drives short paths by itself.", "drives"), [
        inputs("Pick a test", text("What should it drive?", "Start with the straight line. Curve needs the distance both forward and to the left."),
               pick("Test", "LINE", ("LINE", "Straight line"), ("TURN", "Line while turning around"), ("CURVE", "Curve"), ("HOLD", "Hold still (you shove it)")), num("Distance (tiles)", 1.0)),
        step("Back and forth, 3 laps", "Clear 4 ft in front of it. It drives there and back 3 times.",
             "The ring is where it should stop. A trail that misses the ring by more every lap is drift; one that overshoots and comes back is tuning. If it hits something it stops itself.", laps),
        done({"Average miss": "0.38 in", "Worst miss": "PASS: 0.61 in (under 1 is good)"}),
    ]),
]
CAM_JOB = inputs("What do you want to do?", text("You need a hive with a cell tipped up. Start with the first one.", "It uses the 4 tags under the cell. Best camera mount: tilted 42 degrees up, lens 8 to 12 in off the floor, level, facing the same way as the shooter."),
                 pick("Job", "MOUNT", ("MOUNT", "Find where the camera is mounted"), ("DRIFT", "Test fixing drift"), ("CELLS", "Can it tell which cells are up")))

# ---------------------------------------------------------------------------------------------
# Setup page backend (Pedro's protocol)
# ---------------------------------------------------------------------------------------------
class Quit(Exception): pass
_req = [0]

def ask(c, screen):
    """Shows a screen and waits for its answer."""
    _req[0] += 1
    ws_send(c, dict(screen, requestId=_req[0]))
    m = ws_recv(c)
    if m is None or m.get("type") == "abort":
        raise Quit
    if m.get("requestId") != _req[0]:
        print("Page answered the wrong screen:", m, flush=True)
    return m

def run_step(c, s):
    ask(c, {"type": "confirm", "title": s["title"], "message": s["message"]})
    _req[0] += 1
    ws_send(c, {"type": "opModeRunning", "requestId": _req[0], "name": s["title"], "canStop": s["stop"]})
    STATUS.update(activeOpMode=s["title"], activeOpModeStatus="RUNNING")
    try:
        for data in s["sim"]():
            broadcast(data)
            if select.select([c], [], [], DT)[0]:
                m = ws_recv(c)
                if m is None or m.get("type") == "abort":
                    raise Quit
                if m.get("type") == "stopOpMode" and s["stop"]:
                    return
    finally:
        STATUS.update(activeOpMode="$Stop$Robot$", activeOpModeStatus="STOPPED")

def tuner_session(c):
    msg = ws_recv(c)
    tuner = next((t for t in TUNERS if t[0] == msg.get("id")), None)
    if tuner is None:
        ws_send(c, {"type": "error", "message": "Unknown tuner"})
        return
    ws_send(c, {"type": "init", "name": tuner[1]})
    screens = tuner[3]
    try:
        if callable(screens):
            screens = screens(ask(c, CAM_JOB)["values"]["Job"])
        for s in screens:
            if s["type"] == "step":
                run_step(c, s)
            elif s["type"] in ("complete", "error"):
                lines = [f"{k}: {v}" for k, v in s.get("results", {}).items()]
                bad = next((l for l in lines if ": CHECK" in l or ": FAIL" in l), "")
                PROGRESS[tuner[1]] = {"v": "FAIL" if s["type"] == "error" else "CHECK" if bad else "PASS", "when": time.strftime("%Y%m%d_%H%M%S"),
                                      "numbers": NUMBERS in s.get("results", {}).values(), "todo": s.get("message", "") or bad.replace(": CHECK", "")}
                ws_send(c, s)
            else:
                values = ask(c, s)["values"]
                print("Form", s["inputs"]["name"], values, flush=True)
        while ws_recv(c) is not None:
            pass
    except Hit as e:
        ws_send(c, {"type": "error", "message": str(e)})
        while ws_recv(c) is not None:
            pass
    except Quit:
        pass

class SetupHttp(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=SETUP_PAGE, **k)
    def log_message(self, *a): pass
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()
    def do_GET(self):
        if self.path.startswith("/api/tuners"):
            # the robot's list isn't in order either
            body = json.dumps([{"id": i, "name": n, "description": d} for i, n, d, _ in sorted(TUNERS)]).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.split("?")[0] in ("/", "/index.html"):  # the page blocks driving steps on 127.0.0.1 (a cable); not here. ?usb shows that
            body = open(os.path.join(SETUP_PAGE, "index.html"), encoding="utf8").read().replace('"use strict";', '"use strict"; window.PREVIEW = true;', 1).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(body)
            return
        super().do_GET()

# ---------------------------------------------------------------------------------------------
# FTC Dashboard backend
# ---------------------------------------------------------------------------------------------
PROGRESS = {}  # what pedro/SetupProgress.java makes from the saved files
STATUS = {"enabled": True, "available": True, "activeOpMode": "$Stop$Robot$", "activeOpModeStatus": "STOPPED",
          "warningMessage": "PREVIEW: pretend robot", "errorMessage": "", "batteryVoltage": 12.8}
CLIENTS = []

def broadcast(data):
    packet = {"timestamp": int(time.time() * 1000), "data": {k: str(v) for k, v in data.items()}, "log": [], "field": {"ops": []}, "fieldOverlay": {"ops": []}}
    for c, lock in list(CLIENTS):
        try:
            ws_send(c, {"type": "RECEIVE_TELEMETRY", "telemetry": [packet]}, lock)
        except OSError:
            pass

def dash_session(c):
    me = (c, threading.Lock())
    ws_send(c, {"type": "RECEIVE_OP_MODE_LIST", "opModeInfoList": []}, me[1])
    ws_send(c, {"type": "RECEIVE_ROBOT_STATUS", "status": STATUS}, me[1])
    CLIENTS.append(me)
    try:
        while True:
            m = ws_recv(c)
            if m is None:
                break
            if m.get("type") == "GET_ROBOT_STATUS":
                ws_send(c, {"type": "RECEIVE_ROBOT_STATUS", "status": STATUS}, me[1])
            if m.get("type") == "GET_CONFIG":
                steps = {"STEPS": {"__type": "string", "__value": json.dumps(PROGRESS)}}
                ws_send(c, {"type": "RECEIVE_CONFIG", "configRoot": {"__type": "custom", "__value": {"Setup progress": {"__type": "custom", "__value": steps}}}}, me[1])
    finally:
        CLIENTS.remove(me)

class DashHttp(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=CACHE, **k)
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.rstrip("/") in ("", "/dash"):
            self.path = "/dash/index.html"
        super().do_GET()

def http_server(port, handler):
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    socketserver.ThreadingTCPServer.daemon_threads = True
    socketserver.ThreadingTCPServer(("127.0.0.1", port), handler).serve_forever()

if __name__ == "__main__":
    unpack_dash()
    for target, args in ((ws_server, (12649, tuner_session)), (ws_server, (8000, dash_session)),
                         (http_server, (8080, DashHttp)), (http_server, (10158, SetupHttp))):
        threading.Thread(target=target, args=args, daemon=True).start()
    print("Pretend robot running" + (", and it will crash into something" if CRASH else "") + " (Ctrl+C to stop):")
    print("  Setup page:     http://127.0.0.1:10158")
    print("  FTC Dashboard:  http://127.0.0.1:8080/dash", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
