"""
Preview the setup steps with NO robot: a pretend robot on this laptop.

    python tools/preview/preview.py

Then open (use 127.0.0.1, not localhost):
    Pedro tuner page:  http://127.0.0.1:10158
    FTC Dashboard:     http://127.0.0.1:8080/dash
    Panels:            http://127.0.0.1:8001

The pages are the real ones, taken from the Pedro tuning and FTC Dashboard libraries in the
Gradle cache (build the project once so they're there). They're unpacked to
%TEMP%/biobuzz-preview; delete that folder after a library update. Everything behind them is pretend:
- The tuner page plays a script of our setup steps (pedro/procedures/). Buttons work and move
  to the next screen, but your answers don't change anything, and the numbers are examples.
  Keep the script in step with the Java when the steps change.
- FTC Dashboard shows the field check from "1. Odometry setup" on a loop: the robot pushed
  from the red wall's audience corner to its far corner, and the green ring where it should end.
It doesn't run our Java code. Ctrl+C to stop. Only standard Python, nothing to install.
"""
import base64, glob, hashlib, http.server, io, json, math, os, socket, socketserver, struct, sys, tempfile, threading, time, uuid, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
# Short path outside the repo: Panels' file names are long enough to hit Windows' path limit.
CACHE = os.path.join(tempfile.gettempdir(), "biobuzz-preview")
GRADLE = os.path.join(os.path.expanduser("~"), ".gradle", "caches", "modules-2", "files-2.1")

# ---------------------------------------------------------------------------------------------
# Page files from the libraries
# ---------------------------------------------------------------------------------------------
def unpack(pattern, inside, out):
    """Extract assets/<inside>/ from the newest matching .aar into .cache/<out>."""
    dest = os.path.join(CACHE, out)
    if os.path.isfile(os.path.join(dest, "index.html")):
        return dest
    aars = sorted(glob.glob(os.path.join(GRADLE, pattern)), key=os.path.getmtime)
    if not aars:
        sys.exit("Can't find " + pattern + " in the Gradle cache. Build the project once "
                 "(gradlew :TeamCode:compileDebugJavaWithJavac), then run this again.")
    with zipfile.ZipFile(aars[-1]) as z:
        prefix = "assets/" + inside + "/"
        for n in z.namelist():
            if n.startswith(prefix) and not n.endswith("/"):
                path = os.path.join(dest, *n[len(prefix):].split("/"))
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "wb") as f:
                    f.write(z.read(n))
    return dest

TUNER_PAGE = unpack(os.path.join("com.pedropathing", "tuning", "*", "*", "tuning-*.aar"), "pedro", "pedro")
DASH_PAGE = unpack(os.path.join("com.acmerobotics.slothboard", "dashboard", "*", "*", "dashboard-*.aar"), "dash", "dash")

def unpack_panels():
    """Panels is split over several libraries (core + one per plugin): merge their web/ folders,
    and take the BioBuzz field picture out of the field plugin."""
    dest = os.path.join(CACHE, "panels")
    if os.path.isfile(os.path.join(dest, "web", "index.html")):
        return dest
    newest = {}
    for aar in glob.glob(os.path.join(GRADLE, "com.bylazar", "*", "*", "*", "*.aar")):
        name = aar.split(os.sep)[-4]
        if name not in newest or os.path.getmtime(aar) > os.path.getmtime(newest[name]):
            newest[name] = aar
    if "panels" not in newest:
        sys.exit("Can't find Panels in the Gradle cache. Build the project once, then run this again.")
    for name, aar in newest.items():
        with zipfile.ZipFile(aar) as z:
            for n in z.namelist():
                if n.startswith("assets/web/") and not n.endswith("/"):
                    path = os.path.join(dest, *n[len("assets/"):].split("/"))
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    with open(path, "wb") as f:
                        f.write(z.read(n))
            if name == "field":
                with zipfile.ZipFile(io.BytesIO(z.read("classes.jar"))) as cj:
                    with open(os.path.join(dest, "biobuzz-dark.png"), "wb") as f:
                        f.write(cj.read("biobuzz-dark.png"))
    return dest

PANELS = unpack_panels()

# ---------------------------------------------------------------------------------------------
# Tuner page script (keep in step with pedro/procedures/*.java)
# ---------------------------------------------------------------------------------------------
TILE, SIZE = 141.5 / 6, 141.5
GO = " Press Continue and it starts."
def f1(v): return f"{v:.1f}"
def confirm(t, m): return {"type": "confirm", "title": t, "message": m}
def step(t, m, stop): return [confirm(t, m + GO), {"type": "opModeRunning", "name": t, "canStop": stop}]
def inputs(name, desc, *fields): return {"type": "inputs", "inputs": {"name": name, "description": desc, "fields": list(fields)}}
def num(n, v, kind="DOUBLE"): return {"id": n, "name": n, "type": kind, "defaultValue": v}
def flag(n, v): return {"id": n, "name": n, "type": "BOOLEAN", "defaultValue": v}
def pick(n, opts, v): return {"id": n, "name": n, "type": "ENUM", "defaultValue": v, "options": [{"name": a, "displayName": b} for a, b in opts]}
def done(results, code=None): return {"type": "complete", "results": results, "resultCode": {"JAVA": code} if code else {}}
WENT = [("CORRECT", "Pulled IN / moved UP (correct)"), ("BACKWARDS", "Pushed OUT / moved DOWN (backwards)"), ("STILL", "Didn't move")]
TURN = [("CCW", "Counterclockwise (turret turned LEFT, seen from above)"), ("CW", "Clockwise (turned RIGHT)"), ("STILL", "Didn't move")]
SIDE = [("LEFT", "Points LEFT of forward"), ("RIGHT", "Points RIGHT of forward")]
CELL_UP = [("AUDIENCE", "Audience-side cell is up"), ("FAR", "Far-side cell is up")]
HOLD = " Press Stop on this page when you've seen it."

TUNERS = [
    ("odom", "1. Odometry setup", "Checks the odometry config in the code: directions, distance, heading sign and pod offsets.", [
        confirm("Directions we use", f"Robot FORWARD = the intake side. Robot LEFT = the robot's own left (sit on it facing forward). Counterclockwise (seen from above) is + heading. Use tile seams to measure: one tile = {f1(TILE)} in, two tiles = {f1(2*TILE)} in."),
        inputs("Push distance", "How far you'll push the robot in steps 1 and 2 (inches). Two tiles along a seam is easiest.", num("Distance (in)", 47.2)),
        *step("Push FORWARD", "Line the robot up on a tile seam. Then push it straight FORWARD (intake first) 47.2 in and press Stop.", True),
        *step("Push LEFT", "Push the robot straight to ITS OWN LEFT 47.2 in (don't turn it) and press Stop.", True),
        *step("Motors drive forward, then left", "Clear about 3 ft around the robot. It drives forward a little, then left a little, on its own. Press Stop any time.", True),
        inputs("Spin", "The robot spins in place, clockwise, on its own.", num("Turns", 3.0), num("Power", 0.3)),
        *step("Spin in place", "Clear about 3 ft around the robot. It spins clockwise in place on its own. Press Stop any time; it also stops itself if the heading stops changing.", True),
        inputs("Field position", "Checks that odometry knows where the robot is ON THE FIELD. Measure from each face of the robot to its center of rotation (the odometry center), outermost part of that face (bumper, plate) since that's what touches the wall.",
               pick("Alliance side", [("RED", "Red (start on the red wall)"), ("BLUE", "Blue (start on the blue wall)")], "RED"),
               num("Back face to center (in)", 9.0), num("Right side to center (in)", 9.0), num("Left side to center (in)", 9.0)),
        *step("Field position", "Put the robot in the audience corner of the RED wall: BACK flat on the RED wall, RIGHT side flat on the side wall, facing into the field. Then push it along the RED wall (go around the flower on that wall) into the far corner (away from the audience): BACK flat on the RED wall, LEFT side flat on the side wall. Don't turn it. Press Stop. Watch FTC Dashboard: the robot should end on the green ring.", True),
        done({"1 forward: x moved": "47.0 in (want +47.2)", "1 forward: y drift": "0.3 in (want about 0)", "1 forward": "PASS",
              "2 left: y moved": "47.4 in (want +47.2)", "2 left: x drift": "-0.2 in (want about 0)", "2 left": "PASS",
              "3 motors forward: x moved": "11.2 in (want +)", "3 motors left: y moved": "9.8 in (want +)", "3 motors": "PASS",
              "4 heading while turning clockwise": "-1078.6 deg (want negative)", "4 heading sign": "PASS",
              "4 drift circle": "0.3 in (under 0.5 = offsets are good)", "4 offsets": "PASS",
              "5 field: started at": "(9.0, 9.0) heading 0.0", "5 field: should be at": "(9.0, 132.5)",
              "5 field: odometry says": "(9.4, 131.6) heading 0.8", "5 field": "PASS: off by 1.0 in, heading 0.8 deg"}),
    ]),
    ("intake", "2. Intake + transfer setup", "Checks intake and transfer directions, then measures current for full detection.", [
        confirm("Before you start", "Hands clear of the rollers. No balls in the robot for steps 1 to 3."),
        inputs("Test power", "Power and time for each test run.", num("Power (0 to 1)", 0.5), num("Seconds", 1.5)),
        *step("Intake alone", "Runs the intake. Watch which way it spins.", False),
        inputs("Intake", "Which way did the intake go?", pick("It went", WENT, "CORRECT")),
        *step("Transfer alone", "Runs the transfer. Watch which way it moves.", False),
        inputs("Transfer", "Which way did the transfer go?", pick("It went", WENT, "CORRECT")),
        *step("Both, empty", "Runs both at full power with no balls. This is the normal current while collecting.", False),
        confirm("Jam test", "Close the gate (or block the top) and load balls until it's FULL (4 balls). The next step runs both at full power for 2 s so the rollers push against the balls."),
        *step("Both, full", "Runs both at full power against a full load.", False),
        done({"1 intake": "PASS (INTAKE_DIR = REVERSE)", "1 intake current": "1.42 A at power 0.5",
              "2 transfer": "PASS (TRANSFER_DIR = REVERSE)", "2 transfer current": "1.10 A at power 0.5",
              "3 free-running current": "intake 2.31 A, transfer 1.85 A", "4 jammed current": "intake 7.90 A, transfer 6.40 A",
              "full detection": "Use the limits below (halfway between empty and full)."},
             "// Subsystems/Intake.java\npublic static boolean WATCH_INTAKE = true;\npublic static boolean WATCH_TRANSFER = true;\n"
             "public static double INTAKE_STALL_AMPS = 5.11;\npublic static double TRANSFER_STALL_AMPS = 4.13;"),
    ]),
    ("turret", "3. Turret setup", "Center the turret, test each servo alone, then both together.", [
        confirm("Before you start", "Axon programmer on BOTH servos: loss of signal = Release, full range, no inversion, power limit about 66% on hub ports. Turn the turret by hand with the power off: wires must reach both ways without snagging. The turret WILL move in these steps."),
        *step("Left servo alone", "Left servo moves from center to center + 0.05. Right servo stays limp. Watch which way the turret turns." + HOLD, True),
        inputs("Left servo", "When the left servo's position went UP, the turret turned:", pick("Turned", TURN, "CCW")),
        *step("Right servo alone", "Same move with the RIGHT servo; left stays limp." + HOLD, True),
        inputs("Right servo", "When the right servo's position went UP, the turret turned:", pick("Turned", TURN, "CCW")),
        *step("Center (left servo)", "Left servo holds 0.500. Right stays limp. The turret should point straight FORWARD." + HOLD, True),
        inputs("Is it forward?", "How many degrees off forward is the turret? 0 = forward. If it's way off (more than ~20 deg), loosen the turret gear and re-mesh it so it faces forward at this position, then answer 0 and re-run.",
               num("Degrees off", 0.0), pick("Which side", SIDE, "LEFT")),
        *step("Center (right servo)", "Now the RIGHT servo alone holds 0.500. Left limp. How far is it from forward?" + HOLD, True),
        inputs("Right servo offset", "Degrees off forward with the right servo holding center (0 = forward).", num("Degrees off", 0.0), pick("Which side", SIDE, "LEFT")),
        *step("Left alone (current baseline)", "Left servo holds center, for a current baseline." + HOLD, True),
        *step("Both together", "Both servos hold center (right gets the offset). Listen: they should be quiet." + HOLD, True),
        inputs("Both servos", "Hub current: left alone 0.42 A, both 0.61 A. A big jump or buzzing = fighting.",
               pick("Sound", [("QUIET", "Quiet"), ("BUZZING", "Buzzing / straining")], "QUIET"), num("If buzzing: nudge right offset by", 0.0)),
        inputs("Servo range (optional)", "Both servos move from center to center + 0.25. Measure the turret angle with a protractor or phone.", flag("Run the range test", False)),
        done({"1 left servo": "turns CCW", "2 right servo": "turns CCW", "1-2 direction": "PASS: both turn CCW. invertDirection = false",
              "3 centerPos": "0.507", "4 rightOffsetPos": "-0.004", "5 both together": "hub current 0.61 A (left alone 0.42 A)"},
             "// Subsystems/Turret.java\npublic static double centerPos = 0.507;\npublic static boolean invertDirection = false;\n"
             "public static double rightOffsetPos = -0.004;\npublic static double servoRangeDeg = 355.0;\n"
             "// then set Tuned.TURRET = true once it aims right in MainDrive"),
    ]),
    ("ll", "4. Limelight setup", "Pipeline, connection, which cells it sees, and where the camera is mounted.", [
        confirm("Limelight pipeline", "Open the Limelight web page (laptop on USB to the Limelight: http://172.29.0.1:5801, or limelight.local:5801). Pick a pipeline slot, set it to AprilTags, family 36h11, tag size 82.55 mm (3.25 in). Note the slot number for the next box."),
        inputs("Pipeline", "Which pipeline slot is the AprilTag pipeline?", num("Pipeline slot", 0, "INT")),
        *step("Connection", "Runs the Limelight for 5 s. Point it at any tag if you can.", False),
        confirm("Seen vs up", "Put the robot where it shoots from, facing the hives. The tags are under each cell, facing down. Whether the camera sees the UP cells' tags or the DOWN cells' tags depends on how it's mounted; this step finds out."),
        *step("From the shooting spot", "Runs the Limelight for 5 s.", False),
        inputs("Which cells are up?", "Look at the hives: which cell is up on each?", pick("Red hive", CELL_UP, "AUDIENCE"), pick("Blue hive", CELL_UP, "FAR")),
        inputs("Camera mount", "Measure from the robot's center of rotation (the odometry center). Forward = toward the intake, left = robot's left, up = lens height off the floor. Pitch + = tilted up. Yaw + = turned left.",
               num("Forward (in)", 0.0), num("Left (in)", 0.0), num("Up (in)", 0.0), num("Pitch (deg, + up)", 0.0), num("Yaw (deg, + left)", 0.0)),
        done({"2 connection": "PASS: 452 frames (90/s), tags [34, 35, 42, 43]", "3 cells seen": "[RED_AUDIENCE, BLUE_FAR]",
              "3 seen = up?": "YES: it only sees UP cells. Vision.AIM_AT_UP_CELL can work."},
             "// Subsystems/Vision.java\npublic static int PIPELINE = 0;\n"
             "public static double CAMERA_FORWARD_IN = 6.5, CAMERA_LEFT_IN = 0.0, CAMERA_UP_IN = 11.0;\n"
             "public static double CAMERA_PITCH_DEG = 20.0, CAMERA_YAW_DEG = 0.0;"),
    ]),
    ("mec", "Mecanum Tuner", "A procedure to find the directions of mecanum wheels.", [confirm("Pedro's own tuner", "Not part of the preview: this one is Pedro's, it runs as-is on the robot.")]),
    ("tests", "Tests", "A procedure for testing the Follower.", [confirm("Pedro's own tuner", "Not part of the preview: this one is Pedro's, it runs as-is on the robot.")]),
    ("pin", "Pinpoint Tuner", "A procedure for tuning the Pinpoint localizer.", [confirm("Pedro's own tuner", "Not part of the preview: this one is Pedro's, it runs as-is on the robot.")]),
    ("fore", "Foresight Tuner", "A procedure for tuning the Foresight Algorithm.", [confirm("Pedro's own tuner", "Not part of the preview: this one is Pedro's, it runs as-is on the robot.")]),
]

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
# Tuner page backend
# ---------------------------------------------------------------------------------------------
def tuner_session(c):
    msg = ws_recv(c)
    tuner = next((t for t in TUNERS if t[0] == msg.get("id")), None)
    if tuner is None:
        ws_send(c, {"type": "error", "message": "Unknown tuner"})
        return
    ws_send(c, {"type": "init", "name": tuner[1]})
    for i, screen in enumerate(tuner[3]):
        s = dict(screen, requestId=i + 1)
        ws_send(c, s)
        if s["type"] == "complete":
            break
        if s["type"] == "opModeRunning" and not s["canStop"]:
            time.sleep(2.5)  # a step that ends by itself
            continue
        reply = ws_recv(c)
        if reply is None or reply.get("type") == "abort":
            return
    while ws_recv(c) is not None:
        pass

class TunerHttp(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=TUNER_PAGE, **k)
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith("/api/tuners"):
            body = json.dumps([{"id": i, "name": n, "description": d} for i, n, d, _ in TUNERS]).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(body)
            return
        if not os.path.isfile(os.path.join(TUNER_PAGE, self.path.split("?")[0].lstrip("/"))):
            self.path = "/index.html"  # page routes like /tuner/odom
        super().do_GET()

# ---------------------------------------------------------------------------------------------
# FTC Dashboard backend: the field check, drawn the way Utility/DashboardField.java draws it
# (VIEW = DRIVER, red alliance, so no rotation).
# ---------------------------------------------------------------------------------------------
CENTER = SIZE / 2
def p(x, y): return x - CENTER, y - CENTER

def line(ops, a, b):
    (x1, y1), (x2, y2) = p(*a), p(*b)
    ops.append({"type": "polyline", "xPoints": [x1, x2], "yPoints": [y1, y2]})

def circle(ops, x, y, r, stroke=True):
    cx, cy = p(x, y)
    ops.append({"type": "circle", "x": cx, "y": cy, "radius": r, "stroke": stroke})

def background(ops):
    ops += [{"type": "stroke", "color": "#555555"}, {"type": "strokeWidth", "width": 1}]
    for i in range(1, 6):
        line(ops, (i * TILE, 0), (i * TILE, SIZE))
        line(ops, (0, i * TILE), (SIZE, i * TILE))
    ops.append({"type": "stroke", "color": "#888888"})
    xs, ys = zip(*[p(0, 0), p(SIZE, 0), p(SIZE, SIZE), p(0, SIZE)])
    ops.append({"type": "polygon", "xPoints": list(xs), "yPoints": list(ys), "stroke": True})
    for x, color in ((CENTER - 12.75, "#ff4444"), (CENTER + 12.75, "#4488ff")):  # hives, Field.RED/BLUE_HIVE_X
        ops += [{"type": "stroke", "color": color}, {"type": "strokeWidth", "width": 2}]
        line(ops, (x, CENTER - 15.44), (x, CENTER + 15.44))
        ops.append({"type": "strokeWidth", "width": 1})
        circle(ops, x, CENTER - 15.44, 3)
        circle(ops, x, CENTER + 15.44, 3)

# The push: red audience corner -> out around the flower -> red far corner, slight odometry error.
START, END = (9.0, 9.0), (9.0, SIZE - 9.0)
PATH = [START, (9, 30), (24, 40), (24, 56), (9, 66), END]
def robot_at(t):
    """t from 0 to 1 along the path; odometry drifts to (9.4, 131.6, 0.8 deg) at the end.
    The heading swings up to 90 deg mid-path (so turning shows) and is back to straight at the end."""
    segs = [math.dist(a, b) for a, b in zip(PATH, PATH[1:])]
    d = t * sum(segs)
    for (a, b), L in zip(zip(PATH, PATH[1:]), segs):
        if d <= L:
            k = d / L
            x, y = a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k
            break
        d -= L
    else:
        x, y = END
    return x + 0.4 * t, y - 0.9 * t, math.radians(0.8 * t + 90 * math.sin(math.pi * t) ** 2)

def dash_packet(x, y, h):
    ops = []
    background(ops)
    ops += [{"type": "stroke", "color": "#00C853"}, {"type": "strokeWidth", "width": 2}]
    circle(ops, *END, 3)
    ops += [{"type": "stroke", "color": "#3F51B5"}, {"type": "strokeWidth", "width": 2}]
    circle(ops, x, y, 9)
    line(ops, (x, y), (x + math.cos(h) * 9, y + math.sin(h) * 9))
    return {"timestamp": int(time.time() * 1000),
            "data": {"x": round(x, 2), "y": round(y, 2), "heading deg": round(math.degrees(h), 2),
                     "off by in": round(math.dist((x, y), END), 2), "PREVIEW": "pretend robot, not real data"},
            "log": [], "field": {"ops": []}, "fieldOverlay": {"ops": ops}}

def dash_session(c):
    lock = threading.Lock()
    status = {"enabled": True, "available": True, "activeOpMode": "Field position", "activeOpModeStatus": "RUNNING",
              "warningMessage": "PREVIEW: pretend robot", "errorMessage": "", "batteryVoltage": 12.8}
    ws_send(c, {"type": "RECEIVE_OP_MODE_LIST", "opModeInfoList": [{"name": "Field position", "group": "Pedro Tuning"}]}, lock)
    ws_send(c, {"type": "RECEIVE_ROBOT_STATUS", "status": status}, lock)
    alive = [True]
    def telemetry():
        t0 = time.time()
        while alive[0]:
            t = ((time.time() - t0) % 12) / 9  # 9 s push, 3 s parked at the end
            ws_send(c, {"type": "RECEIVE_TELEMETRY", "telemetry": [dash_packet(*robot_at(min(t, 1)))]}, lock)
            time.sleep(0.05)
    threading.Thread(target=telemetry, daemon=True).start()
    try:
        while True:
            m = ws_recv(c)
            if m is None:
                break
            if m.get("type") == "GET_ROBOT_STATUS":
                ws_send(c, {"type": "RECEIVE_ROBOT_STATUS", "status": status}, lock)
    finally:
        alive[0] = False

class DashHttp(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=os.path.dirname(DASH_PAGE), **k)
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.rstrip("/") in ("", "/dash"):
            self.path = "/dash/index.html"
        super().do_GET()

# ---------------------------------------------------------------------------------------------
# ---------------------------------------------------------------------------------------------
# Panels backend (192.168.43.1:8001 on the robot): the same field check, drawn the way
# Utility/PanelsDraw.java draws it (positions x 144/141.5 onto Panels' 144 in BioBuzz picture,
# red drivers' view).
# ---------------------------------------------------------------------------------------------
PANELS_WEB = os.path.join(PANELS, "web")
PLUGIN_IDS = sorted(d for d in os.listdir(os.path.join(PANELS_WEB, "plugins"))) if os.path.isdir(os.path.join(PANELS_WEB, "plugins")) else []
PLUGIN_CONFIG = {"com.bylazar.telemetry": {"telemetryUpdateInterval": 75}, "com.bylazar.lights": {"lightsUpdateInterval": 100},
                 "com.bylazar.battery": {"test": "test"}}
BG_ID = str(uuid.uuid4())
K = 144.0 / SIZE

def plugin_file(pid, name):
    with open(os.path.join(PANELS_WEB, "plugins", pid, name), "rb") as f:
        return f.read()

def plugins_response():
    plugins = []
    for pid in PLUGIN_IDS:
        details = json.loads(plugin_file(pid, "config.json"))
        config = dict({"isDev": False, "isEnabled": True}, **PLUGIN_CONFIG.get(pid, {}))
        plugins.append({"config": config, "details": details})
    return json.dumps({"messageID": "pluginsDetails", "pluginID": "core", "data": {"plugins": plugins, "skippedPlugins": []}})

PLUGINS_JSON = plugins_response()

# Our team look, straight from the repo so edits show on reload (same as TeamCode/build.gradle
# does for the robot: Panels' page plus our stylesheet and script).
TEAM_WEB = os.path.join(os.path.dirname(os.path.dirname(HERE)), "TeamCode", "src", "main", "assets", "web")

def panels_index():
    with open(os.path.join(PANELS_WEB, "index.html"), encoding="utf-8") as f:
        html = f.read()
    return html.replace("</head>", '<link rel="stylesheet" href="/team/theme.css" />\n'
                        '    <script src="/team/theme.js"></script>\n'
                        '    <script src="/team/layouts.js"></script>\n  </head>').encode()

class PanelsHttp(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k): super().__init__(*a, directory=PANELS_WEB, **k)
    def log_message(self, *a): pass
    def end_headers(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        super().end_headers()
    def reply(self, body, ctype, gzip=False):
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        if gzip:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)
    def do_GET(self):
        uri = self.path.split("?")[0].strip("/")
        if uri == "api/plugins":
            return self.reply(PLUGINS_JSON.encode(), "text/html")
        if uri == "api/sha256":
            return self.reply(hashlib.sha256(PLUGINS_JSON.encode()).hexdigest().encode(), "text/html")
        if uri == "api/shas":
            return self.reply(json.dumps({p: hashlib.sha256(plugin_file(p, "svelte.js")).hexdigest() for p in PLUGIN_IDS}).encode(), "application/json")
        for pid in PLUGIN_IDS:
            if uri == "api/svelte/" + pid:
                return self.reply(plugin_file(pid, "svelte.js"), "application/javascript", gzip=True)  # stored gzipped
            if uri == "api/svelte/" + pid + "/sha256":
                return self.reply(hashlib.sha256(plugin_file(pid, "svelte.js")).hexdigest().encode(), "text/plain")
            if uri == "api/configs/" + pid:
                return self.reply(plugin_file(pid, "config.json"), "application/json")
        if uri.startswith("team/"):
            path = os.path.join(TEAM_WEB, *uri.split("/"))
            if os.path.isfile(path):
                with open(path, "rb") as f:
                    body = f.read()
                kind = {"css": "text/css", "js": "application/javascript", "svg": "image/svg+xml",
                        "png": "image/png"}.get(uri.rsplit(".", 1)[-1], "application/octet-stream")
                return self.reply(body, kind)
        # Like the robot: anything that isn't a file gets the page (routes such as
        # /docs/com.bylazar.docs have dots in them, so don't go by the name).
        if uri in ("", "index.html") or not os.path.isfile(os.path.join(PANELS_WEB, *uri.split("/"))):
            return self.reply(panels_index(), "text/html")
        super().do_GET()

# The robot pictures PanelsDraw uses (TeamCode/src/main/assets/team/robot, made by
# tools/robot-sprites/make_sprites.py): one per STEP degrees, SIZE inches square, centered on the pose.
SPRITE_DIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), "TeamCode", "src", "main", "assets", "team", "robot")

def load_sprites():
    try:
        with open(os.path.join(SPRITE_DIR, "sprites.txt"), encoding="utf-8") as f:
            cfg = dict(line.strip().split("=") for line in f if "=" in line)
        step, size = int(cfg["step_deg"]), float(cfg["size_in"])
        ids = []
        for deg in range(0, 360, step):
            with open(os.path.join(SPRITE_DIR, "robot_%03d.png" % deg), "rb") as f:
                ids.append((str(uuid.uuid4()), base64.b64encode(f.read()).decode()))
        return step, size, ids
    except (OSError, KeyError, ValueError):
        return None

SPRITES = load_sprites()

def panels_canvas(x, y, h):
    style = lambda fill, line, w: {"fill": fill, "outlineFill": line, "outlineWidth": w}
    items = [{"type": "CIRCLE", "x": END[0] * K, "y": END[1] * K, "r": 3 * K, "style": style("transparent", "#00C853", 0.8)}]
    if SPRITES:
        step, size, ids = SPRITES
        i = round((math.degrees(h) % 360) / step) % len(ids)
        items.append({"type": "IMAGE", "x": (x - size / 2) * K, "y": (y - size / 2) * K, "w": size * K, "h": size * K,
                      "id": ids[i][0]})
    else:
        r = 9.0
        items += [
            {"type": "CIRCLE", "x": x * K, "y": y * K, "r": r * K, "style": style("transparent", "#3F51B5", 0.8)},
            {"type": "LINE", "x1": x * K, "y1": y * K, "x2": (x + math.cos(h) * r) * K, "y2": (y + math.sin(h) * r) * K,
             "style": style("transparent", "#3F51B5", 0.8)},
        ]
    preset = {"name": "BioBuzz 141.5", "offsetX": -72.0, "offsetY": -72.0, "rotation": "DEG_0",
              "flipX": False, "flipY": True, "reverseXY": False}
    return {"preset": preset, "items": items, "bgID": BG_ID}

def panels_session(c):
    lock = threading.Lock()
    send = lambda pid, mid, data: ws_send(c, {"pluginID": pid, "messageID": mid, "data": data}, lock)
    with open(os.path.join(PANELS, "biobuzz-dark.png"), "rb") as f:
        bg = base64.b64encode(f.read()).decode()
    presets = [{"name": n, "offsetX": ox, "offsetY": oy, "rotation": rot, "flipX": False, "flipY": fy, "reverseXY": rev}
               for n, ox, oy, rot, fy, rev in (("Panels", 0, 0, "DEG_0", False, True), ("Pedro Pathing", -72, -72, "DEG_90", True, False))]
    op = {"name": "Field position", "group": "Pedro Tuning", "flavour": "TELEOP", "source": "ANDROID_STUDIO",
          "defaultGroup": "$$$$$$$", "autoTransition": ""}
    images = {BG_ID: bg}
    if SPRITES:
        images.update(dict(SPRITES[2]))
    send("com.bylazar.field", "canvasImages", images)
    send("com.bylazar.field", "canvasPresets", presets)
    send("com.bylazar.opmodecontrol", "opModesList", {"opModes": [op]})
    send("com.bylazar.opmodecontrol", "activeOpMode", {"opMode": op, "status": "RUNNING", "startTimestamp": int(time.time() * 1000)})
    alive = [True]
    def loop():
        t0, last_clock = time.time(), 0
        while alive[0]:
            t = ((time.time() - t0) % 12) / 9
            x, y, h = robot_at(min(t, 1))
            send("com.bylazar.field", "canvasPacket", panels_canvas(x, y, h))
            send("com.bylazar.telemetry", "telemetryPacket",
                 [f"x: {x:.1f}", f"y: {y:.1f}", f"heading deg: {math.degrees(h):.1f}",
                  f"off by in: {math.dist((x, y), END):.1f}", "PREVIEW: pretend robot, not real data"])
            if time.time() - last_clock >= 1:
                send("core", "time", {"time": time.strftime("%H:%M:%S")})
                last_clock = time.time()
            time.sleep(0.1)
    threading.Thread(target=loop, daemon=True).start()
    try:
        while ws_recv(c) is not None:
            pass
    finally:
        alive[0] = False

def http_server(port, handler):
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    socketserver.ThreadingTCPServer.daemon_threads = True
    socketserver.ThreadingTCPServer(("127.0.0.1", port), handler).serve_forever()

if __name__ == "__main__":
    for target, args in ((ws_server, (12649, tuner_session)), (ws_server, (8000, dash_session)),
                         (http_server, (8080, DashHttp)), (http_server, (10158, TunerHttp)),
                         (ws_server, (8002, panels_session)), (http_server, (8001, PanelsHttp))):
        threading.Thread(target=target, args=args, daemon=True).start()
    print("Pretend robot running (Ctrl+C to stop):", flush=True)
    print("  Pedro tuner page:  http://127.0.0.1:10158")
    print("  FTC Dashboard:     http://127.0.0.1:8080/dash")
    print("  Panels:            http://127.0.0.1:8001", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
