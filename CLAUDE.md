# FTC 20357 BioBuzz robot (2026-27)

Robot code for the BioBuzz season. Everything we write lives in `TeamCode/src/main/java/teamcode/`; `FtcRobotController/` is the stock FTC SDK, so don't edit it.

**`ROBOT.md`** is the robot facts sheet: directions, config names, field numbers, setup order, what's tuned, and the "Hard to get right" list. Read it before touching anything about directions or the field, and add to it whenever something turns out backwards.

**Someone at the robot wants to set it up, tune it, or says "read the results"?** Follow `.claude/skills/robot-setup/SKILL.md`. They may not code: you do the laptop part, they press Start.

**The robot now:** the shooter is fixed, pointing out the front. `Tuned.HAS_TURRET = false`, so the turret is never built or updated (`robot.turret` is null) and its code stays for later. The turret is still on the robot: from START the left turret Axon holds `Tuned.TURRET_LOCK_LEFT_POS` (straight forward) and the right one is limp. To aim, the whole robot turns (`Subsystems/HeadingAim.java`):
- TeleOp: hold LB and the robot turns to face our CELL. The left stick still drives. Rumbles once when locked on. LT spins up and feeds by itself. Buttons are listed at the top of `RobotContainer/DriveProcesses.java`. Alliance is picked during INIT with X (blue) / B (red).
- Target: our alliance's CELL on the robot's half of the field.
- `HeadingAim` KP / KD / KS / TOLERANCE_DEG are placeholders. Tune them in MainDrive holding LB (dashboard group "HeadingAim").

## Build
Check it compiles (no robot needed):
```bash
./gradlew :TeamCode:compileDebugJavaWithJavac
```
On Windows, clone with `git config core.longpaths true` or the checkout fails.

## Git
- Work on `robot-refresh` and push it with `git push origin robot-refresh` after each change. Never merge without being asked.
- Commit with a short summary line, then a few plain sentences on what changed and why.
- Compile before every commit. After a change to an auto, TeleOp or the shooter, also run `python tools/sim/sim.py`, `--teleop` and `--all`. After a change to setup steps 1 or 2, `--setup`.
- Old OpModes are deleted, not archived. Git history has them (last commit with all of them: `c3ef783`).

## Getting code onto the robot (ADB)
`tools\robot.ps1 update` builds and installs; `check`, `open`, `results`, `install` and `fresh` are explained at the top of that file. By hand:

ADB (Android Debug Bridge) is how the laptop talks to the Control Hub. It comes with Android Studio, in `<Android SDK>/platform-tools/adb` (the SDK path is in `local.properties`). Add that folder to PATH or use the full path.

1. Connect the laptop to the robot's Wi-Fi (Control Hub network), or plug in USB-C.
2. Connect ADB (Wi-Fi only; USB connects by itself):
   ```bash
   adb connect 192.168.43.1:5555
   adb devices
   ```
   `adb devices` should list the hub. If it says "offline" or "unauthorized", run `adb disconnect` and connect again.
3. Build and install. Either press Run in Android Studio with the TeamCode config, or:
   ```bash
   ./gradlew :TeamCode:installDebug
   ```
   The Robot Controller app restarts by itself after the install. If it doesn't:
   ```bash
   adb shell am force-stop com.qualcomm.ftcrobotcontroller
   adb shell monkey -p com.qualcomm.ftcrobotcontroller 1
   ```
4. Pick the OpMode on the Driver Station as usual.

No internet on the robot Wi-Fi? Build first while online, then on the robot Wi-Fi run `powershell -ExecutionPolicy Bypass -File tools\robot.ps1 install` (installs the built app with ADB, no Gradle).

Useful while debugging:
- TuningStation saves a CSV of every run (flywheel, intake amps, turret, flower mech, battery, loop time) to `/sdcard/FIRST/data/`. Pull with `adb pull /sdcard/FIRST/data`, watch live with `adb logcat -s DATA`. `Utility/DataLog.java` adds the same to any OpMode.
- Live log of the robot app: `adb logcat -s RobotCore`. Crashes show up as `FATAL EXCEPTION` or `AndroidRuntime`, so grep for those.
- Every setup page run saves its results, and the numbers as Java, to `/sdcard/FIRST/data/Setup_<name>_<date-time>.txt`. `tools\robot.ps1 results` pulls the newest of each step. `SetupProgress` reads the same files to show on the page what's done.
- Pull the full log: `adb pull /sdcard/robotControllerLog.txt`
- Web pages on the robot Wi-Fi: FTC Dashboard at `192.168.43.1:8080/dash`, Pedro tuner at `192.168.43.1:10158`, robot config / manage page at `192.168.43.1:8080`.
- If the code installed but an OpMode is missing from the list, check it isn't `@Disabled` and has `@TeleOp` / `@Autonomous`.

## Stack
- FTC SDK 12.0. Pedro Pathing 3.0.1 (core, revhub, tuning) plus Ivy commands for the autos.
- goBILDA Pinpoint odometry.
- FTC Dashboard (the slothboard fork) at `192.168.43.1:8080/dash`.
- Setup page (`192.168.43.1:10158`) is our own single file, `TeamCode/src/main/assets/pedro/index.html`; it replaces the page in Pedro's tuning library because app assets win. Plain look on purpose: no team logo, colors, pictures or animations, and no code to copy. Live numbers go through FTC Dashboard's socket; `pedro/Live.java` explains the names. We use FTC Dashboard only (Panels was removed 2026-12-23).
- Pedro's auto-tuner is a web page at `192.168.43.1:10158`. The tuners are registered with `@Tuner` in `pedro/Tuning.java`.

## Layout
| Path | What |
|---|---|
| `RobotMap.java` | Every hardware config name and every motor direction (Pedro and TeleOp both read the drive directions from here) |
| `RobotContainer/Robot.java` | Builds every subsystem: `new Robot(hardwareMap)` |
| `RobotContainer/DriveProcesses.java` | TeleOp controls (button map at the top of the file) |
| `Subsystems/` | Drivetrain, Intake, Shooter, Turret, Vision |
| `Subsystems/Microsystems/` | TurretGate, MatchLoader (flower ramp), TurretHood |
| `ComplexMath/ShotRegression.java` | Distance → flywheel RPM + hood (coefficients from Desmos) |
| `ComplexMath/Storage/PoseStorage.java` | Static pose and alliance handed from auto to TeleOp |
| `Utility/Field.java` | Every field element's position, with its source |
| `Utility/ShotCounter.java` | Counts pollen from how the flywheel slows down |
| `Utility/PinpointGuard.java` | Sits between the Pinpoint and Pedro and hides failed (0, 0, 0) reads |
| `Utility/LoopStats.java` | Loop timing and the "send telemetry every 50 ms" throttle |
| `Utility/DashboardField.java` | Field drawing for FTC Dashboard |
| `pedro/procedures/` + `pedro/Tuning.java` | The setup page's steps, one file per part of the robot. Text = brief, more (the i button). `report()` = a line on the results page, `keep()` = numbers for the saved file, `note()` = measurements for the saved file only. Tags after the name: "drives" (page won't run it over the cable; also call `countdown()` and use `CrashGuard`), "optional". The robot should do the moving, not people |
| `pedro/CrashGuard.java`, `CrashDetector.java` | Stops a setup step when the robot hits something or can't move. Not used in matches |
| `pedro/SetupProgress.java` | Which setup steps are done, for the page |
| `Utility/Parts.java` | Stand-ins for a missing motor or servo (not the drive), so a dead Expansion Hub doesn't crash INIT |
| `Utility/CameraMount.java`, `TagMemory.java` | Works out where the camera is mounted; fixes odometry drift from a tag seen earlier |
| `Subsystems/Microsystems/Lights.java` | Two optional goBILDA lights: 4 pollen held, flywheel ready; team colors in auto |
| `OpModes/TeleOp/MainDrive.java` | Match TeleOp |
| `OpModes/Auto/Park/` | Short Pedro park autos (red + blue, by flowers / by gardens). `PathParkAuto` does the work with red poses; blue rotates them 180° |
| `OpModes/Auto/Garden/` | `RedGarden` / `BlueGarden`: preload, garden, two flowers, park. `GardenAuto` has the red poses and the routine; blue rotates them 180° |
| `OpModes/Auto/TimedParkAuto.java` | Backup park that needs no odometry |
| `CustomTuning/ShooterTuner.java` | Shooter-only tuner: dashboard group "0 Shooter tuner" (kS/kV/kP, target rpm, gate/hood), A = flywheel on/off, RT = feed. Shows each shot's rpm dip and recovery time |
| `CustomTuning/TuningStation.java` | Simple dashboard tuner. Three dashboard groups: "1 Flywheel" (PID or raw power), "2 Hood + gate", "3 Flower mech". Intake runs full power on gamepad 1 |
| `pedro/Constants.java` | Drive, Pinpoint and Foresight config (tuned on this robot 2026-12-12) |
| `pedro/Tuning.java`, `pedro/procedures/` | What shows on the Pedro tuner page. Ours are built on `SetupProcedure` |
| `Utility/MatchLog.java`, `tools/matchlog/` | Records every loop of autos and MainDrive; the laptop tool pulls the logs, lists problems and makes a replay. A new column goes in both |
| `tools/sim/` | Runs the real OpModes on this laptop. The SDK's own hub code talks to a pretend Control Hub + Expansion Hub (`src/sim/Hubs.java`) with real ports, command times and hub-speed code. Times steps, checks walls and hive frame, pulls cables out (`--all`), breaks wheels and pods for setup steps 1 and 2 (`--setup`), makes a replay page |
| `tools/camera_angle.py` | Best Limelight tilt for each mounting height (42 degrees, lens 8 to 12 in up) |
| `tools/shot_table.py` | Estimated rpm for each distance and launch angle, including the transfer's push |
| `tools/preview/` | Pretend robot for the laptop: the real setup page with pretend live numbers (`python tools/preview/preview.py`, add `--crash` for a crash stop, `--wheel` for a wrong wheel; `/?usb` shows the over-the-cable version). Update its script when a setup step changes |

## Hardware config names (must match the Driver Station config)
| Device | Name |
|---|---|
| Drive motors | `lf_motor`, `lb_motor`, `rf_motor`, `rb_motor` (500 rpm, belted) |
| Intake / transfer | `intake_motor`, `transfer_motor` (1620 rpm) |
| Flywheel | `shooter_motor` (6000 rpm, 28 CPR) |
| Turret | `left_turret_servo`, `right_turret_servo` |
| Gate / hood | `gate_servo`, `hood_servo` |
| Match loader (flower ramp, 2 torque servos) | `left_matchLoader_servo`, `right_matchLoader_servo` |
| Odometry / camera | `pinpoint`, `limelight` (Limelight 3A, USB) |

The turret is two Axon MAX servos, 1:1. Both servo gears drive one center gear, so both servos spin the same way and `reverseRight = false`. Setting it to `true` makes them fight. Travel is ±175°. The turret pivot is 15.021 mm forward of the robot center (from CAD).

## Tuned switches (`RobotContainer/Tuned.java`)
`MATCH_LOADER` and `FLYWHEEL` are on; `TURRET`, `HOOD`, `GATE` and `INTAKE_FULL_STOP` are `false` until the real values are in the code. While one is false, MainDrive and the autos leave that mechanism off: its servos stay limp. TuningStation ignores them and has its own on/off switches. Only flip a switch after the user gives the tuned values.

## How the main pieces work
- **Turret:** jumps straight to the target, leads the target by `latencySec`, and aims from the pivot point. There's no aim dead zone. `isOnTarget()` gates shooting.
- **Shoot on the move:** aims at a "virtual goal" shifted by robot velocity × (feed time + flight time). Toggle with `Turret.SHOOT_ON_THE_MOVE` or gamepad 2 right bumper. `FEED_TIME_SEC` and `TOF_A`/`TOF_B` are placeholders.
- **Shooter:** feedforward (kS + kV·rpm, scaled by battery voltage) plus a P term. While feeding (`setFeeding(true)`) and under target it adds `BOOST` power so 4 in a row lose less speed. If the encoder reads nothing it runs on feedforward alone. The turret and shoot-on-the-move parts above only apply once `HAS_TURRET` is true.
- **Intake full stop:** with the gate closed, 4 balls jam the rollers and the motor current jumps. `Intake.update()` reads the current while collecting; over `*_STALL_AMPS` for `STALL_MS` = full, and `collect()` stays off until `feed()` (gate open, shooting) or `eject()`. Use `feed()`, not `collect()`, when the gate is open. Current reads aren't in the bulk read, so they only happen while collecting.
- **Targets:** by default the turret picks our alliance's cell on the robot's half of the field (y = 70.75 split). With `Vision.AIM_AT_UP_CELL` on, MainDrive runs the Limelight and aims at our cell that's up instead (told apart by how high its tags are), falling back to the field-side rule while it doesn't know. Off until checked on setup page 6.

## Axon servo setup (turret)
Settings and steps are in `AXON.md`. Analog feedback (4th wire) would be an Analog Input named `turretEncoder`; check with a multimeter that it stays at or under 3.3 V before plugging it into the hub.

## Field coordinates
Use the Pedro visualizer's frame (visualizer.pedropathing.com). Its BioBuzz field is **141.5 in** wall to wall (not 144), so the center is (70.75, 70.75). (0, 0) is the corner by the RED garden. `Utility/Field.java` holds these numbers; use it instead of typing 144 or 72.

In this frame the RED HIVE is the low-x one (x ≈ 58) and the blue HIVE the high-x one (x ≈ 83.5). Every auto, the reset poses and the turret targets use this frame. (The older autos were drawn with red on the high-x side; they were rotated into this frame on 2026-11-20.)

To make the other alliance's version of an auto, rotate it 180° about the center: x → 141.5 − x, y → 141.5 − y, heading + 180°. Don't mirror across one axis (that includes the visualizer's own mirror option, which was made for DECODE): the BioBuzz field isn't mirror-symmetric, and a mirror flips the robot left-right. `GardenAuto` and `PathParkAuto` rotate in code: one set of red poses, and the blue subclass rotates them.

`PedroPaths/` has the visualizer files (`.pp.json`) for the autos. Load them with File → Open. The robot settings are inside each file. For a new file use: forward 75.2, strafe 59.3 in/s, turn 3.14 rad/s, acceleration and deceleration 55, length 19.1, width 14, drivetrain offset X −2.55 (odometry center is 12.1 in from the front, 7 from the back). With those the garden auto is 20.3 s there and 19.9 s in `tools/sim`.

## Game facts that matter for code (manual TU09: https://ftc-resources.firstinspires.org/ftc/game/manual)
- Each alliance has a HIVE in the field center: a see-saw with 2 CELLS, and exactly one CELL faces up. Launching into the up CELL tips it, and then the other one is up. Only the up CELL scores.
- AprilTags (36h11, 3.25 in) come in clusters of 4, stuck on the BOTTOM of each CELL facing DOWN. IDs:
  - 30–33: red, far from the audience
  - 34–37: red, audience side
  - 38–41: blue, audience side
  - 42–45: blue, far from the audience
- `AprilTagGameDatabase.getBioBuzzTagLibrary()` has these clusters but no field positions.

## Values still to measure or tune
- Flywheel `BOOST` and kP (setup page 4, "Shoot 4"), launch angle and exit height (`tools/shot_table.py`).
- Garden auto: flower pickup, shooting spots, how many pollen tip the hive.
- Gate and hood positions (placeholders). Match loader is tuned.
- The ShotRegression Desmos coefficients.
- Shoot-on-the-move feed time and flight time.
- Limelight: AprilTag 36h11 pipeline (tag size 82.55 mm) in slot `Vision.PIPELINE`, camera mount from setup page 6, then its "Can it tell which cells are up" test on a real hive.
- The reset poses in MainDrive.

## Conventions
- Tunable values are `public static` in `@Config` classes so they show up in FTC Dashboard. Dashboard edits are lost on restart, so copy final numbers into the code.
- Comments: short and plain. Say what a thing does and why, and mark placeholders clearly.
- Keep this file and code comments free of other teams' names and private info (emails, passwords, keys).
