# FTC 20357 BioBuzz robot (2026-27)

Robot code for the BioBuzz season. Branch `BIOBUZZ2627` is the turret robot.

**Branch `meet-fixed-shooter`** is this meet's robot: the shooter is fixed, pointing out the front, and there's no turret. `Tuned.HAS_TURRET = false`, so the turret is never built or updated (`robot.turret` is null) and its code stays for later. The turret is still on the robot: MainDrive and the autos lock the left turret Axon at `Tuned.TURRET_LOCK_LEFT_POS` (0.85, straight forward) from init, and leave the right one limp. To aim, the whole robot turns (`Subsystems/HeadingAim.java`):
- TeleOp: hold LB and the robot turns to face our CELL using the Pinpoint heading (Pedro pose). You can still drive with the left stick. The controller rumbles once when it's locked on. LT shoots. Everything is on gamepad 1; the button list is at the top of `RobotContainer/DriveProcesses.java`.
- Autos: before each volley the robot turns in place to the aim heading with Pedro's `follower.hold()` (`SubsystemCommands.faceTarget`; the fixed-shooter autos that used it are in `TeamCode/archive/`).
- Target: our alliance's CELL on the robot's half of the field (cell positions are still `Turret.redHighX` etc.). Alliance is picked during init with X (blue) / B (red).
- `HeadingAim` KP / KD / KS / TOLERANCE_DEG are placeholders. Tune them in MainDrive holding LB (dashboard group "HeadingAim").
- TuningStation groups on this branch: "1 Flywheel", "2 Hood + gate", "3 Flower mech", "4 Axon pair" (the two Axons on Control Hub servo ports 0 and 1). Everything we write lives in `TeamCode/src/main/java/teamcode/`; `FtcRobotController/` is the stock FTC SDK, so don't edit it.

**`ROBOT.md`** is the robot facts sheet: directions, config names, field numbers, setup order, what's tuned, and the "Hard to get right" list. Read it before touching anything about directions or the field, and add to it whenever something turns out backwards.

**Robot refresh (branch `robot-refresh`, 2026-12-12):** old and unused code is in `TeamCode/archive/` (not built; see its README). Every hardware name and direction is in `RobotMap.java`; every field number is in `Utility/Field.java`. Setup is step by step on the Pedro tuner page, in the order in ROBOT.md.

## Build
Check it compiles (no robot needed):
```bash
./gradlew :TeamCode:compileDebugJavaWithJavac
```
On Windows, clone with `git config core.longpaths true` or the checkout fails.

## Git
- Work on `BIOBUZZ2627`. Commit with a short summary line, then a few plain sentences on what changed and why.
- Compile before every commit.
- Ask before pushing. Push with `git push origin BIOBUZZ2627`.

## Getting code onto the robot (ADB)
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

No internet on the robot Wi-Fi? Build first while online, then on the robot Wi-Fi run `powershell -ExecutionPolicy Bypass -File tools\install-robot.ps1` (installs the built app with ADB, no Gradle).

Useful while debugging:
- TuningStation saves a CSV of every run (flywheel, intake amps, turret, flower mech, battery, loop time) to `/sdcard/FIRST/data/`. Pull with `adb pull /sdcard/FIRST/data`, watch live with `adb logcat -s DATA`. `Utility/DataLog.java` adds the same to any OpMode.
- Live log of the robot app: `adb logcat -s RobotCore`. Crashes show up as `FATAL EXCEPTION` or `AndroidRuntime`, so grep for those.
- Pull the full log: `adb pull /sdcard/robotControllerLog.txt`
- Web pages on the robot Wi-Fi: FTC Dashboard at `192.168.43.1:8080/dash`, Pedro tuner at `192.168.43.1:10158`, Panels at `192.168.43.1:8001`, robot config / manage page at `192.168.43.1:8080`.
- If the code installed but an OpMode is missing from the list, check it isn't `@Disabled` and has `@TeleOp` / `@Autonomous`.

## Stack
- FTC SDK 12.0. Pedro Pathing 3.0.1 (core, revhub, tuning) plus Ivy commands for the autos.
- goBILDA Pinpoint odometry.
- FTC Dashboard (the slothboard fork) at `192.168.43.1:8080/dash`.
- Panels (`com.bylazar:fullpanels`) at `192.168.43.1:8001`. It runs next to FTC Dashboard; `DashboardField` sends every field drawing to both. `PanelsDraw` does nothing unless a browser has Panels open, so it costs the loop nothing in a match. The Driver Station OpMode "Enable/Disable Panels" turns Panels' servers off completely.
- Team look for Panels (Kill-A-Watt): `TeamCode/src/main/assets/web/team/`. Colors at the top of `theme.css` (from teamkillawatt.org and the logo sheet), skull `logo.svg` (top bar, tab icon, faint background mark), team layouts in `layouts.js` (KAW Drive / Tuning / Vision / Pit, in the Presets menu). The `teamPanelsPage` task in `TeamCode/build.gradle` adds them to Panels' page at build time.
- Pedro's auto-tuner is a web page at `192.168.43.1:10158`. The tuners are registered with `@Tuner` in `pedro/Tuning.java`.

## Layout
| Path | What |
|---|---|
| `RobotMap.java` | Every hardware config name and every motor direction (Pedro and TeleOp both read the drive directions from here) |
| `RobotContainer/Robot.java` | Builds every subsystem: `new Robot(hardwareMap)` |
| `RobotContainer/DriveProcesses.java` | TeleOp controls (button map at the top of the file) |
| `RobotContainer/SubsystemCommands.java` | Ivy commands the autos use |
| `Subsystems/` | Drivetrain, Intake, Shooter, Turret, Vision |
| `Subsystems/Microsystems/` | TurretGate, MatchLoader (flower ramp), TurretHood |
| `ComplexMath/ShotRegression.java` | Distance → flywheel RPM + hood (coefficients from Desmos) |
| `ComplexMath/Storage/PoseStorage.java` | Static pose and alliance handed from auto to TeleOp |
| `Utility/Field.java` | Every field element's position, with its source |
| `Utility/LoopStats.java` | Loop timing and the "send telemetry every 50 ms" throttle |
| `Utility/DashboardField.java` | Field drawing for FTC Dashboard (also hands it to `PanelsDraw`) |
| `Utility/PanelsDraw.java` | Field drawing for Panels (robot = our CAD render from `assets/team/robot/`, made by `tools/robot-sprites/make_sprites.py`), scaled from our 141.5 in field onto Panels' 144 in BioBuzz picture. `PanelsDraw.ENABLED = false` turns Panels drawing off |
| `OpModes/TeleOp/MainDrive.java` | Match TeleOp |
| `OpModes/Auto/Park/` | Short Pedro park autos (red + blue, by flowers / by gardens). `PathParkAuto` holds the red poses; blue rotates them 180°. `TimedParkAuto` (in `OpModes/Auto/`) is the no-path timed version |
| `OpModes/Auto/` (rest) | `EMERGENCY/` backup autos, `Solo/Meet3_1Tip_Blue_Garden_Solo_Auto`, `TimedParkAuto` |
| `CustomTuning/ShooterTuner.java` | Shooter-only tuner: dashboard group "0 Shooter tuner" (kS/kV/kP, target rpm, gate/hood), A = flywheel on/off, RT = feed. Shows each shot's rpm dip and recovery time |
| `CustomTuning/TuningStation.java` | Simple dashboard tuner. Three dashboard groups: "1 Flywheel" (PID or raw power), "2 Hood + gate", "3 Flower mech". Intake runs full power on gamepad 1 |
| `pedro/Constants.java` | Drive, Pinpoint and Foresight config (tuned on this robot 2026-12-12) |
| `pedro/Tuning.java`, `pedro/procedures/` | What shows on the Pedro tuner page. Ours are the four setup steps (Odometry, Intake, Turret, Limelight), built on `SetupProcedure` |
| `Tests/LimelightTest.java` | Limelight check |
| `TeamCode/archive/` | Old code, not built (fixed-shooter autos, old tests, old tuners) |
| `tools/preview/` | Pretend robot for the laptop: the real tuner page, FTC Dashboard and Panels with scripted setup steps (`python tools/preview/preview.py`). Update its script when a setup step changes |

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
`TURRET`, `HOOD`, `GATE`, `MATCH_LOADER`, `FLYWHEEL`, `INTAKE_FULL_STOP` are all `false` until the real values are in the code. While one is false, MainDrive and the autos leave that mechanism off: its servos stay limp, the flywheel gets 0 power. TuningStation ignores them and has its own on/off switches (everything starts off there too; the turret and flower mech have a `MODE` with LEFT_ONLY / RIGHT_ONLY so one servo can be tuned while the other is limp). Only flip a switch after the user gives the tuned values.

## How the main pieces work
- **Turret:** jumps straight to the target, leads the target by `latencySec`, and aims from the pivot point. There's no aim dead zone. `isOnTarget()` gates shooting.
- **Shoot on the move:** aims at a "virtual goal" shifted by robot velocity × (feed time + flight time). Toggle with `Turret.SHOOT_ON_THE_MOVE` or gamepad 2 right bumper. `FEED_TIME_SEC` and `TOF_A`/`TOF_B` are placeholders.
- **Shooter:** feedforward (kS + kV·rpm, scaled by battery voltage) plus a P term. The gate opens only when RPM and turret are both ready, then stays open for the volley.
- **Intake full stop:** with the gate closed, 4 balls jam the rollers and the motor current jumps. `Intake.update()` reads the current while collecting; over `*_STALL_AMPS` for `STALL_MS` = full, and `collect()` stays off until `feed()` (gate open, shooting) or `eject()`. Use `feed()`, not `collect()`, when the gate is open. Current reads aren't in the bulk read, so they only happen while collecting.
- **Targets:** by default the turret picks our alliance's cell on the robot's half of the field (y = 70.75 split). With `Vision.AIM_AT_UP_CELL` on, MainDrive runs the Limelight and aims at our cell that's up instead (a cell whose tags the Limelight can see counts as up), falling back to the field-side rule while it doesn't know. Off until checked with the Limelight Test OpMode. `Vision.FAR_CELL_IS_HIGH_Y` is a placeholder.

## Axon servo setup (turret)
Set with the Axon programmer (MAX MK2 needs the Programmer MK2 + Axon Software MK2; the old programmer doesn't work with MK2):
- Loss-of-signal behavior ("Lose PPM protection" / "Loose PWM Protection") = **Release**. The code turns a servo's signal off to make it limp (TuningStation one-servo modes, Tuned switches). On Hold or Neutral the "off" servo keeps pushing and the pair fights.
- Range / left-right limits = full travel, then measure `Turret.servoRangeDeg` in TuningStation. PWM range in code is 500-2500 us (matches the MAX MK2 spec).
- Power limit: about 66% when powered from hub servo ports (4.8 V), about 85% on a REV Servo Power Module (6 V). Two MAX servos can each stall at 3.6-4 A, more than the hub servo rail supplies.
- Sensitivity (dead band) as fine as it goes without the servo humming or twitching while holding still.
- Both servos same direction (no inversion); left/right matching is done in code (`reverseRight`, `rightOffsetPos`).
- Leave damping and overload protection at default.
- Programmer power: USB-C 5 V or XT60 up to 9 V. Never the 12 V robot battery (the programmer alarms and shuts off above 9 V).

Analog feedback (MAX MK2 4th wire): config it as an Analog Input named `turretEncoder`. Axon hasn't published the voltage range, so check it with a multimeter stays at or under 3.3 V before plugging into the hub. Calibrate from (FullTuningStation is archived; bring it back or add a turret step to the tuner page) the "turret encoder V" graph: volts at center -> `encoderVoltsAtCenter`, change over a known angle -> `encoderServoDegPerVolt`.

## Field coordinates
Use the Pedro visualizer's frame (visualizer.pedropathing.com). Its BioBuzz field is **141.5 in** wall to wall (not 144), so the center is (70.75, 70.75). (0, 0) is the corner by the RED garden. `Utility/Field.java` holds these numbers; use it instead of typing 144 or 72.

In this frame the RED HIVE is the low-x one (x ≈ 58) and the blue HIVE the high-x one (x ≈ 83.5). Every auto, the reset poses and the turret targets use this frame. (The older autos were drawn with red on the high-x side; they were rotated into this frame on 2026-11-20.)

To make the other alliance's version of an auto, rotate it 180° about the center: x → 141.5 − x, y → 141.5 − y, heading + 180°. Don't mirror across one axis (that includes the visualizer's own mirror option, which was made for DECODE): the BioBuzz field isn't mirror-symmetric, and a mirror flips the robot left-right. `GardenFlowersAuto` rotates in code: one set of red poses, and the blue subclass rotates them.

`PedroPaths/` has the visualizer files (`.pp.json`) for the autos, red and blue. Load them with File → Open in the visualizer.

## Game facts that matter for code (manual TU09: https://ftc-resources.firstinspires.org/ftc/game/manual)
- Each alliance has a HIVE in the field center: a see-saw with 2 CELLS, and exactly one CELL faces up. Launching into the up CELL tips it, and then the other one is up. Only the up CELL scores.
- AprilTags (36h11, 3.25 in) come in clusters of 4, stuck on the BOTTOM of each CELL facing DOWN. IDs:
  - 30–33: red, far from the audience
  - 34–37: red, audience side
  - 38–41: blue, audience side
  - 42–45: blue, far from the audience
- `AprilTagGameDatabase.getBioBuzzTagLibrary()` has these clusters but no field positions.

## Values still to measure or tune
- Flywheel kS/kV/kP (TuningStation).
- Gate and hood positions (placeholders). Match loader is tuned.
- The ShotRegression Desmos coefficients.
- Shoot-on-the-move feed time and flight time.
- Limelight: AprilTag 36h11 pipeline (tag size 82.55 mm) in slot `Vision.PIPELINE`, then `FAR_CELL_IS_HIGH_Y` and whether "visible = up" holds on the field.
- The reset poses in MainDrive.

## Conventions
- Tunable values are `public static` in `@Config` classes so they show up in FTC Dashboard. Add `@Configurable` next to `@Config` so they also show in Panels. Dashboard edits are lost on restart, so copy final numbers into the code.
- Comments: short and plain. Say what a thing does and why, and mark placeholders clearly.
- Check that it compiles before committing.
- Ask before pushing.
- Keep this file and code comments free of other teams' names and private info (emails, passwords, keys).
