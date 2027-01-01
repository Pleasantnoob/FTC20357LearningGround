# Robot facts sheet

One page for everything about this robot that code depends on: directions, wiring names, the field,
setup order, what's tuned, and the things that are easy to get wrong. **Keep it current**: when
something is checked on the robot, write the date next to it.

Code homes: hardware names and directions in `TeamCode/.../RobotMap.java`, field numbers in
`Utility/Field.java`, Pedro / odometry numbers in `pedro/Constants.java`.

---

## Directions

| What | Convention |
|---|---|
| Robot **forward** | the intake side. Robot frame +x |
| Robot **left** | the robot's own left, as if you sat on it facing forward. Robot frame +y |
| **Heading** | counterclockwise seen from above is +. 0 = facing field +x |
| **Field frame** | Pedro visualizer frame. Stand where the **audience** is: they're along the bottom wall. (0, 0) = bottom-left corner = tile A1 = **red garden**. +x = right, toward the blue alliance wall. +y = away from the audience |
| Red drivers | stand outside the left wall (x = 0), look toward +x. Red robots start at heading **0** |
| Blue drivers | stand outside the right wall, look toward −x. Blue robots start at heading **180** |
| Other alliance's pose | rotate 180° about the center: x → 141.5 − x, y → 141.5 − y, heading + 180. **Never mirror** |
| Gamepad sticks | stick UP gives a **negative** `left_stick_y`. Stick right = + x |
| `Drivetrain.updateDriveMotorPowers(vertical, turn, strafe)` | vertical **negative** = forward, turn **+** = clockwise, strafe **+** = right |
| Drive motors | +power on each = that wheel rolls the robot forward (directions in RobotMap) |
| Intake / transfer | +power = balls go in / up toward the shooter |
| Shooter | +power = shoots out. Its encoder reads backwards (`Shooter.ENCODER_REVERSED`). Shoots from UNDER the wheel since 2026-12-18, so `SHOOTER_DIR` = FORWARD (was REVERSE) |
| Turret | two Axons on one gear, both turn the same way. Never reverse one (they fight) |

## Hardware config names (must match the Driver Station config)

| Device | Name | Port / bus |
|---|---|---|
| Drive | `lf_motor`, `lb_motor`, `rf_motor`, `rb_motor` | Control Hub motors |
| Intake / transfer | `intake_motor`, `transfer_motor` | |
| Flywheel | `shooter_motor` | |
| Turret | `left_turret_servo`, `right_turret_servo` (+ optional analog `turretEncoder`) | Control Hub servo 0 / 1 |
| Hood / gate | `hood_servo`, `gate_servo` | |
| Flower ramp | `left_matchLoader_servo`, `right_matchLoader_servo` | |
| Odometry | `pinpoint` (goBILDA Pinpoint) | I2C |
| Camera | `limelight` (Limelight 3A) | USB. **Not in the hub's config yet** (2026-12-23) |
| Lights (goBILDA RGB indicators, optional) | `full_light` = holding 4 pollen, `ready_light` = flywheel at speed | any servo port, added as a plain **Servo**. Not on the robot yet; the code runs without them |

Fill in the port column as things get wired. The names live in `RobotMap.java`.

## Field (all in `Utility/Field.java`, sources marked there)

- Field 141.5 in wall to wall (6 × 6 tiles, one tile 23.58 in). Center (70.75, 70.75).
- HIVES: red pivot x 58.0, blue x 83.5. Each see-saw runs along y. CELL centers y 86.19 (far from the audience) and 55.31 (audience side). Pivot 43.95 in up, up-cell opening 53.5 to 65.6 in up.
- Match start: the red HIVE's audience-side (low-y) cell is up, the blue HIVE's far-side (high-y) cell is up.
- AprilTags are under each cell, facing down: 30–33 red far, 34–37 red audience, 38–41 blue audience, 42–45 blue far.
- Gardens: red along the audience wall at x 0–23, blue along the far wall at x 118.5–141.5.
- Loading zones (11 in deep): red on the red wall at y 94.3–117.9, blue on the blue wall at y 23.6–47.2.
- Flowers, one per wall, centered on tile seams: red wall y 47.2, blue wall y 94.3, audience wall x 94.3, far wall x 47.2.

## Setup order (do them in order; each needs the ones before it)

Everything is on the **setup page**, `192.168.43.1:10158`: phone or laptop on the robot's Wi-Fi, press the big button, go top to bottom. No Driver Hub or controller needed. The robot does the moving; people press Start and stand back. Each step uses its new numbers right away and saves them on the robot for the code. What's done shows on every phone and laptop. Over the USB cable (`tools\robot.ps1 open`) everything works except steps that drive. Steps 7 and 8 refuse to run until 1 and 2 are good. STOP or the space bar stops any step. FTC Dashboard is `192.168.43.1:8080/dash`. To try it without the robot: `python tools/preview/preview.py`.

| # | Step | Where | Status |
|---|---|---|---|
| 0 | Config names match the table above | Driver Station or `192.168.43.1:8080` | |
| 1 | Drive motors: drives 1 ft each way and turns, compares odometry, gyro and wheel amps, names the bad wheel. Only if something is off: each wheel with the robot on a box | Setup page 1 | rewritten 2026-12-31, not run on the robot |
| 2 | Odometry: drives, spins 3 times, fixes pod directions and offsets itself and checks again | Setup page 2 | rewritten 2026-12-31, not run on the robot |
| 3 | Intake + transfer: directions, stall current, stops at 4 | Setup page 3 | |
| 4 | Flywheel: direction, kS / kV, holds speed, then "Shoot 4" (every volley is saved to `/sdcard/FIRST/data/volleys.csv`) | Setup page 4 (or ShooterTuner with a controller) | kS / kV done 2026-12-18. Shoot 4 is new, not run |
| 5 | Turret: gear off, both servos hold 175, gear on facing forward, sweep. The rest by hand. Program the Axons first: [AXON.md](AXON.md) | Setup page 5 | |
| 6 | Camera: where it's mounted (it nudges itself around in front of a tipped-up cell), drift test, which cells are up | Setup page 6 | |
| 7 | Path following (Pedro speed / braking). **Changes with weight**, so last | Setup page 7 | redo when weight is close to final |
| 8 | Test drive | Setup page 8 | |

Odometry (step 2) depends only on where the pods are mounted, not on weight. Redo it only if a pod is moved.

## Tuned values

| What | Where | Status |
|---|---|---|
| Pod directions / offsets | `pedro/Constants.java` | X FORWARD, **Y FORWARD since 2026-12-27** (both pods then matched the sticks 99%+ of the time over two drives), offsets −0.889 / −5.185 (2026-12-12). Y was REVERSED and passed on 2026-12-22, then read backwards in the 2026-12-27 drives, so the pod got flipped in between. **X offset is probably off by about 1.6 in now:** fast spins draw a 1.7 in radius circle. Redo setup step 2 after the 2026-12-27 reassembly |
| Foresight | `pedro/Constants.java` | old robot weight (2026-12-12) |
| Flywheel kS / kV / kP | `Subsystems/Shooter.java` | kS / kV for the under shooter 2026-12-18 (0.106 / 0.000169, auto-fit); kP and `BOOST` (0.40, from simulation) need real shots |
| Shot speed | `DriveProcesses.DEFAULT_RPM`, `GardenAuto.SHOT_RPM` | 3350, a guess. `tools/shot_table.py` agrees for about 68 to 72 degrees, but launch angle, exit height and wheel grip aren't measured |
| Match loader | `MatchLoader.java` | left 0.58 / 0.82, right 0.05 / 0.30 (stowed / deployed) |
| Turret center / range | `Subsystems/Turret.java`, `Tuned.TURRET_LOCK_LEFT_POS` | not tuned. Forward sits at 0.85 until the gear is moved so forward = 0.5 |
| Hood / gate | `TurretHood.java`, `TurretGate.java` | not tuned |

---

## Hard to get right

Things that went wrong before or are easy to get backwards, for people and for the AI helping. Before
trusting one of these, **check it on the robot** with the step listed.

1. **Strafe (Y) pod direction and its offset sign go together.** A spin test can't tell "pod in front,
   FORWARD" from "pod behind, REVERSED". On 2026-12-12 Pedro's Pinpoint Tuner said FORWARD, then
   TeleOp looked mirrored left/right and it was switched to REVERSED with the offset sign flipped.
   The drivers said that looked better, but it was never confirmed with a measured push.
   REVERSED until 2026-12-27, when the pod itself had been turned around: strafes read backwards and spins showed
   twice the offset. Then only the direction changes, the offset stays. Setup step 2 works out which case it is.
   *Check:* setup page 2, "Sideways".
2. **"Left" means the robot's left**, not the driver's. A blue driver faces the other way, so their left is the field's right.
3. **Field-centric depends on alliance:** red drivers look along +x (heading 0), blue along −x (180). It's in `Drivetrain.RED/BLUE_DRIVER_HEADING_DEG`. If the robot was turned or carried after START (or started facing another way), stick forward drives sideways and it looks like wrong motor powers (2026-12-27: 92 deg off on the stand, motors were fine). The Driver Station's "sticks", "robot goes" and "robot thinks it's facing" show it. *Fix:* face it straight away from you and press Back (also resets position to the corner), or Y for robot-centric.
4. **The dashboard field picture can be drawn rotated.** It doesn't mean the pose is wrong. `DashboardField.VIEW` = DRIVER turns the picture to match each alliance's view; PEDRO shows the visualizer frame.
5. **Other alliance = rotate 180°, never mirror.** The BioBuzz field only has rotational symmetry, so a mirror swaps the robot's left and right. That includes the visualizer's mirror button.
6. **Sign flips in the drive math:** stick up is negative, drive +turn is clockwise, but heading + is counterclockwise. The aim and heading-hold code negate on purpose; read the comment before changing a sign.
7. **Don't use the Pedro visualizer's hive / cell positions.** They didn't match the manual. Use `Utility/Field.java`.
8. **Where to aim in the tipped-up cell is worked out, not measured.** From the manual's sizes the middle of the opening is 15.8 in out from the pivot and 59.5 in up, within half an inch of the cell centers we aim at. *Check:* on a real field, or in the official CAD.
9. **Field is 141.5 in, not 144.** The manual says about 144; the visualizer and real fields are about 141.5 inside the walls.
10. **Pinpoint dropouts.** Two kinds. A power blip restarts it and it reads 0, 0, 0, which on blue flips the aim. A bad cable is sneakier: the SDK repeats the last position, so it looks fine but is frozen, and until 2026-12-23 an auto would have kept driving (found in simulation). Only the status (`FAULT_BAD_READ`) shows it. `PinpointGuard` sits between the Pinpoint and Pedro and covers short ones (one bad read used to end a path early). If it stays dead 0.3 s, autos stop driving and TeleOp goes robot-centric with no aim. The real fix is the cable (log: `I2C_TIMEOUT_SDA_STUCK`) and power wiring.
11. **The Pinpoint recalibrates its gyro at INIT.** Keep the robot still while INIT runs, or the heading drifts.
12. **Pedro (Ivy) starts a path the moment it's scheduled.** If the INIT loop calls `follower.update()`, the robot drives before START. Schedule paths after START. Also `holdEnd` makes a path hold its end point forever; set it false to stop there.
13. **Nothing moves before START.** Servos included (the turret lock happens in `robot.start()`).
14. **Turret servos: same direction, Axon loss-of-signal = Release.** Reversing one, or Hold, makes them fight.
15. **Shooter encoder reads backwards** (`Shooter.ENCODER_REVERSED = true`). When the shooter was rebuilt to shoot from under the wheel (2026-12-18), `SHOOTER_DIR` flipped to FORWARD; setDirection flips the encoder with it, so this stays true. *Check:* ShooterTuner with RAW_POWER 0.3: wheel spins the shooting way and rpm reads positive.

16. **Turret + degrees = counterclockwise (left).** Whether "servo position up" turns it left or right depends on how the servos are mounted; `Turret.invertDirection` fixes it. *Check:* setup page 5, "Sweep": it should go left first.
17. **The camera sees DOWN cells too.** Tipped 30 degrees, both cells' tags lean toward whoever stands in front of the UP one. Up close the DOWN cell's tags (34.7 in up) are in view behind the UP cell's (50.5 in up), so `Vision` tells them apart by height, not by what it can see. Heights are worked out from the manual and SDK, not measured. *Check:* setup page 6, "Can it tell which cells are up", on a real hive.
18. **Far-from-audience cells are the high-y ones** (`Vision.FAR_CELL_IS_HIGH_Y = true`). This follows from our frame (audience along y = 0) and the manual's tag list, so it isn't a guess anymore.
19. **The turret's forward isn't the middle of its range yet.** It sits at 0.85 (about 297 of 350 degrees), so it can turn a lot one way and barely the other. The fix is mechanical: servos to 0.5, gear back on facing forward. Then set `Tuned.TURRET_LOCK_LEFT_POS` to 0.5 (setup page 5 holds 175 for you). *Check:* the slow sweep reaches the same angle both ways.
20. **Only one Limelight relay.** FTC Dashboard forwards the Limelight's ports (5800/5801/5805/5807). A second one in the app crash-loops the hub whenever the Limelight is plugged in (Control Hub light blinks blue, log says `BindException: Address already in use`). Panels had one; Panels was removed 2026-12-23. *Check:* if a new dashboard library goes in, boot with the Limelight plugged in.
21. **Nothing but real libraries in the hub's OnBot External Libraries** (`/sdcard/FIRST/ExternalLibraries`). Sloth tries to load every jar there, and a 2023 `gradle_wrapper.jar` crashed the app at the first OpMode init (`ClassNotFoundException: gradle_wrapper.jar`). It was moved to `/sdcard/FIRST/old_ExternalLibraries` on 2026-12-18.

22. **A spin that counts turns with the Pinpoint never ends if the Pinpoint is dead.** The Odometry setup spin now has a Stop button, gives up if the heading stops changing for 1 s, and has a time limit. Pushes that read under 3 in say "pod not reading" instead of "flip the direction". Do the same in any new step that drives until a sensor says stop.

23. **Pressing Stop makes the last Pinpoint read come back as 0, 0, 0.** Until 2026-12-22 every hand push on the tuner page was thrown away: Odometry setup said "0.0 in", and Pedro's Pinpoint Tuner always answered FORWARD for both pods whatever way they turned (probably why the 2026-12-12 strafe direction came out wrong). Steps now keep the last real pose. In a new step, check `isStopRequested()` after `update()` before using the pose.

24. **Crash stop: numbers are from a simulation, not the robot.** The setup page's driving steps stop if the robot slows harder than 1.3 g, suddenly loses half its speed, or pushes without moving for 0.5 s (`CrashGuard`, "Crash stop" in FTC Dashboard). Normal hard braking peaks around 1.1 g in the simulation, so it's close. It only guards the setup page, **not matches**. *Check:* watch the "How hard it's slowing down" graph in a test drive; if it stops with nothing hit, raise `MAX_DECEL_G` a little. Still test with clear space.

25. **Camera drift fix is off** (`Vision.FIX_DRIFT = false`). It remembers where a tag was while odometry was fresh, and corrects x / y when it sees that tag again. It needs the camera mount from setup page 6 first, and a hive tag moves when the hive tips (a tag at a different height counts as a different tag). *Check:* the drift test on setup page 6 agrees within 2 in, then turn it on.

26. **The indicator lights can't make pink.** They only do rainbow colors, red to violet, plus white. Violet (0.722) is the closest. They need the servo port's full 500 to 2500 µs range (the default).

27. **The odometry center isn't the middle of the robot.** It's 12.1 in from the front (intake) and 7 in from the back. Older drawings used a 14 in robot and put the intake about 5 in into the wall. `RobotMap.FRONT_IN / BACK_IN / HALF_WIDTH_IN` and the `PedroPaths` files have the real sizes. *Check:* measure from the odometry center to each edge.

28. **The transfer's push doesn't raise the top ball speed.** Pollen can't leave faster than half the wheel's edge speed, whatever speed it goes in at. The push helps it get closer to that (worth roughly 200 rpm in `tools/shot_table.py`). *Check:* one test shot with `--fit`.

29. **The pretend robot (`tools/sim`) assumes every pickup and shot works.** It's good for timing, clearances and crashes only.

30. **Loop time is mostly hub commands, not our math.** Each one takes 2 to 4 ms. Asking for the same value twice in a loop (`getVelocity()` and then again) makes the hub send everything again, and `motor.getPower()` can also be a hub trip. Read once, keep it in a variable. *Check:* `python tools/sim/sim.py --teleop` prints hub commands per loop. The Expansion Hub's time was matched to a robot log; the Control Hub's (2.5 ms) is a guess until a match log comes off the robot.

31. **LB + LT waits for the aim (0.7 s at most, `DriveProcesses.AIM_MAX_SEC`), LT alone doesn't.** The aim gains aren't tuned on the robot, so see if it hesitates. *Check:* hold LB + LT from off angle; it should turn, then feed.

32. **Camera mount: 42 degrees up, lens 8 to 12 in off the floor, level, facing the same way as the shooter** (`tools/camera_angle.py`). Good from about 26 to 75 in from the cell opening to the lens. The auto shoots from 30 in (robot center), so keep the lens within about 4 in in front of the center at 8 in high, 8 in at 12 high. Below 38 it loses the tags up close, above 44 it loses them far away. *Check:* setup page 6 says the real tilt.

33. **Right on the stand, wrong on the floor = a wheel, not the code.** On 2026-12-27 all four wheels were right on the stand, but on the floor forward pulled left, backward swung right and strafing right swung left (gyro only), which fits a weak left front. The forward odometry pod also read nothing. *Check:* `python tools/matchlog/matchlog.py` after a floor drive: it names an odd wheel by its amps and a pod that never moved. Slipping hub, wheel off the floor, or a mecanum wheel on the wrong corner (rollers should make an X from above) all look fine on a stand. A later drive with amps: left front pulled as much as the others or more, but its push barely turned the robot. That ruled out slipping. Cause found: mecanum wheels were on the wrong way around. The forward pod read nothing until the 17:20 drive that day; it works now. Redo setup step 2 before any auto.
34. **Heading hold needs to feel how fast it's turning, not only how far.** Hard starts, reverses and stops twist this robot 5 to 20 degrees clockwise (it happens going forward and backward, so grip or weight, not a weak wheel). With `HOLD_KP` alone it reacted late and swung past, and it let go the moment the stick did. `HOLD_KD` and `HOLD_AFTER_SEC` in MainDrive fix that, picked from a model of the 2026-12-27 17:06 drive. On the robot the average twist went from 9.6 to 2.9 and 1.8 degrees (17:20 and 17:23 drives). *Check:* the simulator twists it 12 degrees; on the robot, drive hard forward and back. If it shakes, halve `HOLD_KD`.

35. **One bad wheel has a signature.** Driving straight, each mecanum wheel's sideways push and turning push are cancelled by the others. If one slips or is the wrong kind for its corner, the robot drifts AND turns: left + left = front left, right + right = front right, drifts right + turns left = back left, drifts left + turns right = back right. All four wrong drives fine but slides the wrong way. That's what setup step 1 looks for (`FloorMoves.judge`). Checked in the simulator, not on the robot yet.

36. **No Expansion Hub, no crash.** On 2026-12-26 it dropped out and MainDrive crashed at INIT 5 times. Since 2026-12-31 missing motors and servos (not the drive) are replaced by stand-ins that do nothing, and the Driver Station says NOT CONNECTED. If you see that, fix the cable: the robot drives but can't shoot.

Add to this list whenever something turns out backwards.
