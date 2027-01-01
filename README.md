# FTC 20357 robot code, BIOBUZZ (2026-27)

The current robot is on the branch `robot-refresh`. Last season is on `master`.

## Setting up the robot

No coding needed. Plug the laptop into the Control Hub, open this folder in Claude Code and type: **set up the robot**

| Read this | For |
|---|---|
| [ROBOT.md](ROBOT.md) | Directions, wiring names, field numbers, setup order, what's tuned, what's easy to get wrong |
| [AXON.md](AXON.md) | Turret servo settings |
| [CLAUDE.md](CLAUDE.md) | How the code is laid out, how to build and install it |

Our code is in `TeamCode/src/main/java/teamcode/`. `FtcRobotController/` is the FTC SDK 12.0; don't edit it.

## Match OpModes

| Name | What it does |
|---|---|
| MainDrive | TeleOp. Buttons are listed at the top of `RobotContainer/DriveProcesses.java` |
| Red Garden, Blue Garden | Shoot the preload, then the garden and two flowers, then park. Dpad in INIT picks how many volleys |
| Red / Blue Park by Flowers, by Gardens | One short path to the parking spot |
| Timed Park | Backup park that needs no odometry |

## Build and install

```
powershell -ExecutionPolicy Bypass -File tools\robot.ps1 update
```

On Windows run `git config core.longpaths true` before cloning.

## Match logs

Autos and MainDrive record every loop. Connect to the robot after a match and run:

    python tools/matchlog/matchlog.py

It copies new logs into `matches/` (not on GitHub), prints what to look at, and opens a replay of the field.

Turn it off: `MatchLog.ON` in FTC Dashboard, `ON = false` in `Utility/MatchLog.java`, or Back during INIT.

## Without the robot

| Command | What it does |
|---|---|
| `python tools/sim/sim.py` | Runs the real autos on a pretend robot, times every step, shows a replay |
| `python tools/sim/sim.py --teleop` | Mashes TeleOp's buttons, with and without broken sensors |
| `python tools/sim/sim.py --all` | Starts and stops every OpMode, then pulls cables out mid-run |
| `python tools/sim/sim.py --setup` | Breaks wheels and odometry pods, checks that setup names the right one |
| `python tools/camera_angle.py` | Best Limelight tilt for each mounting height |
| `python tools/shot_table.py` | Estimated flywheel rpm for each distance and launch angle |
| `python tools/preview/preview.py` | The setup page with pretend numbers |

`PedroPaths/` opens in [visualizer.pedropathing.com](https://visualizer.pedropathing.com) (File, Open). The robot size, speed and acceleration are already in each file.
