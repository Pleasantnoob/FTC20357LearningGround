# Archive

Old code kept for reference. This folder is **outside** `src/`, so none of it is built or shows up on
the Driver Station (faster builds, shorter OpMode list).

Paths mirror where each file used to live under `TeamCode/src/main/java/teamcode/`.
To bring one back: `git mv TeamCode/archive/teamcode/<path> TeamCode/src/main/java/teamcode/<path>`,
then compile and fix whatever changed since.

What's here (archived 2026-12-12, start of the robot refresh):
- `OpModes/Auto/FixedShooter/`: the fixed-shooter meet autos (shoot + park, Garden + Flowers).
- `OpModes/Auto/Solo/`, `Partials/`, `UniversalAutos.java`: older and unfinished autos.
- `Tests/`: old one-off test OpModes.
- `CustomTuning/FullTuningStation.java`: old all-in-one tuner.
- `Recycling_Can/`, `Constants/`, `PedroPaths/Solo/`: unused leftovers.
- `Subsystems/WebcamVision.java`: webcam vision (we use the Limelight).
- `pedro/procedures/`: Pedro tuners for localizers we don't have (OTOS, OctoQuad, 2/3-wheel).
