package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Subsystems.Vision;
import teamcode.Utility.CameraMount;
import teamcode.Utility.Field;
import teamcode.Utility.TagMemory;

/**
 * Limelight, using the tags under a tipped-up HIVE cell. Their height is known (Utility/Field), so
 * there's nothing to measure and no tag to print.
 *   Find the camera: push the robot around in front of the cell and it works out where the camera
 *     is mounted (CameraMount has the math).
 *   Test fixing drift with the same tags.
 *   Which cells are up: checks Vision's answer against yours, for Vision.AIM_AT_UP_CELL.
 */
public class CameraSetup extends SetupProcedure {
    enum Job {
        @DisplayName("Find where the camera is mounted") MOUNT,
        @DisplayName("Test fixing drift") DRIFT,
        @DisplayName("Can it tell which cells are up") CELLS
    }

    enum Up {
        @DisplayName("Audience side") AUDIENCE,
        @DisplayName("Far side") FAR
    }

    /** From tools/camera_angle.py. */
    static final int BEST_TILT = 42;

    public CameraSetup() {
        super("6. Camera", "Finds where the Limelight is mounted, so tags can fix odometry drift.");
    }

    @Override
    protected void steps() throws InterruptedException {
        Inputs in = inputs("What do you want to do?", text("You need a hive with a cell tipped up. Start with the first one.",
                "It uses the 4 tags under the cell. Best camera mount: tilted " + BEST_TILT + " degrees up, lens 8 to 12 in off the floor, "
                        + "level, facing the same way as the shooter."));
        Inputs.Field<Job> job = in.e("Job", Job.class).withDefault(Job.MOUNT);
        awaitInputs(in);

        Connect c = runOpMode(new Connect());
        if (!c.started) abort("There's no \"limelight\" in the robot config. Plug it into the hub's USB port, scan, and save it with that name.");
        if (c.frames == 0) abort("The Limelight is in the config but sends nothing. Unplug and replug its USB cable. "
                + "If that doesn't help, check that pipeline " + Vision.PIPELINE + " is an AprilTag pipeline (docs in Vision.java).");
        report("Connection", "PASS: " + Math.round(c.frames / Connect.SECONDS) + " frames a second");

        switch (job.get()) {
            case MOUNT: mount(); break;
            case DRIFT: drift(); break;
            default: cells();
        }
    }

    private void mount() throws InterruptedException {
        List<CameraMount.Look> looks = runOpMode(new Collect());
        if (CameraMount.coverage(looks) < 0.6) {
            abort("Not enough to go on: " + CameraMount.spots(looks) + " looks, turned " + Math.round(CameraMount.turnedDeg(looks))
                    + " degrees. Keep the tags in view, and turn the robot more.");
        }
        CameraMount.Fit fit = CameraMount.solve(looks, Field.UP_TAG_HEIGHT);
        CameraMount m = fit.mount;
        // a tipped-down cell's tags are 16 in lower, so the camera would come out that much too high
        if (fit.errorIn < 1.5 && m.up - (Field.UP_TAG_HEIGHT - Field.DOWN_TAG_HEIGHT) > 0 && m.up > 20) {
            abort("It was looking at the tipped-DOWN cell's tags. Stand in front of the cell that's tipped up, and run this again.");
        }
        boolean sane = fit.errorIn < 1.5 && Math.hypot(m.forward, m.left) < 14 && m.up > 0 && m.up < 20;
        report("Fit", (sane ? "PASS" : "CHECK: run it again, slower") + ": within " + f2(fit.errorIn) + " in over " + fit.used + " looks");
        report("Camera is", f1(Math.abs(m.forward)) + " in " + (m.forward >= 0 ? "in front of" : "behind") + " center, "
                + f1(Math.abs(m.left)) + " in " + (m.left >= 0 ? "left" : "right") + ", " + f1(m.up) + " in up");
        report("Camera points", f1(m.yaw) + " degrees left, " + f1(m.pitch) + " up, rolled " + f1(m.roll));
        report("Tilt", Math.abs(m.pitch - BEST_TILT) <= 3 ? "PASS" : "CHECK: " + f1(m.pitch) + " degrees up. "
                + BEST_TILT + " sees the hive best");
        RobotLog.ii("CameraSetup", String.format(Locale.US, "fit %.2f in, %d looks: fwd %.2f left %.2f up %.2f yaw %.1f pitch %.1f roll %.1f",
                fit.errorIn, fit.used, m.forward, m.left, m.up, m.yaw, m.pitch, m.roll));
        if (sane) Vision.setMount(m); // used right away, until the robot restarts
        keep("// Subsystems/Vision.java\n"
                + "public static double CAMERA_FORWARD_IN = " + f2(m.forward) + ", CAMERA_LEFT_IN = " + f2(m.left)
                + ", CAMERA_UP_IN = " + f2(m.up) + ";\n"
                + "public static double CAMERA_YAW_DEG = " + f1(m.yaw) + ", CAMERA_PITCH_DEG = " + f1(m.pitch)
                + ", CAMERA_ROLL_DEG = " + f1(m.roll) + ";");
    }

    private void drift() throws InterruptedException {
        if (!Vision.mountKnown()) abort("Run \"Find where the camera is mounted\" first.");
        double[] r = runOpMode(new DriftTest());
        report("Tag looks", (int) r[1] + " after the first");
        report("Biggest drift it saw", r[1] < 1 ? "none: it never came back to the hive and sat still" : f2(r[0]) + " in");
        report("Camera agrees", r[1] < 1 ? "CHECK: run it again" : r[0] < 2 ? "PASS" : "CHECK: over 2 in. Slipping wheel, or the camera mount is off");
    }

    private void cells() throws InterruptedException {
        if (!Vision.mountKnown()) abort("Run \"Find where the camera is mounted\" first.");
        Vision.Cell[] says = runOpMode(new Cells());
        Inputs in = inputs("Which cells are up?", text("Look at the hives.", "Up = tipped up, opening high."));
        Inputs.Field<Up> red = in.e("Red hive", Up.class).withDefault(Up.AUDIENCE);
        Inputs.Field<Up> blue = in.e("Blue hive", Up.class).withDefault(Up.FAR);
        awaitInputs(in);
        check("Red hive", says[0], red.get() == Up.FAR ? Vision.Cell.RED_FAR : Vision.Cell.RED_AUDIENCE);
        check("Blue hive", says[1], blue.get() == Up.FAR ? Vision.Cell.BLUE_FAR : Vision.Cell.BLUE_AUDIENCE);
        if (says[0] == null && says[1] == null) report("Tags", "CHECK: none in view. Stand in front of a tipped-up cell");
    }

    private void check(String hive, Vision.Cell says, Vision.Cell real) {
        report(hive, says == null ? "couldn't see it from here" : says == real ? "PASS: got it right"
                : "FAIL: it had it backwards. Run \"Find where the camera is mounted\" again");
    }

    // ---------------- steps that run on the robot ----------------

    static class Connect extends SetupOpMode<Connect> {
        static final double SECONDS = 4;
        boolean started;
        int frames;

        Connect() {
            super("Check the camera", "Point the robot at the tipped-up cell. This just listens to the camera for 4 seconds.",
                    "The Limelight takes about 20 seconds to boot after the robot turns on.");
        }

        @Override
        protected Connect runTuningOpMode() {
            Vision v = new Vision(hardwareMap);
            started = v.start();
            waitForStart();
            double t0 = seconds();
            while (started && !isStopRequested() && seconds() - t0 < SECONDS) {
                v.update();
                live.status(v.getTags().isEmpty() ? "Connected, no tags in view" : "It sees tags " + v.getIdsThisFrame())
                        .progress((seconds() - t0) / SECONDS).put("frames", v.getFramesProcessed()).send();
            }
            frames = v.getFramesProcessed();
            v.stop();
            return this;
        }
    }

    /** Collects looks at the cell's tags while the robot is pushed around. Ends by itself when it has enough. */
    static class Collect extends SetupOpMode<List<CameraMount.Look>> {
        Collect() {
            super("Push it around", "Face the tipped-up cell from 3 to 5 ft away. Slowly push the robot side to side and closer and farther, "
                            + "and turn it left and right. Keep the tags in view. It finishes by itself.",
                    "Slow is good: it only counts looks when the robot is nearly still. Turning matters most, "
                            + "about 25 degrees each way.");
        }

        @Override
        protected List<CameraMount.Look> runTuningOpMode() {
            PinpointLocalizer l = OdometrySetup.localizer(hardwareMap);
            Vision v = new Vision(hardwareMap);
            v.start();
            List<CameraMount.Look> looks = new ArrayList<>();
            waitForStart();
            Pose p = l.pose(), last = null;
            int frame = 0;
            while (!isStopRequested() && CameraMount.coverage(looks) < 1 && CameraMount.spots(looks) < 150) {
                l.update();
                v.update();
                if (isStopRequested()) break;
                p = OdometrySetup.realPose(l, p);
                Velocity vel = l.velocity();
                boolean slow = Math.hypot(vel.vx, vel.vy) < 4 && Math.abs(Math.toDegrees(vel.omega)) < 10;
                List<Vision.Tag> tags = v.getHighestCellTags();
                boolean fresh = v.getFramesProcessed() != frame;
                frame = v.getFramesProcessed();
                if (!tags.isEmpty() && fresh && slow && (last == null || p.distance(last) > 1.2
                        || Math.abs(Math.toDegrees(p.heading() - last.heading())) > 2.5)) {
                    last = p;
                    for (Vision.Tag t : tags) looks.add(new CameraMount.Look(t.id, p.x(), p.y(), p.heading(), t.x, t.y, t.z));
                }
                double turned = looks.isEmpty() ? 0 : CameraMount.turnedDeg(looks);
                live.status(tags.isEmpty() ? "Can't see the tags" : !slow ? "Slower" : turned < 50 && CameraMount.spots(looks) > 15
                                ? "Good. Turn it more" : "Good. Keep going")
                        .progress(CameraMount.coverage(looks)).pose(p).put("looks", CameraMount.spots(looks)).put("turned (deg)", turned).send();
            }
            v.stop();
            return looks;
        }
    }

    /** Odometry plus tag fixes. Returns {biggest drift seen, looks at a remembered tag}. */
    static class DriftTest extends SetupOpMode<double[]> {
        DriftTest() {
            super("Drift test", "Hold still facing the tipped-up cell for 2 seconds, push the robot all around, come back to face it, "
                            + "and hold still again. Repeat, then press Stop.",
                    "The first look remembers where the tags are. Every look after that shows how far odometry has drifted, and fixes it. "
                            + "A jump in the trail is a fix.");
        }

        @Override
        protected double[] runTuningOpMode() {
            PinpointLocalizer l = OdometrySetup.localizer(hardwareMap);
            Vision v = new Vision(hardwareMap);
            v.start();
            TagMemory.forget();
            TagMemory memory = new TagMemory();
            waitForStart();
            Pose p = l.pose();
            double worst = 0, lastOff = 0;
            int looks = 0;
            while (!isStopRequested()) {
                l.update();
                v.update();
                if (isStopRequested()) break;
                p = OdometrySetup.realPose(l, p);
                Velocity vel = l.velocity();
                double[] fix = v.driftFix(memory, p, Math.hypot(vel.vx, vel.vy), Math.toDegrees(vel.omega));
                if (memory.lastOffIn() != lastOff) {
                    lastOff = memory.lastOffIn();
                    worst = Math.max(worst, lastOff);
                    looks++;
                }
                if (fix != null) l.setPose(new Pose(p.x() + fix[0], p.y() + fix[1], p.heading()));
                live.status(TagMemory.remembered() == 0 ? "Face the cell and hold still" : v.getTags().isEmpty()
                                ? "Got it. Push it around, then come back" : "Hold still to check")
                        .pose(p).put("drift (in)", lastOff).put("fixes", memory.fixes()).send();
            }
            v.stop();
            TagMemory.forget();
            return new double[]{worst, looks};
        }
    }

    /** Returns which cell of {red, blue} Vision thinks is up. */
    static class Cells extends SetupOpMode<Vision.Cell[]> {
        Cells() {
            super("Look at the hives", "Put the robot where it shoots from, facing a tipped-up cell. It looks for 5 seconds.",
                    "Up close it also sees the tipped-down cell behind it. This checks that it can tell them apart.");
        }

        @Override
        protected Vision.Cell[] runTuningOpMode() {
            Vision v = new Vision(hardwareMap);
            v.start();
            waitForStart();
            double t0 = seconds();
            while (!isStopRequested() && seconds() - t0 < 5) {
                v.update();
                live.status(v.getTags().isEmpty() ? "No tags in view" : "It sees tags " + v.getIdsThisFrame())
                        .progress((seconds() - t0) / 5).send();
            }
            v.stop();
            return new Vision.Cell[]{v.getRaisedCell(PoseStorage.Alliance.RED), v.getRaisedCell(PoseStorage.Alliance.BLUE)};
        }
    }
}
