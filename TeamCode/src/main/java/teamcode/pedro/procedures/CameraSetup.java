package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

import teamcode.Subsystems.Vision;
import teamcode.Utility.CameraMount;
import teamcode.Utility.TagMemory;

/**
 * Limelight.
 *   Find the camera: push the robot around in front of one printed tag and it works out where the
 *     camera is mounted (CameraMount has the math). Then a test of fixing drift with that tag.
 *   Which cells it sees: on a real field, for Vision.AIM_AT_UP_CELL.
 */
public class CameraSetup extends SetupProcedure {
    enum Job {
        @DisplayName("Find where the camera is mounted") MOUNT,
        @DisplayName("Test fixing drift with a tag") DRIFT,
        @DisplayName("Which hive cells it sees (needs a field)") CELLS
    }

    enum Up {
        @DisplayName("Audience side") AUDIENCE,
        @DisplayName("Far side") FAR
    }

    public CameraSetup() {
        super("6. Camera", "Finds where the Limelight is mounted, so tags can fix odometry drift.");
    }

    @Override
    protected void steps() throws InterruptedException {
        Inputs in = inputs("What do you want to do?", text("Start with the first one.",
                "You need one printed AprilTag (36h11, 3.25 in) taped flat to a wall. The drift test uses the same tag.", "camera"));
        Inputs.Field<Job> job = in.e("Job", Job.class).withDefault(Job.MOUNT);
        awaitInputs(in);

        Connect c = runOpMode(new Connect());
        if (!c.started) abort("There's no \"limelight\" in the robot config. Plug it into the hub's USB port, scan, and save it with that name.");
        if (c.frames == 0) abort("The Limelight is in the config but sends nothing. Unplug and replug its USB cable. "
                + "If that doesn't help, check that pipeline " + Vision.PIPELINE + " is an AprilTag pipeline (docs in Vision.java).");
        result("Connection", "PASS: " + Math.round(c.frames / Connect.SECONDS) + " frames a second");

        switch (job.get()) {
            case MOUNT: mount(); break;
            case DRIFT: drift(); break;
            default: cells();
        }
    }

    private void mount() throws InterruptedException {
        Inputs in = inputs("Tag height", text("How high is the middle of the tag off the floor?",
                "The only thing to measure. Put it about as high as the camera, on a wall with 4 ft of clear floor.", "camera"));
        Inputs.Field<Double> height = in.d("Tag height (in)").withDefault(12.0);
        awaitInputs(in);
        List<CameraMount.Look> looks = runOpMode(new Collect());
        if (CameraMount.coverage(looks) < 0.6) {
            abort("Not enough to go on: " + looks.size() + " looks, turned " + Math.round(CameraMount.turnedDeg(looks))
                    + " degrees. Keep the tag in view, and turn the robot more.");
        }
        CameraMount.Fit fit = CameraMount.solve(looks, height.get());
        CameraMount m = fit.mount;
        boolean sane = fit.errorIn < 1 && Math.hypot(m.forward, m.left) < 14 && m.up > 0 && m.up < 20;
        result("Fit", (sane ? "PASS" : "CHECK: run it again, slower") + ": within " + f2(fit.errorIn) + " in over " + fit.used + " looks");
        result("Camera is", f1(Math.abs(m.forward)) + " in " + (m.forward >= 0 ? "in front of" : "behind") + " center, "
                + f1(Math.abs(m.left)) + " in " + (m.left >= 0 ? "left" : "right") + ", " + f1(m.up) + " in up");
        result("Camera points", f1(m.yaw) + " degrees left, " + f1(m.pitch) + " up, rolled " + f1(m.roll));
        RobotLog.ii("CameraSetup", String.format(Locale.US, "fit %.2f in, %d looks: fwd %.2f left %.2f up %.2f yaw %.1f pitch %.1f roll %.1f",
                fit.errorIn, fit.used, m.forward, m.left, m.up, m.yaw, m.pitch, m.roll));
        if (sane) Vision.setMount(m); // used right away, until the robot restarts
        code(Language.JAVA, "// Subsystems/Vision.java\n"
                + "public static double CAMERA_FORWARD_IN = " + f2(m.forward) + ", CAMERA_LEFT_IN = " + f2(m.left)
                + ", CAMERA_UP_IN = " + f2(m.up) + ";\n"
                + "public static double CAMERA_YAW_DEG = " + f1(m.yaw) + ", CAMERA_PITCH_DEG = " + f1(m.pitch)
                + ", CAMERA_ROLL_DEG = " + f1(m.roll) + ";");
    }

    private void drift() throws InterruptedException {
        if (!Vision.mountKnown()) abort("Run \"Find where the camera is mounted\" first.");
        double[] r = runOpMode(new DriftTest());
        result("Tag looks", (int) r[1] + " after the first");
        result("Biggest drift it saw", r[1] < 1 ? "none: it never came back to the tag and sat still" : f2(r[0]) + " in");
        result("Camera agrees", r[1] < 1 ? "CHECK: run it again" : r[0] < 2 ? "PASS" : "CHECK: over 2 in. Slipping wheel, or the camera mount is off");
    }

    private void cells() throws InterruptedException {
        Cells seen = runOpMode(new Cells());
        Inputs in = inputs("Which cells are up?", text("Look at the hives.", "Up = tipped up, opening high.", "camera"));
        Inputs.Field<Up> red = in.e("Red hive", Up.class).withDefault(Up.AUDIENCE);
        Inputs.Field<Up> blue = in.e("Blue hive", Up.class).withDefault(Up.FAR);
        awaitInputs(in);
        Vision.Cell r = red.get() == Up.FAR ? Vision.Cell.RED_FAR : Vision.Cell.RED_AUDIENCE;
        Vision.Cell b = blue.get() == Up.FAR ? Vision.Cell.BLUE_FAR : Vision.Cell.BLUE_AUDIENCE;
        boolean up = seen.cells.contains(r) || seen.cells.contains(b), down = false;
        for (Vision.Cell x : seen.cells) if (x != r && x != b) down = true;
        result("Cells seen", seen.cells.isEmpty() ? "none" : seen.cells.toString());
        result("Seen = up?", seen.cells.isEmpty() ? "CHECK: no hive tags in view from here"
                : up && !down ? "PASS: only up cells. Vision.AIM_AT_UP_CELL can work"
                : down && !up ? "FAIL: it sees the DOWN cells, so the rule in Vision is backwards for this mount"
                : "FAIL: it sees both, so seeing a cell doesn't mean it's up");
        RobotLog.ii("CameraSetup", "cells " + seen.cells + " red up " + r + " blue up " + b);
    }

    // ---------------- steps that run on the robot ----------------

    static class Connect extends SetupOpMode<Connect> {
        static final double SECONDS = 4;
        boolean started;
        int frames;

        Connect() {
            super("Check the camera", "Point the robot at the tag. This just listens to the camera for 4 seconds.",
                    "The Limelight takes about 20 seconds to boot after the robot turns on.", "camera");
        }

        @Override
        protected Connect runTuningOpMode() {
            Vision v = new Vision(hardwareMap);
            started = v.start();
            waitForStart();
            double t0 = seconds();
            while (started && !isStopRequested() && seconds() - t0 < SECONDS) {
                v.update();
                live.status(v.getTags().isEmpty() ? "Connected, no tag in view" : "It sees tag " + v.getIdsThisFrame())
                        .progress((seconds() - t0) / SECONDS).put("frames", v.getFramesProcessed()).send();
            }
            frames = v.getFramesProcessed();
            v.stop();
            return this;
        }
    }

    /** Collects looks at one tag while the robot is pushed around. Ends by itself when it has enough. */
    static class Collect extends SetupOpMode<List<CameraMount.Look>> {
        Collect() {
            super("Push it around", "Stand 3 to 4 ft from the tag. Slowly push the robot side to side and closer and farther, "
                            + "and turn it left and right. Keep the tag in view. It finishes by itself.",
                    "Slow is good: it only counts looks when the robot is nearly still. Turning matters most, "
                            + "about 25 degrees each way.", "camera");
        }

        @Override
        protected List<CameraMount.Look> runTuningOpMode() {
            PinpointLocalizer l = OdometrySetup.localizer(hardwareMap);
            Vision v = new Vision(hardwareMap);
            v.start();
            List<CameraMount.Look> looks = new ArrayList<>();
            waitForStart();
            Pose p = l.pose(), last = null;
            int id = -1, frame = 0;
            while (!isStopRequested() && CameraMount.coverage(looks) < 1 && looks.size() < 150) {
                l.update();
                v.update();
                if (isStopRequested()) break;
                p = OdometrySetup.realPose(l, p);
                Velocity vel = l.velocity();
                boolean slow = Math.hypot(vel.vx, vel.vy) < 4 && Math.abs(Math.toDegrees(vel.omega)) < 10;
                Vision.Tag tag = null;
                for (Vision.Tag t : v.getTags()) if (id < 0 || t.id == id) { tag = t; break; }
                boolean fresh = v.getFramesProcessed() != frame;
                frame = v.getFramesProcessed();
                if (tag != null && fresh && slow && (last == null || p.distance(last) > 1.2
                        || Math.abs(Math.toDegrees(p.heading() - last.heading())) > 2.5)) {
                    id = tag.id;
                    last = p;
                    looks.add(new CameraMount.Look(p.x(), p.y(), p.heading(), tag.x, tag.y, tag.z));
                }
                double turned = looks.isEmpty() ? 0 : CameraMount.turnedDeg(looks);
                live.status(tag == null ? "Can't see the tag" : !slow ? "Slower" : turned < 50 && looks.size() > 15
                                ? "Good. Turn it more" : "Good. Keep going")
                        .progress(CameraMount.coverage(looks)).pose(p).put("looks", looks.size()).put("turned (deg)", turned).send();
            }
            v.stop();
            return looks;
        }
    }

    /** Odometry plus tag fixes. Returns {biggest drift seen, looks at a remembered tag}. */
    static class DriftTest extends SetupOpMode<double[]> {
        DriftTest() {
            super("Drift test", "Hold still facing the tag for 2 seconds, push the robot all around, come back to face the tag, "
                            + "and hold still again. Repeat, then press Stop.",
                    "The first look remembers where the tag is. Every look after that shows how far odometry has drifted, and fixes it. "
                            + "A jump in the trail is a fix.", "camera");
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
                live.status(TagMemory.remembered() == 0 ? "Face the tag and hold still" : v.getTags().isEmpty()
                                ? "Tag remembered. Push it around, then come back" : "Hold still to check")
                        .pose(p).put("drift (in)", lastOff).put("fixes", memory.fixes()).send();
            }
            v.stop();
            TagMemory.forget();
            return new double[]{worst, looks};
        }
    }

    static class Cells extends SetupOpMode<Cells> {
        final EnumSet<Vision.Cell> cells = EnumSet.noneOf(Vision.Cell.class);

        Cells() {
            super("Look at the hives", "Put the robot where it shoots from, facing the hives. It looks for 5 seconds.",
                    "The tags are under each cell. This finds out whether the camera sees the up cells or the down ones.", "camera");
        }

        @Override
        protected Cells runTuningOpMode() {
            Vision v = new Vision(hardwareMap);
            v.start();
            waitForStart();
            double t0 = seconds();
            while (!isStopRequested() && seconds() - t0 < 5) {
                v.update();
                for (Vision.Cell c : Vision.Cell.values()) if (v.canSee(c)) cells.add(c);
                live.status("Sees " + (cells.isEmpty() ? "nothing yet" : cells.toString())).progress((seconds() - t0) / 5).send();
            }
            v.stop();
            return this;
        }
    }
}
