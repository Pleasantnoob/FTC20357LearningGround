package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.EnumSet;
import java.util.Locale;
import java.util.TreeSet;

import teamcode.Subsystems.Vision;

/**
 * Step-by-step Limelight setup on the Pedro tuner page.
 *   1. Limelight web UI: AprilTag pipeline (36h11, 3.25 in tags) in a pipeline slot.
 *   2. Connection: frames keep coming, which tag IDs it sees.
 *   3. From where you shoot: which CELLS it sees vs which are really up ("seen = up" check).
 *   4. Camera mount: measure and type in where the camera is on the robot.
 */
public class LimelightSetup extends Procedure {
    enum Up {
        @DisplayName("Audience-side cell is up") AUDIENCE,
        @DisplayName("Far-side cell is up") FAR
    }

    public LimelightSetup() {
        super("4. Limelight setup", "Pipeline, connection, which cells it sees, and where the camera is mounted.");
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Limelight pipeline", "Open the Limelight web page (laptop on USB to the Limelight: "
                + "http://172.29.0.1:5801, or limelight.local:5801). Pick a pipeline slot, set it to AprilTags, "
                + "family 36h11, tag size 82.55 mm (3.25 in). Note the slot number for the next box.");
        Inputs pin = inputs("Pipeline", "Which pipeline slot is the AprilTag pipeline?");
        Inputs.Field<Integer> pipeline = pin.i("Pipeline slot").withDefault(Vision.PIPELINE);
        awaitInputs(pin);

        // 2. connection
        Look conn = runOpMode(new Look("Connection", "Runs the Limelight for 5 s. Point it at any tag if you can.",
                pipeline.get(), 5));
        result("2 connection", !conn.started ? "FAIL: no 'limelight' in the robot config."
                : conn.frames == 0 ? "FAIL: no frames. Check the USB cable and that the pipeline slot is right."
                : "PASS: " + conn.frames + " frames (" + String.format(Locale.US, "%.0f", conn.frames / 5.0) + "/s), tags " + conn.ids);
        if (!conn.started || conn.frames == 0) abort("Fix the connection, then run this again.");

        // 3. from the shooting spot
        confirmation("Seen vs up", "Put the robot where it shoots from, facing the hives. The tags are under each cell, "
                + "facing down. Whether the camera sees the UP cells' tags or the DOWN cells' tags depends on how "
                + "it's mounted; this step finds out.");
        Look shoot = runOpMode(new Look("From the shooting spot", "Runs the Limelight for 5 s.", pipeline.get(), 5));
        Inputs upIn = inputs("Which cells are up?", "Look at the hives: which cell is up on each?");
        Inputs.Field<Up> redUp = upIn.e("Red hive", Up.class).withDefault(Up.AUDIENCE);
        Inputs.Field<Up> blueUp = upIn.e("Blue hive", Up.class).withDefault(Up.FAR);
        awaitInputs(upIn);
        Vision.Cell redUpCell = redUp.get() == Up.FAR ? Vision.Cell.RED_FAR : Vision.Cell.RED_AUDIENCE;
        Vision.Cell blueUpCell = blueUp.get() == Up.FAR ? Vision.Cell.BLUE_FAR : Vision.Cell.BLUE_AUDIENCE;
        boolean seesUpOnly = shoot.cells.contains(redUpCell) || shoot.cells.contains(blueUpCell);
        boolean seesDown = false;
        for (Vision.Cell c : shoot.cells) if (c != redUpCell && c != blueUpCell) seesDown = true;
        result("3 cells seen", shoot.cells.isEmpty() ? "none" : shoot.cells.toString());
        result("3 seen = up?", shoot.cells.isEmpty() ? "Can't tell: no cell tags seen from here."
                : seesUpOnly && !seesDown ? "YES: it only sees UP cells. Vision.AIM_AT_UP_CELL can work."
                : !seesUpOnly && seesDown ? "NO, the opposite: it sees the DOWN cells. The 'seen = up' rule in Vision is backwards for this mount."
                : "MIXED: sees both up and down cells from here. 'seen = up' won't work from this spot.");

        // 4. mount
        Inputs mount = inputs("Camera mount", "Measure from the robot's center of rotation (the odometry center). "
                + "Forward = toward the intake, left = robot's left, up = lens height off the floor. "
                + "Pitch + = tilted up. Yaw + = turned left.");
        Inputs.Field<Double> fwd = mount.d("Forward (in)").withDefault(Vision.CAMERA_FORWARD_IN);
        Inputs.Field<Double> left = mount.d("Left (in)").withDefault(Vision.CAMERA_LEFT_IN);
        Inputs.Field<Double> up = mount.d("Up (in)").withDefault(Vision.CAMERA_UP_IN);
        Inputs.Field<Double> pitch = mount.d("Pitch (deg, + up)").withDefault(Vision.CAMERA_PITCH_DEG);
        Inputs.Field<Double> yaw = mount.d("Yaw (deg, + left)").withDefault(Vision.CAMERA_YAW_DEG);
        awaitInputs(mount);

        RobotLog.ii("LimelightSetup", "pipeline " + pipeline.get() + " frames " + conn.frames + " seen " + shoot.cells
                + " redUp " + redUp.get() + " blueUp " + blueUp.get());
        code(Language.JAVA, "// Subsystems/Vision.java\n"
                + "public static int PIPELINE = " + pipeline.get() + ";\n"
                + "public static double CAMERA_FORWARD_IN = " + fwd.get() + ", CAMERA_LEFT_IN = " + left.get()
                + ", CAMERA_UP_IN = " + up.get() + ";\n"
                + "public static double CAMERA_PITCH_DEG = " + pitch.get() + ", CAMERA_YAW_DEG = " + yaw.get() + ";");
    }

    /** Runs the Limelight for some seconds; collects frames, tag IDs and cells seen. */
    static class Look extends TuningOpMode<Look> {
        final int pipeline;
        final double seconds;
        boolean started;
        int frames;
        final TreeSet<Integer> ids = new TreeSet<>();
        final EnumSet<Vision.Cell> cells = EnumSet.noneOf(Vision.Cell.class);

        Look(String name, String description, int pipeline, double seconds) {
            super(name, description, false);
            this.pipeline = pipeline;
            this.seconds = seconds;
        }

        @Override
        protected Look runTuningOpMode() {
            int savedPipeline = Vision.PIPELINE;
            Vision.PIPELINE = pipeline;
            Vision vision = new Vision(hardwareMap);
            started = vision.start();
            Vision.PIPELINE = savedPipeline;
            waitForStart();
            long end = System.nanoTime() + (long) (seconds * 1e9);
            while (started && !isStopRequested() && System.nanoTime() < end) {
                vision.update();
                for (Vision.Cell c : Vision.Cell.values()) if (vision.canSee(c)) cells.add(c);
                String now = vision.getIdsThisFrame();
                for (String s : now.replaceAll("[\\[\\] ]", "").split(",")) {
                    if (!s.isEmpty()) ids.add(Integer.parseInt(s));
                }
                telemetry.addData("frames", vision.getFramesProcessed());
                telemetry.addData("tags now", now);
                telemetry.update();
                sleep(20);
            }
            frames = vision.getFramesProcessed();
            vision.stop();
            return this;
        }
    }
}
