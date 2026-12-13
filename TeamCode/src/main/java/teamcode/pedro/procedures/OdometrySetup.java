package teamcode.pedro.procedures;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.Locale;

import teamcode.Subsystems.Drivetrain;
import teamcode.Utility.DashboardField;
import teamcode.Utility.Field;
import teamcode.pedro.Constants;

/**
 * Step-by-step odometry check on the Pedro tuner page (192.168.43.1:10158).
 *
 * Unlike Pedro's Pinpoint Tuner (which starts from scratch), this checks the config that's IN THE
 * CODE right now (pedro/Constants.localizerConfig) against things you can see on the field:
 *   1. Push forward 2 tiles      -> x must go UP by about 47.2 in, y stay near 0.
 *   2. Push left 2 tiles         -> y must go UP by about 47.2 in (robot's own left).
 *   3. Motors drive forward/left -> odometry must agree with the drive motors.
 *   4. Motors spin clockwise     -> heading must go DOWN (counterclockwise is +), and the
 *                                   position must stay put (if not, new pod offsets are shown).
 *   5. Field position            -> start at a measured spot on the field, push one tile forward
 *                                   and one tile left, and the FIELD position must match the spot
 *                                   you're on (red or blue, so blue's rotated frame is checked too).
 * Every step says PASS or what to change. Distances don't depend on robot weight, only on where
 * the pods are mounted, so this can be done any time the pods don't move.
 */
public class OdometrySetup extends Procedure {
    public OdometrySetup() {
        super("1. Odometry setup",
                "Checks the odometry config in the code: directions, distance, heading sign and pod offsets.");
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Directions we use",
                "Robot FORWARD = the intake side. Robot LEFT = the robot's own left (sit on it facing forward). "
                        + "Counterclockwise (seen from above) is + heading. "
                        + "Use tile seams to measure: one tile = " + fmt(Field.TILE) + " in, two tiles = "
                        + fmt(2 * Field.TILE) + " in.");

        Inputs dist = inputs("Push distance", "How far you'll push the robot in steps 1 and 2 (inches). "
                + "Two tiles along a seam is easiest.");
        Inputs.Field<Double> distance = dist.d("Distance (in)").withDefault(round1(2 * Field.TILE));
        awaitInputs(dist);
        double d = distance.get();

        // 1. forward
        Pose fwd = runOpMode(new PushStep("Push FORWARD",
                "Line the robot up on a tile seam. START, push it straight FORWARD (intake first) "
                        + fmt(d) + " in, then stop."));
        boolean fwdSign = fwd.x() > 0;
        double fwdScale = Math.abs(fwd.x()) / d;
        result("1 forward: x moved", fmt(fwd.x()) + " in (want +" + fmt(d) + ")");
        result("1 forward: y drift", fmt(fwd.y()) + " in (want about 0)");
        result("1 forward", !fwdSign ? "FAIL: x went DOWN. Flip xPodDirection in pedro/Constants.java."
                : Math.abs(fwdScale - 1) > 0.05 ? "CHECK: distance off by " + pct(fwdScale) + ". Re-measure the push; 4-bar pods don't need a scale."
                : "PASS");

        // 2. left
        Pose left = runOpMode(new PushStep("Push LEFT",
                "START, push the robot straight to ITS OWN LEFT " + fmt(d) + " in (don't turn it), then stop."));
        boolean leftSign = left.y() > 0;
        double leftScale = Math.abs(left.y()) / d;
        result("2 left: y moved", fmt(left.y()) + " in (want +" + fmt(d) + ")");
        result("2 left: x drift", fmt(left.x()) + " in (want about 0)");
        result("2 left", !leftSign
                ? "FAIL: y went DOWN. Flip yPodDirection AND change the sign of yPodOffset in pedro/Constants.java "
                + "(both together, or the spin step breaks)."
                : Math.abs(leftScale - 1) > 0.05 ? "CHECK: distance off by " + pct(leftScale) + ". Re-measure the push."
                : "PASS");

        if (!fwdSign || !leftSign) {
            abort("Fix the pod direction(s) above, reinstall, and run this again before the motor steps.");
        }

        // 3. motors vs odometry
        confirmation("Motor check", "Clear about 3 ft around the robot. The next step drives it forward a "
                + "little, then left a little, on its own.");
        Pose[] moved = runOpMode(new DriveStep());
        result("3 motors forward: x moved", fmt(moved[0].x()) + " in (want +)");
        result("3 motors left: y moved", fmt(moved[1].y()) + " in (want +)");
        String motors = moved[0].x() <= 0.5 ? "FAIL: driving forward didn't raise x. Check the drive motor directions in RobotMap (Mecanum Tuner)."
                : moved[1].y() <= 0.5 ? "FAIL: strafing left didn't raise y. Check the drive motor directions in RobotMap (Mecanum Tuner)."
                : "PASS";
        result("3 motors", motors);

        // 4. spin
        Inputs spinIn = inputs("Spin", "The robot spins in place, clockwise, on its own.");
        Inputs.Field<Double> turns = spinIn.d("Turns").withDefault(3.0);
        Inputs.Field<Double> power = spinIn.d("Power").withDefault(0.3);
        awaitInputs(spinIn);
        double[] spin = runOpMode(new SpinStep(turns.get(), power.get()));
        double turnedDeg = spin[0], dx = spin[1], dy = spin[2], radius = Math.hypot(dx, dy);
        result("4 heading while turning clockwise", fmt(turnedDeg) + " deg (want negative)");
        result("4 heading sign", turnedDeg < 0 ? "PASS" : "FAIL: clockwise read as +. The Pinpoint is upside down "
                + "or its heading is flipped; check how it's mounted.");
        double x = Constants.localizerConfig.xPodOffset.get(), y = Constants.localizerConfig.yPodOffset.get();
        double newX = x + dy, newY = y + dx;
        result("4 drift circle", fmt(radius) + " in (under 0.5 = offsets are good)");
        result("4 offsets", radius < 0.5 ? "PASS" : "UPDATE: xPodOffset " + fmt3(x) + " -> " + fmt3(newX)
                + ", yPodOffset " + fmt3(y) + " -> " + fmt3(newY) + ", then run this again.");
        RobotLog.ii("OdometrySetup", String.format(Locale.US,
                "fwd %.2f/%.2f left %.2f/%.2f motors %s turned %.0f circle %.3f offsets %.3f,%.3f -> %.3f,%.3f",
                fwd.x(), fwd.y(), left.x(), left.y(), motors, turnedDeg, radius, x, y, newX, newY));
        if (radius >= 0.5) {
            code(Language.JAVA, "// pedro/Constants.java, localizerConfig\n"
                    + "c.xPodOffset.set(" + fmt3(newX) + ");\n"
                    + "c.yPodOffset.set(" + fmt3(newY) + ");");
        }

        // 5. field position
        fieldCheck();
    }

    enum Alliance {
        @DisplayName("Red (start on the red wall)") RED,
        @DisplayName("Blue (start on the blue wall)") BLUE
    }

    /**
     * Start: robot's back flat against our alliance wall, its center on a tile seam, facing the
     * field (red heading 0, blue 180). Push it one tile forward, then one tile to its own left.
     * Red uses seam 1 (y = 1 tile) and ends at (back + 1 tile, 2 tiles); blue is the same spot
     * rotated 180 deg. Both stay clear of the hive frame, the flowers and the loading zones.
     */
    private void fieldCheck() throws InterruptedException {
        Inputs in = inputs("Field position", "Checks that odometry knows where the robot is ON THE FIELD. "
                + "Measure from the robot's BACK face to its center of rotation (the odometry center).");
        Inputs.Field<Alliance> alliance = in.e("Alliance side", Alliance.class).withDefault(Alliance.RED);
        Inputs.Field<Double> back = in.d("Back face to center (in)").withDefault(9.0);
        awaitInputs(in);
        boolean blue = alliance.get() == Alliance.BLUE;
        double b = back.get(), t = Field.TILE;
        // red numbers, then rotate 180 deg for blue
        double sx = b, sy = t, ex = b + t, ey = 2 * t, h = 0;
        if (blue) {
            sx = Field.rotX(sx); sy = Field.rotY(sy); ex = Field.rotX(ex); ey = Field.rotY(ey); h = Math.PI;
        }
        String startSeam = blue ? "seam 5 (the one 1 tile from the far wall)" : "seam 1 (the one 1 tile from the audience wall)";
        Pose end = runOpMode(new FieldStep(new Pose(sx, sy, h), ex, ey,
                "Put the robot's BACK flat against the " + (blue ? "BLUE" : "RED") + " wall, its center on tile "
                        + startSeam + ", facing into the field. START, then push it exactly ONE tile forward and "
                        + "ONE tile to its own LEFT, so its center is on the next tile corner. Stop. "
                        + "Watch FTC Dashboard: the robot should end on the green ring."));
        double err = Math.hypot(end.x() - ex, end.y() - ey);
        double headErr = Math.toDegrees(Math.atan2(Math.sin(end.heading() - h), Math.cos(end.heading() - h)));
        result("5 field: started at", "(" + fmt(sx) + ", " + fmt(sy) + ") heading " + fmt(Math.toDegrees(h)));
        result("5 field: should be at", "(" + fmt(ex) + ", " + fmt(ey) + ")");
        result("5 field: odometry says", "(" + fmt(end.x()) + ", " + fmt(end.y()) + ") heading " + fmt(Math.toDegrees(end.heading())));
        String why = Math.abs(end.x() - ex) > Math.abs(end.y() - ey)
                ? "along the field's x (the robot's forward/back here)"
                : "along the field's y (the robot's left/right here)";
        result("5 field", err < 2 && Math.abs(headErr) < 3 ? "PASS: off by " + fmt(err) + " in, heading " + fmt(headErr) + " deg"
                : "CHECK: off by " + fmt(err) + " in (mostly " + why + "), heading " + fmt(headErr) + " deg. "
                + "If it went the WRONG WAY, a direction is flipped (steps 1-2). If it's just short or long, "
                + "re-check the back-to-center number and the push.");
        RobotLog.ii("OdometrySetup", String.format(Locale.US, "field %s start %.1f,%.1f want %.1f,%.1f got %.1f,%.1f,%.1f err %.2f",
                alliance.get(), sx, sy, ex, ey, end.x(), end.y(), Math.toDegrees(end.heading()), err));
    }

    /** Odometry starts at a field pose; shows it live on the dashboard against the expected spot. */
    static class FieldStep extends TuningOpMode<Pose> {
        final Pose start;
        final double ex, ey;

        FieldStep(Pose start, double ex, double ey, String description) {
            super("Field position", description, true);
            this.start = start;
            this.ex = ex;
            this.ey = ey;
        }

        @Override
        protected Pose runTuningOpMode() {
            PinpointLocalizer l = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
            l.setPose(start);
            waitForStart();
            while (!isStopRequested()) {
                l.update();
                Pose p = l.pose();
                DashboardField.sendCheck(p.x(), p.y(), p.heading(), ex, ey);
                telemetry.addData("field position", "%.1f, %.1f, %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
                telemetry.addData("should end at", "%.1f, %.1f", ex, ey);
                telemetry.addData("off by", "%.1f in", Math.hypot(p.x() - ex, p.y() - ey));
                telemetry.update();
                sleep(20);
            }
            return l.pose();
        }
    }

    // ---------------- steps that run on the robot ----------------

    /** Pinpoint with the config in the code, at (0, 0, 0). */
    static PinpointLocalizer localizer(com.qualcomm.robotcore.hardware.HardwareMap hw) {
        PinpointLocalizer l = new PinpointLocalizer(hw, Constants.localizerConfig);
        l.setPose(new Pose(0, 0, 0));
        return l;
    }

    /** Push by hand, stop: returns how far it moved. */
    static class PushStep extends TuningOpMode<Pose> {
        PushStep(String name, String description) { super(name, description, true); }

        @Override
        protected Pose runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            waitForStart();
            while (!isStopRequested()) {
                l.update();
                Pose p = l.pose();
                telemetry.addData("x (forward)", "%.2f in", p.x());
                telemetry.addData("y (left)", "%.2f in", p.y());
                telemetry.addData("heading", "%.1f deg", Math.toDegrees(p.heading()));
                telemetry.update();
            }
            return l.pose();
        }
    }

    /** Drives forward, then left, at low power: returns the two moves. */
    static class DriveStep extends TuningOpMode<Pose[]> {
        static final double POWER = 0.3, SECONDS = 0.6;

        DriveStep() { super("Motors drive forward, then left", "Drives a short way forward, then a short way left.", false); }

        @Override
        protected Pose[] runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            Drivetrain drive = new Drivetrain(hardwareMap);
            waitForStart();
            // Drivetrain takes stick values: vertical NEGATIVE = forward, strafe POSITIVE = right.
            Pose f = move(l, drive, -POWER, 0);
            l.setPose(new Pose(0, 0, 0));
            Pose s = move(l, drive, 0, -POWER);
            drive.stop();
            return new Pose[]{f, s};
        }

        private Pose move(PinpointLocalizer l, Drivetrain drive, double vertical, double strafe) {
            long end = System.nanoTime() + (long) (SECONDS * 1e9);
            drive.updateDriveMotorPowers(vertical, 0, strafe);
            while (!isStopRequested() && System.nanoTime() < end) l.update();
            drive.stop();
            long settle = System.nanoTime() + 400_000_000L;
            while (!isStopRequested() && System.nanoTime() < settle) l.update();
            return l.pose();
        }
    }

    /**
     * Spins clockwise in place. Returns {turned deg, dx, dy}: (dx, dy) is how far the tracked
     * center sits from the real center of rotation (robot frame), from a least-squares fit of
     * measured = (R(heading) - I) d over the whole spin.
     */
    static class SpinStep extends TuningOpMode<double[]> {
        final double turns, power;

        SpinStep(double turns, double power) {
            super("Spin in place", "Spins clockwise in place and fits the drift circle.", false);
            this.turns = turns;
            this.power = power;
        }

        @Override
        protected double[] runTuningOpMode() {
            PinpointLocalizer l = localizer(hardwareMap);
            Drivetrain drive = new Drivetrain(hardwareMap);
            waitForStart();
            double sumAx = 0, sumAy = 0, sumW = 0, turned = 0, last = 0;
            drive.updateDriveMotorPowers(0, power, 0); // + turn = clockwise
            while (!isStopRequested() && Math.abs(turned) < turns * 2 * Math.PI) {
                l.update();
                Pose p = l.pose();
                double h = p.heading();
                turned += Math.atan2(Math.sin(h - last), Math.cos(h - last));
                last = h;
                double c = Math.cos(h), s = Math.sin(h);
                sumAx += (c - 1) * p.x() + s * p.y();
                sumAy += -s * p.x() + (c - 1) * p.y();
                sumW += 2 - 2 * c;
                telemetry.addData("turned", "%.0f deg", Math.toDegrees(turned));
                telemetry.update();
            }
            drive.stop();
            return sumW > 1e-6
                    ? new double[]{Math.toDegrees(turned), sumAx / sumW, sumAy / sumW}
                    : new double[]{Math.toDegrees(turned), 0, 0};
        }
    }

    private static String fmt(double v) { return String.format(Locale.US, "%.1f", v); }
    private static String fmt3(double v) { return String.format(Locale.US, "%.3f", v); }
    private static String pct(double scale) { return String.format(Locale.US, "%.0f%%", Math.abs(scale - 1) * 100); }
    private static double round1(double v) { return Math.round(v * 10) / 10.0; }
}
