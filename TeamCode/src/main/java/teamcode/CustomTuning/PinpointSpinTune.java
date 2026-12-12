package teamcode.CustomTuning;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import teamcode.Subsystems.Drivetrain;
import teamcode.Utility.DataLog;
import teamcode.pedro.Constants;

/**
 * Measures the Pinpoint pod offsets by spinning the robot in place.
 *
 * If the offsets are right, the position stays still while the robot spins. If they're off, the
 * position draws a circle. This OpMode spins the robot SPIN_TURNS times, fits that circle, and
 * shows the offsets that would keep it still. Copy them into pedro/Constants.java
 * (localizerConfig xPodOffset / yPodOffset), reinstall, and run it again: the circle should shrink
 * to under about half an inch.
 *
 * Put the robot in open space (it spins in place). START spins it, A spins it again.
 * While it isn't spinning, push the robot by hand to check directions: forward should raise
 * "forward", pushing it to its left should raise "left".
 *
 * Each spin is saved to /sdcard/FIRST/data/PinpointSpin_*.csv (x, y, heading) and the result goes
 * to the robot log (tag PinpointSpin), so it can be checked from the laptop too.
 */
@Config
@TeleOp(name = "Pinpoint Spin Tune", group = "Tuning")
public class PinpointSpinTune extends LinearOpMode {
    public static double SPIN_POWER = 0.3;
    public static double SPIN_TURNS = 3;

    private Follower follower;
    private Drivetrain drive;

    // least-squares sums for the drift vector d (robot frame: x forward, y left)
    private double sumAx, sumAy, sumW;
    private double resultDx = Double.NaN, resultDy = Double.NaN, circleRadius = Double.NaN;

    @Override
    public void runOpMode() {
        drive = new Drivetrain(hardwareMap);
        // Pedro's localizer only (follower.update() would also drive the motors).
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        while (opModeInInit()) {
            follower.localizer.update();
            showPose("Robot in open space. START spins it " + SPIN_TURNS + " times.");
            sleep(20);
        }

        boolean lastA = false;
        spin();
        while (opModeIsActive()) {
            follower.localizer.update();
            if (gamepad1.a && !lastA) spin();
            lastA = gamepad1.a;
            showPose("A = spin again. Push it by hand to check directions.");
        }
        drive.stop();
    }

    private void spin() {
        follower.setPose(new Pose(0, 0, 0));
        sumAx = sumAy = sumW = 0;
        double turned = 0, last = 0;
        DataLog log = new DataLog("PinpointSpin", "x", "y", "heading_deg", "turned_deg");
        drive.updateDriveMotorPowers(0, SPIN_POWER, 0);
        while (opModeIsActive() && Math.abs(turned) < SPIN_TURNS * 2 * Math.PI) {
            follower.localizer.update();
            Pose p = follower.pose();
            double h = p.heading();
            turned += wrap(h - last);
            last = h;
            // measured = (R(h) - I) d  ->  normal equations (A^T A is diagonal here)
            double c = Math.cos(h), s = Math.sin(h);
            sumAx += (c - 1) * p.x() + s * p.y();
            sumAy += -s * p.x() + (c - 1) * p.y();
            sumW += 2 - 2 * c;
            log.start().add(p.x()).add(p.y()).add(Math.toDegrees(h)).add(Math.toDegrees(turned)).end();
            telemetry.addData("spinning", "%.1f of %.1f turns", Math.abs(turned) / (2 * Math.PI), SPIN_TURNS);
            telemetry.addData("position", "%.2f, %.2f", p.x(), p.y());
            telemetry.update();
        }
        drive.stop();
        if (sumW > 1e-6) {
            resultDx = sumAx / sumW;
            resultDy = sumAy / sumW;
            circleRadius = Math.hypot(resultDx, resultDy);
            double x = Constants.localizerConfig.xPodOffset.get();
            double y = Constants.localizerConfig.yPodOffset.get();
            RobotLog.ii("PinpointSpin", String.format(java.util.Locale.US,
                    "turned %.0f deg, drift circle %.3f in, d=(%.3f fwd, %.3f left), xPodOffset %.3f -> %.3f, yPodOffset %.3f -> %.3f",
                    Math.toDegrees(turned), circleRadius, resultDx, resultDy, x, x + resultDy, y, y + resultDx));
        } else {
            RobotLog.ii("PinpointSpin", String.format(java.util.Locale.US, "didn't turn: %.0f deg", Math.toDegrees(turned)));
        }
        log.close();
        sleep(300); // let it stop before the hand checks
        follower.setPose(new Pose(0, 0, 0));
    }

    private void showPose(String hint) {
        Pose p = follower.pose();
        telemetry.addLine(hint);
        telemetry.addData("forward / left (in)", "%.2f / %.2f", p.x(), p.y());
        telemetry.addData("heading", "%.1f deg", Math.toDegrees(p.heading()));
        if (!Double.isNaN(resultDx)) {
            double x = Constants.localizerConfig.xPodOffset.get();
            double y = Constants.localizerConfig.yPodOffset.get();
            telemetry.addLine();
            telemetry.addData("drift circle", "%.2f in  (under ~0.5 = offsets are good)", circleRadius);
            telemetry.addData("xPodOffset", "%.3f  ->  %.3f", x, x + resultDy);
            telemetry.addData("yPodOffset", "%.3f  ->  %.3f", y, y + resultDx);
        }
        telemetry.update();
    }

    private static double wrap(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
