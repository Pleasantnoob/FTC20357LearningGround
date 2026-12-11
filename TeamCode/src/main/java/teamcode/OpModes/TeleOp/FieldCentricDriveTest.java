package teamcode.OpModes.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Drivetrain-only test with field-centric drive. Uses nothing but the 4 drive motors and the
 * Pinpoint's built-in gyro for heading, so it runs even if the rest of the robot isn't wired.
 *
 * Field-centric: pushing the stick forward always drives away from you (the direction the
 * robot faced when the heading was last reset), no matter which way the robot is turned.
 *
 * GAMEPAD 1
 *   Left stick ....... drive / strafe        Right stick X ... turn
 *   Back / Share ..... reset heading (point the robot away from you first, then press)
 *   A ................ switch field-centric <-> robot-centric
 *   Right bumper ..... hold for slow mode
 *   Hold X + dpad .... spin ONE motor at 0.3 power to check ports and directions:
 *                      up = lf_motor, right = rf_motor, down = rb_motor, left = lb_motor.
 *                      Each one should spin its wheel FORWARD (robot on a box). If the wrong
 *                      wheel moves, the ports are swapped; if it spins backwards, flip its direction.
 *
 * Motor names and directions match Drivetrain.java. If the Pinpoint isn't in the config,
 * it falls back to robot-centric and says so on the Driver Station.
 */
@TeleOp(name = "Field Centric Drive Test", group = "Test")
public class FieldCentricDriveTest extends LinearOpMode {

    /** Power multiplier while slow mode is held. */
    private static final double SLOW_SCALE = 0.4;
    /** Mecanum rollers strafe a little weaker than they drive; this evens it out. 1.0 = off. */
    private static final double STRAFE_CORRECTION = 1.1;

    @Override
    public void runOpMode() {
        DcMotor lf = hardwareMap.get(DcMotor.class, "lf_motor");
        DcMotor lb = hardwareMap.get(DcMotor.class, "lb_motor");
        DcMotor rf = hardwareMap.get(DcMotor.class, "rf_motor");
        DcMotor rb = hardwareMap.get(DcMotor.class, "rb_motor");

        // same as Drivetrain.java and pedro/Constants.java
        lf.setDirection(DcMotorSimple.Direction.REVERSE);
        lb.setDirection(DcMotorSimple.Direction.REVERSE);
        rf.setDirection(DcMotorSimple.Direction.FORWARD);
        rb.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{lf, lb, rf, rb}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // heading from the Pinpoint's gyro (null if it isn't in the config)
        GoBildaPinpointDriver pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU(); // robot must be still for a moment while the gyro zeroes
        }

        boolean fieldCentric = pinpoint != null;
        boolean lastA = false, lastBack = false;

        telemetry.addLine(pinpoint != null
                ? "Ready. Keep the robot still and pointed away from you, then press start."
                : "No 'pinpoint' in the config: robot-centric only.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- heading ----
            double heading = 0;
            if (pinpoint != null) {
                pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);
                heading = pinpoint.getHeading(AngleUnit.RADIANS);
            }

            // ---- buttons ----
            if (gamepad1.back && !lastBack && pinpoint != null) {
                pinpoint.resetPosAndIMU(); // "forward" = the way the robot points right now
            }
            lastBack = gamepad1.back;
            if (gamepad1.a && !lastA && pinpoint != null) fieldCentric = !fieldCentric;
            lastA = gamepad1.a;

            // ---- one-motor test: hold X and press a dpad direction ----
            if (gamepad1.x) {
                double p = 0.3;
                lf.setPower(gamepad1.dpad_up ? p : 0);
                rf.setPower(gamepad1.dpad_right ? p : 0);
                rb.setPower(gamepad1.dpad_down ? p : 0);
                lb.setPower(gamepad1.dpad_left ? p : 0);
                telemetry.addLine("MOTOR TEST (X held): up=lf  right=rf  down=rb  left=lb, each should spin FORWARD");
                telemetry.addData("running", gamepad1.dpad_up ? "lf_motor" : gamepad1.dpad_right ? "rf_motor"
                        : gamepad1.dpad_down ? "rb_motor" : gamepad1.dpad_left ? "lb_motor" : "none");
                telemetry.update();
                continue;
            }

            // ---- sticks (up on a stick is negative, so flip y) ----
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            // field-centric: turn the stick direction by minus the robot's heading, so the
            // stick is in field directions instead of robot directions
            if (fieldCentric) {
                double cos = Math.cos(-heading), sin = Math.sin(-heading);
                double rotStrafe = strafe * cos - forward * sin;
                double rotForward = strafe * sin + forward * cos;
                strafe = rotStrafe;
                forward = rotForward;
            }
            strafe *= STRAFE_CORRECTION;

            // ---- mecanum mix (same as Drivetrain.java) ----
            double scale = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1);
            double slow = gamepad1.right_bumper ? SLOW_SCALE : 1.0;
            double lfP = (forward + strafe + turn) / scale * slow;
            double lbP = (forward - strafe + turn) / scale * slow;
            double rfP = (forward - strafe - turn) / scale * slow;
            double rbP = (forward + strafe - turn) / scale * slow;

            lf.setPower(lfP);
            lb.setPower(lbP);
            rf.setPower(rfP);
            rb.setPower(rbP);

            // ---- telemetry ----
            telemetry.addData("mode", fieldCentric ? "FIELD-centric (A to switch)" : "robot-centric (A to switch)");
            telemetry.addData("heading", pinpoint != null ? String.format("%.1f deg", Math.toDegrees(heading)) : "no pinpoint");
            if (pinpoint != null) telemetry.addData("pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("slow mode", gamepad1.right_bumper ? "ON" : "off");
            telemetry.addData("power lf / lb", "%.2f / %.2f", lfP, lbP);
            telemetry.addData("power rf / rb", "%.2f / %.2f", rfP, rbP);
            telemetry.addLine("Back/Share = reset heading");
            telemetry.update();
        }

        lf.setPower(0);
        lb.setPower(0);
        rf.setPower(0);
        rb.setPower(0);
    }
}
