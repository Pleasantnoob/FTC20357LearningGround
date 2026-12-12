package teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import teamcode.ComplexMath.Storage.PoseStorage;

/**
 * Mecanum drive for TeleOp. Plain open-loop power from the sticks, no PID.
 * Autos don't use this class; Pedro drives the same four motors directly.
 * Motor names must match the Driver Station config: lf_motor, lb_motor, rf_motor, rb_motor.
 */
@Config
public class Drivetrain {
    // Field-centric: the field direction (degrees, our visualizer frame) each alliance's drivers
    // look toward, i.e. where "stick up" sends the robot. Red drives from the low-x side, blue
    // from the high-x side: the same as the Park autos, which start at 0 (red) / 180 (blue) with
    // the intake facing the hives. If the stick feels rotated on the field, fix these.
    public static double RED_DRIVER_HEADING_DEG = 0;
    public static double BLUE_DRIVER_HEADING_DEG = 180;

    // Teleop is open-loop power. Belted output is about 500 RPM, which does not
    // change this mix. Pedro's max velocity still needs a retune on the new drive.

    private DcMotor lf_motor;
    private DcMotor lb_motor;
    private DcMotor rf_motor;
    private DcMotor rb_motor;
    private double absTotalPower;
    private double lf_motor_power;
    private double lb_motor_power;
    private double rf_motor_power;
    private double rb_motor_power;
    private boolean stopped = true;

    public Drivetrain(HardwareMap hardwareMap){
        lf_motor = hardwareMap.get(DcMotor.class, "lf_motor");
        lb_motor = hardwareMap.get(DcMotor.class, "lb_motor");
        rf_motor = hardwareMap.get(DcMotor.class, "rf_motor");
        rb_motor = hardwareMap.get(DcMotor.class, "rb_motor");

        // Left side is reversed so +power drives every wheel forward. Keep this matching
        // the directions in pedro/Constants.java or TeleOp and autos will disagree.
        lf_motor.setDirection(DcMotorSimple.Direction.REVERSE);
        lb_motor.setDirection(DcMotorSimple.Direction.REVERSE);
        rf_motor.setDirection(DcMotorSimple.Direction.FORWARD);
        rb_motor.setDirection(DcMotorSimple.Direction.FORWARD); // checked on the robot 2026-12-10 (REVERSE was wrong)

        lf_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lb_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rf_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rb_motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // BRAKE so the robot stops when the sticks are let go instead of coasting.
        lf_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb_motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        cutPower();
    }

    /** Meet-3.1 name for updateDriveMotorPowers, still used by its autos and tests. */
    public void manualDriveUpdate(double vertical, double horizontal, double strafe){
        updateDriveMotorPowers(vertical, horizontal, strafe);
    }

    /**
     * Standard mecanum mix.
     * @param vertical   left stick Y (up on the stick is negative, so it gets flipped below)
     * @param horizontal turn, right stick X
     * @param strafe     left stick X
     */
    public void updateDriveMotorPowers(double vertical, double horizontal, double strafe){
        // If the inputs add up past 1, scale everything down together so the robot
        // keeps driving in the direction you pushed instead of clipping one wheel.

        absTotalPower = Math.max((Math.abs(vertical) + Math.abs(horizontal) + Math.abs(strafe)), 1);
        // divided here (not only in setPower) so the telemetry shows what the motors really get
        lf_motor_power = (-vertical + horizontal + strafe) / absTotalPower;
        lb_motor_power = (-vertical + horizontal - strafe) / absTotalPower;
        rf_motor_power = (-vertical - horizontal - strafe) / absTotalPower;
        rb_motor_power = (-vertical - horizontal + strafe) / absTotalPower;

        // Only send new powers while the sticks are moving; once they're centered, zero the
        // motors one time and then stop writing (saves hub calls every loop).
        if((Math.abs(vertical) + Math.abs(horizontal) + Math.abs(strafe)) != 0) {
            stopped = false;
            lf_motor.setPower(lf_motor_power);
            lb_motor.setPower(lb_motor_power);
            rf_motor.setPower(rf_motor_power);
            rb_motor.setPower(rb_motor_power);
        } else if (!stopped) {
            cutPower();
        }
    }

    /**
     * Field-centric mecanum: stick up always drives away from our drivers, whichever way the
     * robot faces. Turning is unchanged. (From Dennis's Meet-3.1 code.)
     * @param headingRad robot heading in radians, CCW positive (follower.pose().heading())
     * @param alliance   which side we drive from; NONE counts as RED
     */
    public void fieldDriveUpdate(double vertical, double horizontal, double strafe,
                                 double headingRad, PoseStorage.Alliance alliance) {
        // stick in the driver's view: x = away from the driver, y = driver's left
        double driverX = -vertical;
        double driverY = -strafe;
        double driverHeading = Math.toRadians(alliance == PoseStorage.Alliance.BLUE
                ? BLUE_DRIVER_HEADING_DEG : RED_DRIVER_HEADING_DEG);
        double rel = headingRad - driverHeading;
        // turn the stick into robot directions
        double cos = Math.cos(rel), sin = Math.sin(rel);
        double robotX = driverX * cos + driverY * sin;   // robot forward
        double robotY = -driverX * sin + driverY * cos;  // robot left
        updateDriveMotorPowers(-robotX, horizontal, -robotY);
    }

    public void stop() {
        cutPower();
    }

    private void cutPower() {
        lf_motor.setPower(0);
        lb_motor.setPower(0);
        rf_motor.setPower(0);
        rb_motor.setPower(0);
        lf_motor_power = 0;
        lb_motor_power = 0;
        rf_motor_power = 0;
        rb_motor_power = 0;
        stopped = true;
    }

    // Last powers sent, for telemetry.
    public double getLFMotorPower(){
        return lf_motor_power;
    }
    public double getLBMotorPower(){
        return lb_motor_power;
    }
    public double getRFMotorPower(){
        return rf_motor_power;
    }
    public double getRBMotorPower(){
        return rb_motor_power;
    }
}
