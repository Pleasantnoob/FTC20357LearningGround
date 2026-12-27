package teamcode.Subsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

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
    /** Wheel power changes smaller than this aren't sent. */
    public static double SMALLEST_CHANGE = 0.01;
    /** Read each wheel's amps and motor speed for the match log. Costs about one hub trip a loop. */
    public static boolean MEASURE_WHEELS = true;
    private final double[] sent = new double[4]; // lf, lb, rf, rb
    private final double[] amps = new double[4], speeds = new double[4]; // same order
    private int nextRead = 0;
    private boolean ours = false; // we drive the wheels in this OpMode, not Pedro

    public Drivetrain(HardwareMap hardwareMap){
        lf_motor = hardwareMap.get(DcMotor.class, RobotMap.FRONT_LEFT);
        lb_motor = hardwareMap.get(DcMotor.class, RobotMap.BACK_LEFT);
        rf_motor = hardwareMap.get(DcMotor.class, RobotMap.FRONT_RIGHT);
        rb_motor = hardwareMap.get(DcMotor.class, RobotMap.BACK_RIGHT);

        // Directions come from RobotMap, the same ones Pedro uses, so TeleOp and autos agree.
        lf_motor.setDirection(RobotMap.FRONT_LEFT_DIR);
        lb_motor.setDirection(RobotMap.BACK_LEFT_DIR);
        rf_motor.setDirection(RobotMap.FRONT_RIGHT_DIR);
        rb_motor.setDirection(RobotMap.BACK_RIGHT_DIR);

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

    /**
     * Standard mecanum mix.
     * @param vertical   left stick Y (up on the stick is negative, so it gets flipped below)
     * @param horizontal turn, right stick X
     * @param strafe     left stick X
     */
    public void updateDriveMotorPowers(double vertical, double horizontal, double strafe){
        // If the inputs add up past 1, scale everything down together so the robot
        // keeps driving in the direction you pushed instead of clipping one wheel.

        ours = true;
        double total = Math.max(Math.abs(vertical) + Math.abs(horizontal) + Math.abs(strafe), 1);
        send(0, lf_motor, (-vertical + horizontal + strafe) / total);
        send(1, lb_motor, (-vertical + horizontal - strafe) / total);
        send(2, rf_motor, (-vertical - horizontal - strafe) / total);
        send(3, rb_motor, (-vertical - horizontal + strafe) / total);
    }

    /** Every write is a hub call (2 ms or so), so changes too small to feel aren't sent. Zero always is. */
    private void send(int i, DcMotor motor, double power) {
        if (power == sent[i] || power != 0 && Math.abs(power - sent[i]) < SMALLEST_CHANGE) return;
        motor.setPower(power);
        sent[i] = power;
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
        java.util.Arrays.fill(sent, 0);
    }

    /** True once we've driven the wheels in this OpMode. False = only Pedro has (autos). */
    public boolean drivenByUs() { return ours; }

    /** Which way the wheels are really driving the robot: {forward, right, turn right}, from the powers sent. */
    public double[] getMotion() {
        return new double[]{(sent[0] + sent[1] + sent[2] + sent[3]) / 4, (sent[0] - sent[1] - sent[2] + sent[3]) / 4,
                (sent[0] + sent[1] - sent[2] - sent[3]) / 4};
    }

    /** How far the robot thinks it's turned from facing straight away from our drivers (deg, + = left). */
    public static double turnedFromDriver(double headingRad, PoseStorage.Alliance alliance) {
        double d = Math.toDegrees(headingRad) - (alliance == PoseStorage.Alliance.BLUE ? BLUE_DRIVER_HEADING_DEG : RED_DRIVER_HEADING_DEG);
        return Math.IEEEremainder(d, 360);
    }

    /**
     * Call once a loop. Reads one thing each time (one wheel's amps, or all four speeds, which come
     * together), so each number is 5 loops old at most. On the floor all four should pull about the
     * same amps: much less = slipping or off the ground, much more = rubbing or stuck.
     */
    public void measure() {
        if (!MEASURE_WHEELS) return;
        DcMotor[] motors = {lf_motor, lb_motor, rf_motor, rb_motor};
        if (nextRead < 4) amps[nextRead] = ((DcMotorEx) motors[nextRead]).getCurrent(CurrentUnit.AMPS);
        else for (int i = 0; i < 4; i++) speeds[i] = ((DcMotorEx) motors[i]).getVelocity();
        nextRead = (nextRead + 1) % 5;
    }

    /** Amps for lf, lb, rf, rb. 0 until measure() has run. */
    public double getAmps(int wheel) { return amps[wheel]; }
    /** Encoder ticks per second for lf, lb, rf, rb. Stays 0 if that motor's encoder cable isn't plugged in. */
    public double getSpeed(int wheel) { return speeds[wheel]; }

    // What we last told each wheel. Doesn't ask the hub, and doesn't know what Pedro sends.
    public double getLFMotorPower() { return sent[0]; }
    public double getLBMotorPower() { return sent[1]; }
    public double getRFMotorPower() { return sent[2]; }
    public double getRBMotorPower() { return sent[3]; }
}
