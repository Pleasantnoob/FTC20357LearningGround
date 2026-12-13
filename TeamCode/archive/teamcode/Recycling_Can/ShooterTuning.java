package teamcode.Recycling_Can;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import teamcode.RobotContainer.DriveProcesses;
import teamcode.RobotContainer.Robot;
import teamcode.Subsystems.Shooter;

/**
 * (Hidden) Old flywheel PID tuner. Use TuningStation instead.
 */
@Config
@TeleOp
public class ShooterTuning extends LinearOpMode {
    public static double kV = 0.0002;
    public static double kS = 0.07;
    public static double kP = 0.00125;

    //540 is a good number, it is give or take 10
    public static int goalRPM = 2240;
    /** Scales the feedforward by NOMINAL_VOLTAGE / battery so the RPM doesn't sag as the battery drains. */
    public static boolean VOLTAGE_COMP = true;
    /** Tune kS / kV with VOLTAGE_COMP on; they're then "power at this voltage". */
    public static double NOMINAL_VOLTAGE = 12.5;
    public static double VOLTAGE_READ_MS = 200;
    /** Battery voltage, re-read every VOLTAGE_READ_MS (each read is a hub call, so not every loop). */


    private Shooter shooter;

    // ------------------------------------
    // Turret
    // ------------------------------------

    private DriveProcesses driveProcesses;

    private Robot robot;

    public void runOpMode(){
        shooter = new Shooter(hardwareMap);
        robot = new Robot(hardwareMap);
        driveProcesses = new DriveProcesses(robot, gamepad1);



        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        waitForStart();
        ElapsedTime loopTimer = new ElapsedTime();
        try {
        while(opModeIsActive()){
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // Quick Tuning Tutorial
            //      1. set kV and kP to 0, then tune kS until the flywheel begins spinning
            //          - this establishes the basic amount of power needed to get the flywheel moving
            //      2. tune kV until the graph is bouncing up and down over the target velocity with relative accuracy
            //          - minimizes the work kP needs to do, allowing for it to be more accurate
            //      3. tune kP until this is narrowed even further

            double feedForward = (kV * goalRPM) + kS;
            feedForward *= NOMINAL_VOLTAGE / shooter.getBatteryVoltage();
            double error = goalRPM - shooter.getRPM();
            double feedBack = error * kP;
            double power = feedForward + feedBack;

            robot.aim.update(0, 0, 0); driveProcesses.update();
            shooter.setShooterMotorPowers(power);

            telemetry.addData("kP: ", "%.6f", kP);
            telemetry.addData("currentRPM:", shooter.getRPM());
            telemetry.addData("targetRPM:", goalRPM);
            telemetry.addData("ticksPerSec", shooter.getTicksPerSec());
            telemetry.update();
        }
        } finally {
            robot.stop();
        }
    }
}
