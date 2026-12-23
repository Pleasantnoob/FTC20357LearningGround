package teamcode.OpModes.Auto.Solo;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.Robot;
import teamcode.RobotContainer.SubsystemCommands;
import teamcode.pedro.Constants;
//
@Autonomous
@Config
public class Meet3_1Tip_Blue_Garden_Solo_Auto extends LinearOpMode {

    Robot robot;
    Follower follower;
    SubsystemCommands subsystemCommands;

    public static int SHOOT_1_TARGET_RPM = 2500;
    public static int SHOOT_2_TARGET_RPM = 3100;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(82.3997, 132.033, 90);
    private final Pose startToShoot1 = poseFactory.of(82.6273, 116.6783, 270);
    private final Pose shoot1ToGardenStartStart = poseFactory.of(82.6273, 116.6783, 270);
    private final Pose shoot1ToGardenStart = poseFactory.of(98.6946, 134.1174, 0);
    private final Pose gardenStartToGarden = poseFactory.of(134.0261, 134.0646, -0.0856);
    private final Pose gardenToSecondShoot = poseFactory.of(97.4088, 112.7087, -120);
    private final Pose gardenToSecondShootSegment1Heading = poseFactory.of(97.4088, 112.7087, 0);
    private final Pose gardenToSecondShootSegment2Start = poseFactory.of(97.4088, 112.7087, 0);
    private final Pose gardenToSecondShootSegment2End = poseFactory.of(97.4088, 112.7087, 240);
    private final Pose secondShootToParkStart = poseFactory.of(97.4088, 112.7087, 240);
    private final Pose secondShootToPark = poseFactory.of(129.6478, 46.9069, 180);
    private final Pose secondShootToParkControl1 = poseFactory.of(123.6966, 105.1229, 0);

    private Path startToShoot1() {
        return Paths.line(start, startToShoot1).constant(startToShoot1);
    }

    private Path shoot1ToGardenStart() {
        return Paths.line(shoot1ToGardenStartStart, shoot1ToGardenStart).linear(shoot1ToGardenStartStart, shoot1ToGardenStart);
    }

    private Path gardenStartToGarden() {
        return Paths.line(shoot1ToGardenStart, gardenStartToGarden).tangent();
    }

    private Path gardenToSecondShoot() {
        return Paths.line(gardenStartToGarden, gardenToSecondShoot).heading(Interpolator.piecewise().until(0.3017, Interpolator.constant(gardenToSecondShootSegment1Heading)).until(1, Interpolator.linear(gardenToSecondShootSegment2Start, gardenToSecondShootSegment2End)));
    }

    private Path secondShootToPark() {
        return Paths.curve(secondShootToParkStart, secondShootToParkControl1, secondShootToPark).linear(secondShootToParkStart, secondShootToPark);
    }



    private Command autoRoutine(){
        return sequential(
        follow(follower,startToShoot1()),
            instant(() -> robot.shooter.setBaseTargetRPM(SHOOT_1_TARGET_RPM)),
            deadline(
                    waitMs(3000),
                    sequential(
                            waitUntil(() -> Math.abs(robot.shooter.getRPM() - SHOOT_1_TARGET_RPM) < 60),
                            subsystemCommands.fullIntakeCommand())
                    ),
            subsystemCommands.zeroIntakeCommand(),
                follow(follower,shoot1ToGardenStart()),
        deadline(
            follow(follower,gardenStartToGarden()),
            instant(() -> robot.intake.justFrontIntake())
        ),
        follow(follower,gardenToSecondShoot()),
        instant(() -> robot.shooter.setBaseTargetRPM(SHOOT_2_TARGET_RPM)),
        deadline(
                waitMs(3000),
                sequential(
                        waitUntil(() -> Math.abs(robot.shooter.getRPM() - SHOOT_2_TARGET_RPM) < 60),
                        subsystemCommands.fullIntakeCommand())
                ),
        subsystemCommands.zeroIntakeCommand(),
        follow(follower,secondShootToPark())
                );
    }


    public void runOpMode(){
        robot = new Robot(hardwareMap); // this constructor lets robot.start() lock the turret
        follower = Constants.create(hardwareMap);
        subsystemCommands = new SubsystemCommands(hardwareMap, robot);

        PoseStorage poseStorage = new PoseStorage();
        poseStorage.setAlliance(PoseStorage.Alliance.BLUE);
        follower.setPose(start);

        Scheduler.reset();
        Scheduler.schedule(autoRoutine());

        waitForStart();
        robot.start(); // lock the turret straight (only after START, nothing moves in INIT)
        while (opModeIsActive()){
            robot.shooter.calculateShooterPID();

            follower.update();
            poseStorage.savePoseToStorage(follower.pose().x(), follower.pose().y(), follower.pose().heading());
            Scheduler.execute();
            robot.lights.teamColors(getRuntime());



            double rpm = robot.shooter.getRPM();
            int targetRpm = robot.shooter.getTargetRPM();
            telemetry.addData("Pose X", "%.2f", follower.pose().x());
            telemetry.addData("Pose Y", "%.2f", follower.pose().y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower busy", follower.isBusy());
            telemetry.addData("Path index", follower.currentPath() != null ? follower.pathIndex() : -1);
            telemetry.addData("RPM", "%.0f", rpm);
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("RPM error", "%.0f", targetRpm - rpm);
            telemetry.addData("At speed (within 60)", targetRpm > 0 && Math.abs(targetRpm - rpm) < 60);
            telemetry.addData("Shooter power", "%.3f", robot.shooter.getLastPower());
            telemetry.addData("Battery (V)", "%.2f", robot.shooter.getBatteryVoltage());
            telemetry.addData("Intake power", "%.2f", robot.intake.getIntakePower());
            telemetry.addData("Transfer power", "%.2f", robot.intake.getTransferPower());
            telemetry.addData("Intake full", robot.intake.isFull());
            telemetry.addData("Saved heading for TeleOp (rad)", "%.3f", poseStorage.getRobotHeading());
            telemetry.addData("Alliance", poseStorage.getAlliance());
            telemetry.addData("Runtime (s)", "%.1f", getRuntime());
            telemetry.update();



        }






    }



}
