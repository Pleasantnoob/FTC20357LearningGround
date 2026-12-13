//package teamcode.OpModes.Auto.Partials;
//
//import static com.pedropathing.ivy.commands.Commands.conditional;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import teamcode.ComplexMath.Storage.PoseStorage;
//import teamcode.RobotContainer.Robot;
//import teamcode.RobotContainer.SubsystemCommands;
//import teamcode.pedro.Constants;
//
//public class BlueParkPartialAuto extends LinearOpMode {
//
//
//    Follower follower;
//    Robot robot;
//    SubsystemCommands subsystemCommands;
//    PoseStorage.Alliance alliance = PoseStorage.Alliance.BLUE;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose start = poseFactory.of(127.0061, 7.7724, 180);
//    private final Pose preloadShootPath = poseFactory.of(98.0683, 27.0286, 120);
//    private final Pose shootToFlower = poseFactory.of(94.8233, 10.6604, 270);
//    private final Pose flowerToShoot = poseFactory.of(98.1333, 27.0261, 120);
//    private final Pose flowerToShootSegment1Heading = poseFactory.of(98.1333, 27.0261, 270);
//    private final Pose flowerToShootSegment2Start = poseFactory.of(98.1333, 27.0261, 270);
//    private final Pose flowerToShootSegment2End = poseFactory.of(98.1333, 27.0261, 120);
//    private final Pose shootToParkStart = poseFactory.of(98.1333, 27.0261, 120);
//    private final Pose shootToPark = poseFactory.of(129.6844, 21.5544, 180);
//
//    public Path preloadShootPath() {
//        return Paths.line(start, preloadShootPath).linear(start, preloadShootPath);
//    }
//
//    public Path shootToFlower() {
//        return Paths.line(preloadShootPath, shootToFlower).constant(shootToFlower);
//    }
//
//    public Path flowerToShoot() {
//        return Paths.line(shootToFlower, flowerToShoot).heading(Interpolator.piecewise().until(0.2371, Interpolator.constant(flowerToShootSegment1Heading)).until(1, Interpolator.linear(flowerToShootSegment2Start, flowerToShootSegment2End)));
//    }
//
//    public Path shootToPark() {
//        return Paths.line(shootToParkStart, shootToPark).linear(shootToParkStart, shootToPark);
//    }
//
//    public Path preloadShootToParkR(){
//        return Paths.line(preloadShootPath, shootToPark).linear(preloadShootPath, shootToPark);
//    }
//
//
//
//
//    public Command autoRoutine(){
//            return sequential(
//                    follow(follower, preloadShootPath()),
//                    waitMs(4000),
//                    conditional(robot.vision.isRaisedCellOnHighY(alliance),
//                            sequential(
//                                    shootRoutine(),
//                                    waitMs(1000),
//                                    flowerRoutine(),
//                                    follow(follower, shootToFlower()),
//                                    waitMs(500),
//                                    follow(follower, flowerToShoot()),
//                                    conditional(robot.vision.isRaisedCellOnHighY(alliance),
//                                            sequential(
//                                                    shootRoutine(),
//                                                    follow(follower, shootToPark())
//                                            ),
//                                            follow(follower, shootToPark())
//                                    )
//                            ),
//                            parkRoutine()
//                            ),
//
//
//
//
//
//                    follow(follower, shootToFlower()),
//                    follow(follower, flowerToShoot()),
//                    follow(follower, shootToPark())
//
//            );
//
//
//    }
//
//
//
//
//
//    public void runOpMode(){
//
//
//        robot = new Robot(hardwareMap, true);
//        subsystemCommands = new SubsystemCommands(hardwareMap, robot);
//        follower = Constants.create(hardwareMap);
//        follower.setPose(start);
//        Scheduler.reset();
//        Scheduler.schedule(autoRoutine());
//        robot.vision.initCamera();
//
//
//
//        waitForStart();
//
//        while(opModeIsActive()){
//
//
//            robot.vision.updateScan();
//
//
//
//
//            follower.update();
//
//
//
//
//        }
//
//
//
//
//
//
//    }
//
//
//
//
//
//
//}
