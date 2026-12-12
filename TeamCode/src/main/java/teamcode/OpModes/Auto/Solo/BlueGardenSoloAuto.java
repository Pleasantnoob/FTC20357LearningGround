//package teamcode.OpModes.Auto.Solo;
//
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.acmerobotics.dashboard.config.Config;
//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import teamcode.ComplexMath.Storage.PoseStorage;
//import teamcode.RobotContainer.Robot;
//import teamcode.pedro.Constants;
//
//@Config
//@Autonomous
//public class BlueGardenSoloAuto {
//
//    private Follower follower;
//    private Robot robot;
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//
//    public static double SHOOT_1_TARGET_RPM = 2240;
//    public static double SHOOT_2_TARGET_RPM = 2240;
//
//    private PoseStorage poseStorage = new PoseStorage();
//
//    //
//    private boolean parkCellIsRaised = false;
//    private boolean gardenCellIsRaised = true;
//    //
//
//
//
//
//
//    private Command AutoRoutine() {
//
//        return sequential(
//
//
//
//
//        );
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
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//
//    public void runOpMode(){
//
//        follower = Constants.create(hardwareMap);
//        robot = new Robot(hardwareMap);
//        Scheduler.reset();
//        Scheduler.schedule();
//
//        waitForStart();
//
//
//        while(opModeIsActive()){
//
//
//            follower.update();
//            Scheduler.execute();
//
//
//
//
//
//
//        }
//
//    }
//
//
//
//
//
//}
