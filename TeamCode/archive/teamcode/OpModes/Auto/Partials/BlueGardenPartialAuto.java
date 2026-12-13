//package teamcode.OpModes.Auto.Partials;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//
//import teamcode.RobotContainer.Robot;
//import teamcode.pedro.Constants;
//
//public class BlueGardenPartialAuto extends LinearOpMode {
//
//    Follower follower;
//    Robot robot;
//
//
//
//
//
//    public Command autoRoutine(){
//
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
//
//        robot = new Robot(hardwareMap, true);
//        follower = Constants.create(hardwareMap);
//        //follower.setPose();
//        Scheduler.reset();
//        Scheduler.schedule(autoRoutine());
//
//
//
//
//        waitForStart();
//
//        while(opModeIsActive()){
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
//}
