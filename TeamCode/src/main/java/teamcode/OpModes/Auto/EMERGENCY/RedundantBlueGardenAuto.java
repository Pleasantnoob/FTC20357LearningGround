package teamcode.OpModes.Auto.EMERGENCY;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Subsystems.Turret;
import teamcode.pedro.Constants;

@Autonomous(group = "RedundancyAutos", name = "RedundantBlueGardenAuto")

public class RedundantBlueGardenAuto extends LinearOpMode {


    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final PoseStorage poseStorage = new PoseStorage();


    Follower follower;


    private final Pose startPos = poseFactory.of(133.7303, 56.2236, 90);
    private final Pose parkCornerParkingPos = poseFactory.of(129.2162, 44.9181, 90);

    private Path startToPark(){
        return Paths.line(startPos, parkCornerParkingPos).constant(parkCornerParkingPos);
    }
    private Command park(){
        return follow(follower, startToPark());
    }


    @Override
    public void runOpMode(){


        follower = Constants.create(hardwareMap);
        Scheduler.reset();
        Scheduler.schedule(park());
        poseStorage.setAlliance(PoseStorage.Alliance.BLUE);



        waitForStart();
        Turret turret = new Turret(hardwareMap, true); // holds center: only after START


        while(opModeIsActive()){


            follower.update();
            Scheduler.execute();
            Pose pose = follower.pose();
            poseStorage.savePoseToStorage(pose.x(), pose.y(), pose.heading());









            telemetry.addData("x", pose.x());
            telemetry.addData("y", pose.y());
            //should be in degrees (set in poseFactory)
            telemetry.addData("heading", pose.heading());
            telemetry.update();



        }


    }



}
