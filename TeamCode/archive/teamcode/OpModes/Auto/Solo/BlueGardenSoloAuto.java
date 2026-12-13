package teamcode.OpModes.Auto.Solo;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.RobotContainer.Robot;
import teamcode.pedro.Constants;

public class BlueGardenSoloAuto {

    private Follower follower;
    private Robot robot;
    private final PoseFactory poseFactory = PoseFactory.degrees();


 /*
    private PoseStorage poseStorage = new PoseStorage();

    //
    private boolean parkCellIsRaised = false;
    private boolean gardenCellIsRaised = true;
    //
    //* ----------------------
    // Poses
    // ----------------------
        // Start Shoot To Garden
        private final Pose startShoot = poseFactory.of(84.5195, 133.7116, 90);
        private final Pose startShootToGarden = poseFactory.of(133.9117, 133.8437, 0);
        private final Pose gardenToSecondShoot = poseFactory.of(83.5672, 117.4734, -70);

        // Garden To Second Shoot Piecewise Path Poses
        private final Pose gardenToSecondShootSegment1Heading = poseFactory.of(83.5672, 117.4734, 0);
        private final Pose gardenToSecondShootSegment2Start = poseFactory.of(83.5672, 117.4734, 0);
        private final Pose gardenToSecondShootSegment2End = poseFactory.of(83.5672, 117.4734, 290);

        // Second Shoot To Alternate (SS1) Second Shoot Piecewise Path Poses
        private final Pose secondShootToAlternateSecondShootControl1 = poseFactory.of(84.901, 51.4368, 0);
        private final Pose secondShootToAlternateSecondShootControl2 = poseFactory.of(75.1161, 0, 0);
        private final Pose secondShootToAlternateSecondShootSegment1Heading = poseFactory.of(105.5217, 30.5553, 270);
        private final Pose secondShootToAlternateSecondShootSegment2Start = poseFactory.of(105.5217, 30.5553, 270);
        private final Pose secondShootToAlternateSecondShootSegment2End = poseFactory.of(105.5217, 30.5553, 130);


        // Alternate Second Shoot (SS1) To Park Flower
        private final Pose alternateSecondShootToParkFlower = poseFactory.of(94.2447, 9.0593, -90);
        private final Pose alternateSecondShootToParkFlowerControl1 = poseFactory.of(92.1974, 38.0883, 0);
        private final Pose alternateSecondShootToParkFlowerSegment1Start = poseFactory.of(94.2447, 9.0593, 130);
        private final Pose alternateSecondShootToParkFlowerSegment1End = poseFactory.of(94.2447, 9.0593, 270);
        private final Pose alternateSecondShootToParkFlowerSegment2Heading = poseFactory.of(94.2447, 9.0593, 270);

        // Park Flower (SS1) to Third Shoot
        private final Pose parkFlowerToThirdShootControl1 = poseFactory.of(90.8236, 46.2035, 0);
        private final Pose parkFlowerToThirdShootSegment1Heading = poseFactory.of(104.9581, 30.1894, 270);
        private final Pose parkFlowerToThirdShootSegment2Start = poseFactory.of(104.9581, 30.1894, 270);
        private final Pose parkFlowerToThirdShootSegment2End = poseFactory.of(104.9581, 30.1894, 150);

        // Third Shoot (SS1) to Garden Flower
        private final Pose thirdShootToGardenFlowerControl1 = poseFactory.of(120.185, 38.9485, 0);
        private final Pose thirdShootToGardenFlowerControl2 = poseFactory.of(99.7265, 95.7061, 0);
        private final Pose thirdShootToGardenFlowerSegment1Start = poseFactory.of(133.452, 94.7262, 150);
        private final Pose thirdShootToGardenFlowerSegment1End = poseFactory.of(133.452, 94.7262, 0);
        private final Pose thirdShootToGardenFlowerSegment2Heading = poseFactory.of(133.452, 94.7262, 0);

        // Garden Flower (SS1) to Fourth Shoot
        private final Pose gardenFlowerToFourthShoot = poseFactory.of(88.1862, 116.0844, -100);
        private final Pose gardenFlowerToFourthShootSegment1Heading = poseFactory.of(88.1862, 116.0844, 0);
        private final Pose gardenFlowerToFourthShootSegment2Start = poseFactory.of(88.1862, 116.0844, 0);
        private final Pose gardenFlowerToFourthShootSegment2End = poseFactory.of(88.1862, 116.0844, 260);

        // Fourth Shoot (SS1) to Park (FS1)
        private final Pose fourthShootToParkSS1 = poseFactory.of(126.9044, 39.4343, 36.6019);
        private final Pose fourthShootToParkControl1 = poseFactory.of(132.279, 104.6693, 0);
        private final Pose fourthShootToParkControl2 = poseFactory.of(104.4341, 22.7452, 0);

        // Fourth Shoot (SS1) to Alternate Fourth Shoot (FS2)
        private final Pose fourthShootToAlternateFifthShootStart = poseFactory.of(88.1862, 116.0844, 260);
        private final Pose fourthShootToAlternateFifthShoot = poseFactory.of(102.0219, 27.3234, 130);
        private final Pose fourthShootToAlternateFifthShootControl1 = poseFactory.of(132.279, 104.6693, 0);
        private final Pose fourthShootToAlternateFifthShootControl2 = poseFactory.of(104.4341, 22.7452, 0);

        // Alternate Fourth Shoot (SS1) to Park (FS2)
        private final Pose alternateFourthShootToPark = poseFactory.of(128.4412, 35.5158, -162.7717);

        // Second Shoot To Garden Flower (SS2)
        private final Pose secondShootToGardenFlower = poseFactory.of(132.9548, 94.2384, 0);
        private final Pose secondShootToGardenFlowerSegment1Start = poseFactory.of(132.9548, 94.2384, 290);
        private final Pose secondShootToGardenFlowerSegment1End = poseFactory.of(132.9548, 94.2384, 0);
        private final Pose secondShootToGardenFlowerSegment2Heading = poseFactory.of(132.9548, 94.2384, 0);

        // Garden Flower To Third Shoot (SS2)
        private final Pose gardenFlowerToThirdShoot = poseFactory.of(110.0865, 30.9609, 150);
        private final Pose gardenFlowerToThirdShootControl1 = poseFactory.of(102.0456, 97.5053, 0);
        private final Pose gardenFlowerToThirdShootControl2 = poseFactory.of(125.1754, 20.9967, 0);
        private final Pose gardenFlowerToThirdShootSegment1Heading = poseFactory.of(110.0865, 30.9609, 0);
        private final Pose gardenFlowerToThirdShootSegment2Start = poseFactory.of(110.0865, 30.9609, 0);
        private final Pose gardenFlowerToThirdShootSegment2End = poseFactory.of(110.0865, 30.9609, 150);

        //Third Shoot (SS2) to Park Flower
        private final Pose thirdShootToParkFlower = poseFactory.of(94.4854, 7.2009, -90);
        private final Pose thirdShootToParkFlowerControl1 = poseFactory.of(65.0403, 35.5983, 0);
        private final Pose thirdShootToParkFlowerControl2 = poseFactory.of(99.2084, 23.8753, 0);
        private final Pose thirdShootToParkFlowerSegment1Start = poseFactory.of(94.4854, 7.2009, 120);
        private final Pose thirdShootToParkFlowerSegment1End = poseFactory.of(94.4854, 7.2009, 270);
        private final Pose thirdShootToParkFlowerSegment2Heading = poseFactory.of(94.4854, 7.2009, 270);

        // Park Flower (SS2) to Fourth Shoot
        private final Pose parkFlowerToFourthShoot = poseFactory.of(102.1906, 26.8356, 130);
        private final Pose parkFlowerToFourthShootControl1 = poseFactory.of(92.0352, 48.7485, 0);
        private final Pose parkFlowerToFourthShootSegment1Heading = poseFactory.of(102.1906, 26.8356, 270);
        private final Pose parkFlowerToFourthShootSegment2Start = poseFactory.of(102.1906, 26.8356, 270);
        private final Pose parkFlowerToFourthShootSegment2End = poseFactory.of(102.1906, 26.8356, 130);

        // Fourth Shoot (SS2) to Park
        private final Pose fourthShootToPark = poseFactory.of(128.0763, 36.3721, -159.7757);

    // ------------------
    // Paths
    // ------------------

        // SHARED
        private Path startShootToGarden() {
            return Paths.line(startShoot, startShootToGarden).constant(startShootToGarden);
        }
        private Path gardenToSecondShoot(){
            return Paths.line(startShootToGarden, gardenToSecondShoot)
                    .heading(Interpolator.piecewise().until(0.3825, Interpolator.constant(gardenToSecondShootSegment1Heading)).until(1, Interpolator.linear(gardenToSecondShootSegment2Start, gardenToSecondShootSegment2End)));
        }


        // SS1
        private Path secondShootToAlternateSecondShoot() {
            return Paths.curve(gardenToSecondShoot, secondShootToAlternateSecondShootControl1, secondShootToAlternateSecondShootControl2, secondShootToAlternateSecondShoot).heading(Interpolator.piecewise().until(0.7976, Interpolator.constant(secondShootToAlternateSecondShootSegment1Heading)).until(1, Interpolator.linear(secondShootToAlternateSecondShootSegment2Start, secondShootToAlternateSecondShootSegment2End)));
        }

        private Path alternateSecondShootToParkFlower() {
            return Paths.curve(secondShootToAlternateSecondShoot, alternateSecondShootToParkFlowerControl1, alternateSecondShootToParkFlower).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(alternateSecondShootToParkFlowerSegment1Start, alternateSecondShootToParkFlowerSegment1End)).until(1, Interpolator.constant(alternateSecondShootToParkFlowerSegment2Heading)));
        }

        private Path parkFlowerToThirdShoot() {
            return Paths.curve(alternateSecondShootToParkFlower, parkFlowerToThirdShootControl1, parkFlowerToThirdShoot).heading(Interpolator.piecewise().until(0.2544, Interpolator.constant(parkFlowerToThirdShootSegment1Heading)).until(1, Interpolator.linear(parkFlowerToThirdShootSegment2Start, parkFlowerToThirdShootSegment2End)));
        }

        private Path thirdShootToGardenFlower() {
            return Paths.curve(parkFlowerToThirdShoot, thirdShootToGardenFlowerControl1, thirdShootToGardenFlowerControl2, thirdShootToGardenFlower).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(thirdShootToGardenFlowerSegment1Start, thirdShootToGardenFlowerSegment1End)).until(1, Interpolator.constant(thirdShootToGardenFlowerSegment2Heading)));
        }

        private Path gardenFlowerToFourthShoot() {
            return Paths.line(thirdShootToGardenFlower, gardenFlowerToFourthShoot).heading(Interpolator.piecewise().until(0.3207, Interpolator.constant(gardenFlowerToFourthShootSegment1Heading)).until(1, Interpolator.linear(gardenFlowerToFourthShootSegment2Start, gardenFlowerToFourthShootSegment2End)));
        }

        // FS1
        private Path fourthShootToPark() {
            return Paths.curve(gardenFlowerToFourthShoot, fourthShootToParkControl1, fourthShootToParkControl2, fourthShootToParkSS1).tangent();
        }

        // FS2
        private Path fifthShootToAlternateFifthShoot() {
            return Paths.curve(fifthShootToAlternateFifthShootStart, fifthShootToAlternateFifthShootControl1, fifthShootToAlternateFifthShootControl2, fifthShootToAlternateFifthShoot).linear(fifthShootToAlternateFifthShootStart, fifthShootToAlternateFifthShoot);
        }
        private Path alternateFifthShootToPark() {
            return Paths.line(fifthShootToAlternateFifthShoot, alternateFifthShootToPark).reverseTangent();
        }



        // SS2





        // COMMANDS
        private Command goToGarden(){
            return follow(follower, startShootToGarden());
        }
        private Command goToSecondShoot(){
            return follow(follower, gardenToSecondShoot());
        }
        // SS1
        private Command goToAlternateSecondShoot(){
            return follow(follower, secondShootToAlternateSecondShoot());
        }





    private Command AutoRoutine() {

        return sequential(




        );





    }








































    public void runOpMode(){

        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        Scheduler.reset();
        Scheduler.schedule();

        waitForStart();
        robot.start(); // turret lock: nothing moves before START


        while(opModeIsActive()){


            follower.update();
            Scheduler.execute();






        }

    }



*/

}
