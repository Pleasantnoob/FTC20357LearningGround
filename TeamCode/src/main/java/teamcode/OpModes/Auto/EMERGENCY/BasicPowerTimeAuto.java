package teamcode.OpModes.Auto.EMERGENCY;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import teamcode.RobotContainer.Robot;

@Config
@TeleOp
public class BasicPowerTimeAuto extends LinearOpMode {

    public static double SECOND_TIME = 2;


    @Override
    public void runOpMode(){
        Robot robot = new Robot(hardwareMap, true);
        ElapsedTime timer = new ElapsedTime();

        waitForStart();


        timer.reset();

        while(opModeIsActive()){
            if(timer.seconds() < SECOND_TIME) {
                robot.drivetrain.manualDriveUpdate(0.2, 0, 0);
            } else {
                robot.stop();
            }
        }

    }




}
