package teamcode.Tests.Servo;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp
public class ServoTuner extends LinearOpMode {




    @Override
    public void runOpMode(){

        Servo leftServo = hardwareMap.get(Servo.class, "left_matchLoader_servo");
        Servo rightServo = hardwareMap.get(Servo.class, "right_matchLoader_servo");
        DcMotor motor = hardwareMap.get(DcMotor.class, "shooter_motor");

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();

        while(opModeIsActive()){


            rightServo.setPosition(0);



            telemetry.update();


        }







    }
}
