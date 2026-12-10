package teamcode.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import teamcode.ComplexMath.Storage.PoseStorage;
import teamcode.Subsystems.Vision;

/**
 * Limelight check, nothing else moves. Shows which tag IDs it sees and which CELL it thinks is up.
 *
 * Use it to confirm, before turning on Vision.AIM_AT_UP_CELL:
 *   1. "connected" is true and "frames" keeps counting (else check the config name "limelight",
 *      the USB cable, and that PIPELINE is an AprilTag 36h11 pipeline in the Limelight web UI).
 *   2. From where the robot shoots, it sees the up CELL's tags (30-45) and NOT the down CELL's.
 *   3. Tip the hive: the answer flips within about a second.
 *   4. Which CELL is high-y in our field frame -> set Vision.FAR_CELL_IS_HIGH_Y.
 * Live camera view: http://172.29.0.1:5801 with the laptop on USB, or the Limelight's own stream.
 */
@TeleOp(name = "Limelight Test", group = "Test")
public class LimelightTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Vision vision = new Vision(hardwareMap);
        boolean ok = vision.start();
        telemetry.addLine(ok ? "Limelight started. Press start." : "No 'limelight' in the config.");
        telemetry.update();
        waitForStart();
        try {
            while (opModeIsActive()) {
                vision.update();
                telemetry.addData("connected", vision.isConnected());
                telemetry.addData("frames", vision.getFramesProcessed());
                telemetry.addData("tag IDs this frame", vision.getIdsThisFrame());
                for (Vision.Cell c : Vision.Cell.values()) {
                    telemetry.addData(c.name() + " seen", vision.canSee(c));
                }
                telemetry.addLine(vision.status());
                telemetry.addData("red up cell high-y?", vision.isRaisedCellOnHighY(PoseStorage.Alliance.RED));
                telemetry.addData("blue up cell high-y?", vision.isRaisedCellOnHighY(PoseStorage.Alliance.BLUE));
                telemetry.update();
            }
        } finally {
            vision.stop();
        }
    }
}
