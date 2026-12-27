package teamcode.pedro;

import teamcode.RobotMap;
import teamcode.Utility.PinpointGuard;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // Pedro Pathing setup. Pedro uses these for autos and for tracking position in TeleOp.

    // Drive motor names and directions come from RobotMap (TeleOp's Drivetrain uses the same).
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotMap.FRONT_LEFT);
        c.frontRightName.set(RobotMap.FRONT_RIGHT);
        c.backLeftName.set(RobotMap.BACK_LEFT);
        c.backRightName.set(RobotMap.BACK_RIGHT);
        c.frontLeftDirection.set(RobotMap.FRONT_LEFT_DIR);
        c.frontRightDirection.set(RobotMap.FRONT_RIGHT_DIR);
        c.backLeftDirection.set(RobotMap.BACK_LEFT_DIR);
        c.backRightDirection.set(RobotMap.BACK_RIGHT_DIR);
    });

    // Mecanum, Pinpoint and Foresight configs are all from the tuners on this robot.

// Pinpoint odometry. Pod offsets are inches from the robot's center of rotation; that center
// is what Pedro calls "the robot's position". Directions from the setup page (2. Odometry); offsets from
// Pinpoint Spin Tune (3 spins, 2026-12-12: drift circle was 2.2 in with the tuner's -2.636 / 6.459).
// A spin can't tell "pod in front, FORWARD" from "pod behind, REVERSED"; a strafe can.
// Strafe (Y) pod: REVERSED until 2026-12-27, when strafes read backwards 99% of the time AND spins showed
// twice its offset. Both mean the pod itself got flipped, so only the direction changed, not the offset.
public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set(RobotMap.PINPOINT);
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(-0.889);
    c.yPodOffset.set(-5.185);
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
});

    // Path-following gains, max speeds and braking. From the Foresight tuner on this robot (2026-12-12).
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.2736206081252213);
                Controller secondaryTranslationalForward = Controller.proportional(0.10109550342496644);
                Controller primaryTranslationalLateral = Controller.proportional(0.3549333795475729);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13113839974825744);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014351710533088709));
                c.brake.set(Controller.proportionalFeedforward(0.012198953953125402));

                c.headingFeedback.set(Controller.proportional(4.340675996415974));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.049990877189525586, 0.005572636650956375));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0847364722528997, 0.04035933195473659));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018538048654339987, 0.002352037473974682));

                c.maxAchievableForwardVelocity.set(75.18740978308978);
                c.maxAchievableStrafeVelocity.set(59.26722020586541);
                c.naturalForwardDeceleration.set(50.97811164351152);
                c.naturalStrafeDeceleration.set(97.32580737287935);
            }
    );

    /** Makes a follower from the configs above. Every OpMode that needs position calls this. */
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointGuard(new PinpointLocalizer(h, localizerConfig), h.get(GoBildaPinpointDriver.class, RobotMap.PINPOINT)),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
