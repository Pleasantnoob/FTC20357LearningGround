package teamcode.Utility;

import teamcode.RobotMap;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Heading drift check: logs the Pinpoint heading (what Pedro and the aim use) next to the
 * Control Hub's own IMU, every loop, to /sdcard/FIRST/data/HeadingCheck_*.csv.
 * If the Pinpoint heading wanders while the hub IMU doesn't, the Pinpoint (or its cable) is the
 * problem. The hub IMU is set up as logo up / USB forward; if the hub is mounted another way its
 * yaw column is wrong, but the three turn-rate columns still show which axis is turning.
 */
public class HeadingCheck {
    /** Also read the Control Hub IMU (slower loop). Off: the Pinpoint's IMU is the one we trust. */
    public static boolean USE_HUB_IMU = false;
    private final IMU imu;
    private final GoBildaPinpointDriver pinpoint;
    private final DataLog log;
    private double startPinpoint = Double.NaN, startHub = Double.NaN;
    private double lastPinpoint, lastHub, turnedPinpoint, turnedHub;

    public HeadingCheck(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotMap.PINPOINT);
        IMU found = USE_HUB_IMU ? hardwareMap.tryGet(IMU.class, "imu") : null;
        if (found != null) {
            found.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            found.resetYaw();
        }
        imu = found;
        log = new DataLog("HeadingCheck", "x", "y", "pedro_heading_deg", "pinpoint_status",
                "hub_yaw_deg", "hub_pitch_deg", "hub_roll_deg", "hub_rate_x", "hub_rate_y", "hub_rate_z",
                "pinpoint_turned_deg", "hub_turned_deg");
    }

    /** Call once per loop after the follower update. heading in radians. */
    public void update(double x, double y, double headingRad) {
        double p = Math.toDegrees(headingRad);
        double hubYaw = Double.NaN, pitch = Double.NaN, roll = Double.NaN;
        double rx = Double.NaN, ry = Double.NaN, rz = Double.NaN;
        if (imu != null) {
            YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
            hubYaw = a.getYaw(AngleUnit.DEGREES);
            pitch = a.getPitch(AngleUnit.DEGREES);
            roll = a.getRoll(AngleUnit.DEGREES);
            AngularVelocity v = imu.getRobotAngularVelocity(AngleUnit.DEGREES);
            rx = v.xRotationRate;
            ry = v.yRotationRate;
            rz = v.zRotationRate;
        }
        if (Double.isNaN(startPinpoint)) {
            startPinpoint = lastPinpoint = p;
            startHub = lastHub = hubYaw;
        }
        turnedPinpoint += wrapDeg(p - lastPinpoint);
        lastPinpoint = p;
        if (!Double.isNaN(hubYaw)) {
            turnedHub += wrapDeg(hubYaw - lastHub);
            lastHub = hubYaw;
        }
        String status = pinpoint == null ? "none" : String.valueOf(pinpoint.getDeviceStatus());
        log.start().add(x).add(y).add(p).add(status).add(hubYaw).add(pitch).add(roll)
                .add(rx).add(ry).add(rz).add(turnedPinpoint).add(turnedHub).end();
    }

    /** One line for telemetry: how far each sensor thinks the robot has turned since START. */
    public String summary() {
        return String.format(java.util.Locale.US, "pinpoint %.1f deg, hub IMU %.1f deg, diff %.1f",
                turnedPinpoint, turnedHub, turnedPinpoint - turnedHub);
    }

    public void close() { log.close(); }

    private static double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }
}
