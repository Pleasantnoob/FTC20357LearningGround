package teamcode.pedro.procedures;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.ArrayList;
import java.util.List;

import teamcode.RobotMap;

/** Is everything there? "1. Drive motors" looks before it moves, and only says something if it isn't. */
final class Wiring {
    private Wiring() {}

    /** What keeps the robot from driving itself safely. "" = nothing. */
    static String cantDrive(HardwareMap hw) {
        String motors = missing(hw, DcMotorEx.class, RobotMap.FRONT_LEFT, RobotMap.FRONT_RIGHT, RobotMap.BACK_LEFT, RobotMap.BACK_RIGHT);
        return !motors.isEmpty() ? "Can't find " + motors + ". It isn't plugged in, or has another name in the robot's config" : pinpoint(hw);
    }

    /** What else isn't there, in plain words. "" = all good. */
    static String alsoMissing(HardwareMap hw) {
        if (hw.getAll(LynxModule.class).size() < 2)
            return "The Expansion Hub doesn't answer (intake, shooter). Check its power and the cable between the hubs, then restart the robot";
        String m = missing(hw, DcMotorEx.class, RobotMap.INTAKE, RobotMap.TRANSFER, RobotMap.SHOOTER);
        String s = missing(hw, Servo.class, RobotMap.TURRET_LEFT, RobotMap.TURRET_RIGHT, RobotMap.LOADER_LEFT, RobotMap.LOADER_RIGHT, RobotMap.HOOD, RobotMap.GATE);
        String all = m + (m.isEmpty() || s.isEmpty() ? "" : ", ") + s;
        return all.isEmpty() ? "" : "Can't find " + all + " in the robot's config";
    }

    static double volts(HardwareMap hw) {
        double v = 0;
        for (VoltageSensor s : hw.voltageSensor) v = Math.max(v, s.getVoltage());
        return v;
    }

    private static String missing(HardwareMap hw, Class<? extends HardwareDevice> type, String... names) {
        List<String> gone = new ArrayList<>();
        for (String n : names) if (hw.tryGet(type, n) == null) gone.add(n);
        return String.join(", ", gone);
    }

    private static String pinpoint(HardwareMap hw) {
        GoBildaPinpointDriver p = hw.tryGet(GoBildaPinpointDriver.class, RobotMap.PINPOINT);
        if (p == null) return "Can't find \"" + RobotMap.PINPOINT + "\" (the odometry computer). Check its cable and the robot's config";
        String s = "";
        for (long end = System.nanoTime() + 1_500_000_000L; System.nanoTime() < end && !Thread.currentThread().isInterrupted(); ) {
            p.update();
            s = String.valueOf(p.getDeviceStatus());
            if (s.equals("READY")) return "";
        }
        // one pod out still lets it drive (the heading works), and the moves say which pod it is
        return s.contains("X_POD") || s.contains("Y_POD") || s.contains("NO_PODS") ? ""
                : "The odometry computer (Pinpoint) doesn't answer. Check its cable, then restart the robot";
    }
}
