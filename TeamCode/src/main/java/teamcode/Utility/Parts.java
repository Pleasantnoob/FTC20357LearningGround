package teamcode.Utility;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.lang.reflect.Proxy;
import java.util.Set;
import java.util.TreeSet;

/**
 * Motors and servos we can play without. If one is missing (its hub is unplugged, or it isn't in the
 * config) you get a stand-in that does nothing, so the robot can still drive instead of crashing at
 * INIT (that happened 5 times on 2026-12-26). Drive motors don't use this.
 */
public final class Parts {
    private Parts() {}

    private static final Set<String> missing = new TreeSet<>();

    /** type must be an interface: DcMotorEx, Servo. */
    public static <T> T get(HardwareMap hw, Class<T> type, String name) {
        T real = hw.tryGet(type, name);
        if (real != null) {
            missing.remove(name);
            return real;
        }
        missing.add(name);
        RobotLog.ee("Parts", "\"" + name + "\" isn't connected. Running without it");
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (self, method, args) -> {
            switch (method.getName()) {
                case "equals": return self == args[0];
                case "hashCode": return System.identityHashCode(self);
                case "toString": case "getDeviceName": return "missing " + name;
            }
            Class<?> r = method.getReturnType();
            if (r == boolean.class) return false;
            if (r == int.class) return 0;
            if (r == double.class) return 0.0;
            if (r == long.class) return 0L;
            if (r == float.class) return 0f;
            return null;
        }));
    }

    /** "intake_motor, shooter_motor", or "" when everything is there. */
    public static String missing() { return String.join(", ", missing); }
}
