package sim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

/** Runs any OpMode for a few seconds with nobody touching it: does it start, loop and stop cleanly, and how fast? */
public class RunAny {
    /** args: OpMode class, seconds */
    public static void main(String[] a) {
        try { run(a); } catch (Throwable e) { e.printStackTrace(System.out); }
        System.exit(1); // run() exits by itself when it gets to the end
    }

    private static void run(String[] a) throws Exception {
        World world = new World();
        LinearOpMode op = (LinearOpMode) Class.forName(a[0]).getDeclaredConstructor().newInstance();
        op.gamepad1 = new Gamepad();
        Throwable[] crash = new Throwable[1];
        Thread t = world.start(op, crash);
        Thread.sleep(1500);
        boolean early = world.motor.values().stream().anyMatch(p -> p[0] != 0) || !world.servo.isEmpty();
        world.go(op);
        Thread.sleep(3000); // the first seconds are the laptop warming up
        world.hubs.clear();
        Thread.sleep((long) (Double.parseDouble(a[1]) * 1000));
        String stats = world.hubs.stats();
        World.press(op, "stopRequested");
        t.join(2500);
        String wrong = crash[0] != null ? "CRASHED " + crash[0] : t.isAlive() ? "DIDN'T STOP" : early ? "MOVED BEFORE START"
                : world.motor.values().stream().anyMatch(p -> p[0] != 0) ? "MOTOR ON AFTER STOP" : "ok";
        System.out.println(op.getClass().getSimpleName() + ": " + wrong + "\n  " + stats);
        if (crash[0] != null) crash[0].printStackTrace(System.out);
        System.exit(wrong.equals("ok") ? 0 : 1);
    }
}
