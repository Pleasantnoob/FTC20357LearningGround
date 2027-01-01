package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.TuningOpMode;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;

import java.util.List;
import java.util.Locale;

import sim.World;
import teamcode.RobotMap;
import teamcode.pedro.Constants;
import teamcode.pedro.SetupProgress;

/** Breaks the pretend robot in every way we can think of: do setup steps 1 and 2 name the right problem? One fault per run. */
public class SetupCheck {
    private static World world;

    @SuppressWarnings("unchecked")
    private static <T> T run(TuningOpMode<T> op) throws Exception {
        Throwable[] crash = new Throwable[1];
        Thread t = world.start(op, crash);
        Thread.sleep(1200);
        if (world.motor.values().stream().anyMatch(p -> p[0] != 0)) throw new Exception("MOVED BEFORE START");
        World.press(op, "isStarted");
        t.join(100_000);
        if (crash[0] != null) throw new Exception(crash[0]);
        if (t.isAlive()) throw new Exception("NEVER ENDED");
        if (world.motor.values().stream().anyMatch(p -> p[0] != 0)) throw new Exception("MOTOR ON AFTER IT ENDED");
        return (T) World.field(op, "result");
    }

    /** args: the fault, and words the answer has to contain ("" = it should find nothing wrong) */
    public static void main(String[] a) {
        String said;
        try { said = a[0].startsWith("pod") ? odometry(a[0]) : a[0].equals("progress") ? progress() : a[0].equals("camera") ? camera() : motors(a[0]); }
        catch (Throwable e) { said = "CRASHED"; e.printStackTrace(System.out); }
        boolean ok = a[1].isEmpty() ? said.isEmpty() : said.contains(a[1]);
        System.out.printf("  %-5s%-22s%s%n", ok ? "ok" : "WRONG", a[0], said.isEmpty() ? "nothing wrong" : said);
        System.exit(0);
    }

    private static String motors(String fault) throws Exception {
        world = new World();
        String fl = RobotMap.FRONT_LEFT, fr = RobotMap.FRONT_RIGHT, bl = RobotMap.BACK_LEFT, br = RobotMap.BACK_RIGHT;
        double bad = fault.contains("slip") ? 0 : -1;
        for (String n : new String[]{fl, fr, bl, br}) if (fault.contains(n) || fault.contains("all")) world.wheel.put(n, bad);
        if (fault.contains("podY")) world.podY = -1;
        if (fault.contains("nopinpoint")) world.map.remove(RobotMap.PINPOINT, world.map.get(RobotMap.PINPOINT));
        DriveMotorSetup.Drove d = run(new DriveMotorSetup.DriveAround());
        if (!d.cantDrive.isEmpty()) return d.cantDrive;
        boolean clear = FloorMoves.clear(d.forward, d.left, d.turn);
        // what a person would see: it slid left, slid right, or mostly turned / stood still
        double slid = d.left[1] * world.podY;
        FloorMoves.Went left = clear || slid > 4 ? FloorMoves.Went.AS_TOLD : slid < -4 ? FloorMoves.Went.OPPOSITE : FloorMoves.Went.TWISTED;
        String said = FloorMoves.judge(d.forward, d.left, d.turn, FloorMoves.Went.AS_TOLD, left);
        System.out.printf(Locale.US, "       fwd %.1f/%.1f/%.0f  left %.1f/%.1f/%.0f  turn %.0f  %s%n", d.forward[0], d.forward[1], d.forward[2],
                d.left[0], d.left[1], d.left[2], d.turn[2], clear ? "no questions asked" : "asked");
        return said;
    }

    private static String odometry(String fault) throws Exception {
        world = new World();
        EncoderDirection x0 = Constants.localizerConfig.xPodDirection.get(), y0 = Constants.localizerConfig.yPodDirection.get();
        if (fault.contains("X-back")) world.podX = -1;
        if (fault.contains("Y-back")) world.podY = -1;
        if (fault.contains("X-dead")) world.podX = 0;
        if (fault.contains("Y-dead")) world.podY = 0;
        if (fault.contains("moved")) { world.TRUE_X += 1.6; world.TRUE_Y -= 2; }
        double x = world.TRUE_X, y = world.TRUE_Y, signX = world.podX, signY = world.podY;
        // flipping a direction in the config flips what that pod reads
        world.onStep = () -> {
            world.podX = signX * (Constants.localizerConfig.xPodDirection.get() == x0 ? 1 : -1);
            world.podY = signY * (Constants.localizerConfig.yPodDirection.get() == y0 ? 1 : -1);
        };
        List<OdometrySetup.Round> rounds = run(new OdometrySetup.DriveAndSpin());
        for (OdometrySetup.Round r : rounds) System.out.println("       " + r);
        OdometrySetup.Round last = rounds.get(rounds.size() - 1);
        if (!last.problem.isEmpty()) return last.problem;
        double offX = Constants.localizerConfig.xPodOffset.get() - x, offY = Constants.localizerConfig.yPodOffset.get() - y;
        if (Math.hypot(offX, offY) > 0.5) return String.format(Locale.US, "WRONG OFFSETS by %.2f, %.2f", offX, offY);
        return last.radius() < 0.5 ? "" : "circle " + last.radius();
    }

    /** The camera step moves by itself: with no tags in view, does it stay near where it started and end? */
    private static String camera() throws Exception {
        world = new World();
        double[] far = new double[2];
        world.onStep = () -> {
            far[0] = Math.max(far[0], Math.hypot(world.x, world.y));
            far[1] = Math.max(far[1], Math.abs(Math.toDegrees(world.h)));
        };
        double t0 = world.seconds;
        run(new CameraSetup.Collect());
        System.out.printf(Locale.US, "       took %.0f s, went %.1f in and %.0f degrees at most%n", world.seconds - t0, far[0], far[1]);
        return far[0] > 18 || far[1] > 45 ? "WENT TOO FAR" : far[0] < 2 ? "DIDN'T MOVE" : "";
    }

    private static String progress() {
        String pass = "1. Drive motors\nfinished: yes\nnumbers: no\n\nMotors: PASS\n";
        String bad = "2. Odometry\nfinished: NO\nnumbers: no\n\nSTOPPED: The forward pod doesn't read.\n";
        String old = "1. Drive motors\nfinished: yes\n\nFront left: PASS (1.0 A)\nBack left: FAIL: check \"lb_motor\"\n";
        return SetupProgress.verdict(pass) + SetupProgress.todo(pass) + " " + SetupProgress.verdict(bad) + " " + SetupProgress.todo(bad)
                + " " + SetupProgress.verdict(old) + " " + SetupProgress.todo(old);
    }
}
