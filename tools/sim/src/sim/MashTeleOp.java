package sim;

import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.Locale;
import java.util.Random;
import java.util.TreeSet;

import teamcode.OpModes.TeleOp.MainDrive;
import teamcode.RobotMap;

/**
 * TeleOp on the pretend robot: first the things a driver really does, checked one by one, then 25 s
 * of random buttons and sticks. Says what went wrong, if anything.
 */
public class MashTeleOp {
    static World world;
    static Gamepad pad;
    static final TreeSet<String> wrong = new TreeSet<>();

    static void check(boolean ok, String what) { if (!ok) wrong.add(what); }
    static void hold(double sec) throws InterruptedException { Thread.sleep((long) (sec * 1000)); }
    static double p(String motor) { return world.power(motor); }
    static double drive() { return Math.abs(p(RobotMap.FRONT_LEFT)) + Math.abs(p(RobotMap.FRONT_RIGHT)) + Math.abs(p(RobotMap.BACK_LEFT)) + Math.abs(p(RobotMap.BACK_RIGHT)); }

    public static void main(String[] a) throws Exception {
        world = new World();
        world.x = 58; world.y = 25; world.h = Math.PI / 2;
        MainDrive op = new MainDrive();
        op.gamepad1 = pad = new Gamepad();
        Throwable[] crash = new Throwable[1];
        new teamcode.ComplexMath.Storage.PoseStorage().savePoseToStorage(58, 25, Math.PI / 2);
        Thread t = world.start(op, crash);
        hold(.5);
        pad.b = true; hold(.1); pad.b = false;
        check(drive() == 0 && p(RobotMap.SHOOTER) == 0 && world.servo.isEmpty(), "something moved before START");
        world.go(op);
        hold(.3);

        world.hubs.clear();
        // shoot: hold the trigger, all 4 should go, both rollers in
        double t0 = world.seconds;
        pad.left_trigger = 1;
        while (world.fired < 4 && world.seconds - t0 < 6 && t.isAlive()) { hold(.02); check(p(RobotMap.TRANSFER) <= 0 || p(RobotMap.INTAKE) > 0, "transfer ran without the intake while shooting"); }
        double took = world.seconds - t0;
        hold(.3);
        System.out.printf(Locale.US, "  hold LT: %d fired in %.1f s, counted %s%n", world.fired, took, world.screen.get("shots this volley"));
        check(world.fired == 4, "LT didn't fire all 4");
        pad.right_bumper = true; hold(.15);
        check(p(RobotMap.TRANSFER) < 0 && p(RobotMap.INTAKE) < 0, "eject didn't win over shooting");
        pad.right_bumper = false; pad.left_trigger = 0; hold(.15);
        check(p(RobotMap.SHOOTER) == 0 && p(RobotMap.TRANSFER) == 0, "didn't stop after letting go");

        // collect
        pad.right_trigger = 1; hold(.15);
        check(p(RobotMap.INTAKE) > 0 && p(RobotMap.TRANSFER) == 0, "RT isn't front roller only");
        pad.right_trigger = 0; hold(.1);

        // speed can't be turned down to nothing
        for (int i = 0; i < 80; i++) { pad.dpad_down = i % 2 == 0; hold(.03); }
        check(Integer.parseInt(world.screen.getOrDefault("shot speed", "0").split(" ")[0]) >= 1000, "shot speed went under 1000 rpm");
        pad.left_stick_button = true; hold(.1); pad.left_stick_button = false;

        // aim turns to the CELL
        world.h += 1; pad.left_bumper = true; hold(1.8);
        System.out.println("  LB from 57 deg off: " + world.screen.get("aim"));
        boolean lost = world.fault.equals("pinpointDead");
        check(String.valueOf(world.screen.get("aim")).startsWith(lost ? "NO POSITION" : "LOCKED"), "aim is wrong");
        pad.left_bumper = false; hold(.2);

        // LB + LT waits for the aim; LT alone doesn't
        world.balls = 4; world.h += 1.5; pad.left_bumper = true; pad.left_trigger = 1;
        for (double t1 = world.seconds; world.seconds - t1 < 5 && p(RobotMap.TRANSFER) <= 0 && t.isAlive(); hold(.01)) { }
        boolean early = !lost && !String.valueOf(world.screen.get("aim")).startsWith("LOCKED") && Math.abs(aimError(op)) > 6;
        check(p(RobotMap.TRANSFER) > 0, "LB + LT never fed");
        check(!early, "LB + LT fed before it was aimed");
        pad.left_bumper = false; pad.left_trigger = 0; hold(.3);

        // sticks
        world.h = 0; double x0 = world.x;
        pad.left_stick_y = -1; hold(.4); pad.left_stick_y = 0;
        check(world.x > x0 + 2, "stick forward (red) didn't drive away from red's wall");
        hold(.7);
        check(drive() == 0, "wheels still on with the sticks centered");
        // something twists it 12 deg while driving, and again as it stops: heading hold has to straighten it
        double[] twist = new double[2], past = new double[2];
        for (int i = 0; i < 2; i++) {
            world.x = 40; pad.left_stick_y = 0; hold(.7); face(0);
            pad.left_stick_y = -1; hold(.35);
            double h0 = world.h;
            if (i == 1) pad.left_stick_y = 0;
            world.h -= Math.toRadians(12);
            for (int k = 0; k < 45; k++) { hold(.01); past[i] = Math.max(past[i], Math.toDegrees(world.h - h0)); }
            twist[i] = Math.toDegrees(world.h - h0);
        }
        pad.left_stick_y = 0; hold(.7);
        System.out.printf(Locale.US, "  twisted 12 deg: %.1f left after 0.45 s driving, %.1f after stopping, swung past %.1f%n", twist[0], twist[1], Math.max(past[0], past[1]));
        check(lost || Math.abs(twist[0]) < 4 && Math.abs(twist[1]) < 6 && Math.max(past[0], past[1]) < 5, "heading hold didn't straighten it");
        // turned 90 left, stick forward: field-centric has to strafe right, and the screen has to say so
        face(Math.PI / 2);
        pad.left_stick_y = -1; hold(.4);
        String says = world.screen.get("sticks") + " / " + world.screen.get("robot goes") + " / " + world.screen.get("robot thinks it's facing");
        pad.left_stick_y = 0; hold(.3);
        System.out.println("  turned 90 left, stick forward: " + says);
        check(says.startsWith("forward 1.00 / ") && (lost ? says.contains("/ forward 1.00 / unknown") : says.contains("/ right ") && says.matches(".*(8|9)\\d deg left of away from you")), "stick telemetry is wrong");

        // random
        Random r = world.random;
        double end = world.seconds + 25;
        double worst = 0;
        while (world.seconds < end && t.isAlive()) {
            pad.left_stick_x = stick(r); pad.left_stick_y = stick(r); pad.right_stick_x = stick(r);
            pad.left_trigger = r.nextInt(3) == 0 ? 1 : 0; pad.right_trigger = r.nextInt(3) == 0 ? 1 : 0;
            pad.left_bumper = r.nextInt(3) == 0; pad.right_bumper = r.nextInt(6) == 0;
            pad.a = r.nextBoolean(); pad.b = r.nextInt(4) == 0; pad.x = r.nextBoolean(); pad.y = r.nextInt(5) == 0;
            pad.dpad_up = r.nextBoolean(); pad.dpad_down = r.nextBoolean(); pad.back = r.nextInt(12) == 0;
            pad.left_stick_button = r.nextInt(8) == 0;
            world.balls = Math.max(world.balls, r.nextInt(5));
            hold(.05 + r.nextDouble() * .5);
            worst = Math.max(worst, world.rpm);
            world.x = Math.max(10, Math.min(130, world.x)); world.y = Math.max(10, Math.min(130, world.y));
        }
        check(worst < 5300, "flywheel ran away: " + Math.round(worst) + " rpm");
        World.press(op, "stopRequested");
        t.join(1500);
        check(!t.isAlive(), "didn't stop within 1.5 s");
        check(drive() == 0 && p(RobotMap.SHOOTER) == 0 && p(RobotMap.INTAKE) == 0 && p(RobotMap.TRANSFER) == 0, "a motor was still on after Stop");
        teamcode.ComplexMath.Storage.PoseStorage kept = new teamcode.ComplexMath.Storage.PoseStorage();
        check(kept.isFromTeleOp() && (lost || Math.hypot(kept.getPosX() - world.x, kept.getPosY() - world.y) < 12), "position wasn't kept for a TeleOp restart");
        System.out.println("  " + world.hubs.stats());
        System.out.println("  fastest flywheel " + Math.round(worst) + " rpm");
        if (crash[0] != null) { System.out.print("  CRASHED: "); crash[0].printStackTrace(System.out); }
        System.out.println(wrong.isEmpty() && crash[0] == null ? "  all good" : "  WRONG: " + String.join("; ", wrong));
        System.exit(0);
    }

    /** Put it down facing this way. Tapping the right stick makes heading hold lock onto the new heading. */
    static void face(double h) throws InterruptedException {
        pad.right_stick_x = .1f; hold(.1); pad.right_stick_x = 0; hold(.1); world.h = h; hold(.4);
    }

    static double aimError(MainDrive op) { return ((teamcode.RobotContainer.Robot) World.field(op, "robot")).aim.getErrorDeg(); }
    static float stick(Random r) { return r.nextInt(3) == 0 ? 0 : r.nextFloat() * 2 - 1; }
}
