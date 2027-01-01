package teamcode.pedro.procedures;

import com.pedropathing.tuning.autotune.DisplayName;
import com.pedropathing.tuning.autotune.Inputs;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import teamcode.Subsystems.Turret;

/**
 * Turret with two Axon MAX MK2 on one gear. Set them up in the Axon programmer first (AXON.md).
 *   1. Holds both servos at 175 of 350 degrees (0.5) while the gear goes on facing forward.
 *   2. Slow sweep to both sides, to watch the wires.
 * The rest is done by hand (each servo alone, lining them up: TuningStation, "4 Axon pair").
 */
public class TurretSetup extends SetupProcedure {
    enum Sweep {
        @DisplayName("Smooth, wires fine") GOOD,
        @DisplayName("Wires pulled or it hit something") WIRES,
        @DisplayName("Buzzed or barely moved") FIGHT
    }

    static final double SWEEP_DEG = 90;

    public TurretSetup() {
        super("5. Turret", "Holds both servos at 175 while you put the gear on, then sweeps it.", "optional");
    }

    @Override
    protected void steps() throws InterruptedException {
        double range = Math.abs(Turret.servoRangeDeg), center = Turret.centerPos;
        String middle = Math.round(center * range) + "";
        runOpMode(new Hold("Hold " + middle, "Turret gear off first. Both servos go to " + middle
                + " and hold. Put the gear on facing straight forward, then press Stop.",
                middle + " is the middle of their " + Math.round(range) + " degrees, so the turret can turn the same amount both ways.", 0));
        runOpMode(new Hold("Sweep", "Slowly turns " + Math.round(SWEEP_DEG) + " degrees each way. Watch the wires. Press Stop when you've seen both sides.",
                "Stop right away if a wire gets tight or it buzzes hard (the two servos are fighting). It should go left first. "
                        + "If it goes right first, Turret.invertDirection has to be flipped.", SWEEP_DEG));

        Inputs in = inputs("How was the sweep?", text("Did it turn freely both ways?", "If it buzzed, check each servo alone in TuningStation."));
        Inputs.Field<Sweep> ok = in.e("Sweep", Sweep.class).withDefault(Sweep.GOOD);
        awaitInputs(in);
        report("Sweep", ok.get() == Sweep.GOOD ? "PASS"
                : ok.get() == Sweep.WIRES ? "FAIL: reroute the wires, then run this again"
                : "FAIL: the servos may be fighting. Check that inversion is off on both in the Axon programmer");
        if (ok.get() == Sweep.GOOD) {
            keep("// RobotContainer/Tuned.java, only if the gear went on during \"Hold " + middle + "\"\n"
                    + "public static double TURRET_LOCK_LEFT_POS = " + f3(center) + ";");
        }
    }

    private static double hubAmps(HardwareMap hw) {
        double a = 0;
        for (LynxModule hub : hw.getAll(LynxModule.class)) a += hub.getCurrent(CurrentUnit.AMPS);
        return a;
    }

    /** Both servos hold the center, or sweep this far to each side of it, until stopped. */
    static class Hold extends SetupOpMode<Void> {
        final double sweepDeg;

        Hold(String name, String brief, String more, double sweepDeg) {
            super(name, brief, more);
            this.sweepDeg = sweepDeg;
        }

        @Override
        protected Void runTuningOpMode() {
            Turret turret = new Turret(hardwareMap, false); // limp until we power it
            waitForStart();
            turret.setPowered(true, true);
            double t0 = seconds(), range = Math.abs(Turret.servoRangeDeg), center = Turret.centerPos;
            double period = Math.max(3, 2 * sweepDeg / 45 * 2);
            while (!isStopRequested()) {
                double pos = center + sweepDeg / range * Math.sin(2 * Math.PI * (seconds() - t0) / period); // starts in the middle
                turret.writeRaw(pos, pos + Turret.rightOffsetPos);
                live.status(sweepDeg == 0 ? "Holding " + Math.round(center * range) : "Sweeping")
                        .put("servo (deg)", pos * range).put("limit: center (deg)", center * range)
                        .put("hub (A)", hubAmps(hardwareMap)).send();
                sleep(20);
            }
            turret.setPowered(false, false);
            return null;
        }
    }
}
