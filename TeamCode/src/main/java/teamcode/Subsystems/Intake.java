package teamcode.Subsystems;

import teamcode.RobotMap;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Intake roller + transfer roller (config names: intakeMotor, transferMotor).
 * Intake pulls balls off the floor, transfer carries them up to the turret gate.
 * Everything is full power forward / backward / off.
 *
 * Full detection: with the gate closed, once 4 balls are in, the rollers push against them and
 * the motor current jumps. If a watched motor stays over its amp limit for STALL_MS, the intake
 * counts as full and collect() keeps the rollers off until the balls leave (feed() or eject()).
 * Turned on with setFullStop() (Tuned.INTAKE_FULL_STOP in matches). All numbers are placeholders:
 * graph "intake A" / "transfer A" in TuningStation with 0..4 balls to pick them.
 */
@Config
@Configurable // also editable in Panels (Configurables widget)
public class Intake {
    // ---- Full detection (PLACEHOLDERS, not tuned) ----
    /** Watch the front intake motor's current. */
    public static boolean WATCH_INTAKE = true;
    /** Watch the transfer motor's current. */
    public static boolean WATCH_TRANSFER = true;
    /** Amps that count as stalled. Pick something between "4 balls jammed" and "balls going through". */
    public static double INTAKE_STALL_AMPS = 5.0;
    public static double TRANSFER_STALL_AMPS = 5.0;
    /** How long the current has to stay high. Filters out a ball squeezing past. */
    public static double STALL_MS = 200;
    /** Ignore current right after the rollers start; a motor starting up draws a big spike. */
    public static double SPINUP_IGNORE_MS = 300;

    // Both rollers are 1620 RPM motors run open-loop. Tick counts are unused.
    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private double intakePower = 0;
    private double transferPower = 0;

    // Power for collect / feed / eject, 0..1. MainDrive leaves these at 1; TuningStation sets them.
    private double intakeScale = 1, transferScale = 1;

    private boolean fullStop = false;   // full detection on/off
    private boolean collecting = false; // collect() asked for the rollers this loop
    private boolean full = false;
    private long spinupStartNs = 0;
    private long overSinceNs = -1;      // when the current went over the limit, -1 = it isn't
    private double lastIntakeAmps = 0, lastTransferAmps = 0;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, RobotMap.INTAKE);
        transferMotor = hardwareMap.get(DcMotorEx.class, RobotMap.TRANSFER);

        // REVERSE: on FORWARD both rollers spun outward on collect (checked on the robot 2026-12-10)
        intakeMotor.setDirection(RobotMap.INTAKE_DIR);
        transferMotor.setDirection(RobotMap.TRANSFER_DIR);

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }

    /**
     * Both rollers in, to load balls with the gate closed. If full detection is on and the intake
     * is full, the rollers stay off instead.
     */
    public void collect() {
        if (fullStop && full) {
            rollersOff();
            return;
        }
        if (!collecting) {
            spinupStartNs = System.nanoTime();
            overSinceNs = -1;
        }
        collecting = true;
        setIntakePower(intakeScale);
        setTransferPower(transferScale);
    }

    /** Both rollers in with the gate open, to feed the shooter. Ignores and clears "full". */
    public void feed() {
        full = false;
        collecting = false;
        setIntakePower(intakeScale);
        setTransferPower(transferScale);
    }

    /** Both rollers out, to spit balls back onto the field. Clears "full". */
    public void eject() {
        full = false;
        collecting = false;
        setIntakePower(-intakeScale);
        setTransferPower(-transferScale);
    }

    /** Power used by collect() / feed() / eject() (0..1). Takes effect on the next call. */
    public void setPowerScale(double intake, double transfer) {
        intakeScale = Math.max(0, Math.min(1, intake));
        transferScale = Math.max(0, Math.min(1, transfer));
    }

    /** Rollers off. Doesn't clear "full": the balls are still in there. */
    public void stop() {
        rollersOff();
    }

    private void rollersOff() {
        collecting = false;
        setIntakePower(0);
        setTransferPower(0);
    }

    /**
     * Call once per loop, after collect()/feed()/stop(). Only reads motor current while
     * collecting with full detection on, since each current read is a separate hub call
     * (bulk reads don't include it) and costs a couple of ms.
     */
    public void update() {
        if (!fullStop || !collecting || full) return;
        long now = System.nanoTime();
        if ((now - spinupStartNs) / 1e6 < SPINUP_IGNORE_MS) return;

        boolean over = false;
        if (WATCH_INTAKE) {
            lastIntakeAmps = intakeMotor.getCurrent(CurrentUnit.AMPS);
            over |= lastIntakeAmps > INTAKE_STALL_AMPS;
        }
        if (WATCH_TRANSFER) {
            lastTransferAmps = transferMotor.getCurrent(CurrentUnit.AMPS);
            over |= lastTransferAmps > TRANSFER_STALL_AMPS;
        }

        if (!over) {
            overSinceNs = -1;
        } else if (overSinceNs < 0) {
            overSinceNs = now;
        } else if ((now - overSinceNs) / 1e6 >= STALL_MS) {
            full = true;
            rollersOff();
        }
    }

    /** Turn full detection on or off. Turning it off also forgets "full". */
    public void setFullStop(boolean on) {
        fullStop = on;
        if (!on) full = false;
    }

    public boolean isFullStopOn() { return fullStop; }

    /** True once a stall was detected while collecting, until feed() or eject(). */
    public boolean isFull() { return full; }

    /** Forget "full" by hand (e.g. after a false trigger). */
    public void clearFull() { full = false; }

    /** Reads both currents right now (separate hub calls). For graphs in TuningStation. */
    public double readIntakeAmps() { return lastIntakeAmps = intakeMotor.getCurrent(CurrentUnit.AMPS); }
    public double readTransferAmps() { return lastTransferAmps = transferMotor.getCurrent(CurrentUnit.AMPS); }

    /** Power last sent to each motor (what the code asked for). */
    public double getIntakePower() { return intakePower; }
    public double getTransferPower() { return transferPower; }

    /** Encoder speed in ticks/s (bulk read, cheap). Stays 0 if the encoder cable isn't plugged in. */
    public double getIntakeVelocity() { return intakeMotor.getVelocity(); }
    public double getTransferVelocity() { return transferMotor.getVelocity(); }

    /** Last currents read by update() or the read methods (no hub call). */
    public double getLastIntakeAmps() { return lastIntakeAmps; }
    public double getLastTransferAmps() { return lastTransferAmps; }

    /** Zeros the motors even if we think they're already off. Used when the OpMode ends. */
    public void forceStop() {
        collecting = false;
        intakePower = 0;
        transferPower = 0;
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }

    // Single-roller helpers (older control scheme, still used by autos/commands).
    public void justFrontIntake() {
        setIntakePower(1);
    }

    public void justFrontEject() {
        setIntakePower(-1);
    }

    public void justTransIntake() {
        setTransferPower(1);
    }

    public void justTransEject() {
        setTransferPower(-1);
    }

    public void fullIntake() {
        collect();
    }

    public void fullEject() {
        eject();
    }

    public void zeroTransfer() {
        setTransferPower(0);
    }

    public void zeroIntake() {
        setIntakePower(0);
    }

    // Only talk to the motor when the power actually changes. setPower is a hub call,
    // and skipping repeats keeps the loop fast.
    private void setIntakePower(double power) {
        if (power == intakePower) {
            return;
        }
        intakePower = power;
        intakeMotor.setPower(power);
    }

    private void setTransferPower(double power) {
        if (power == transferPower) {
            return;
        }
        transferPower = power;
        transferMotor.setPower(power);
    }
}
