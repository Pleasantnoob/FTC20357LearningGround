package sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxDcMotorController;
import com.qualcomm.hardware.lynx.LynxI2cDeviceSynchV2;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxServoController;
import com.qualcomm.hardware.lynx.LynxUsbDevice;
import com.qualcomm.hardware.lynx.LynxVoltageSensor;
import com.qualcomm.hardware.lynx.commands.LynxDatagram;
import com.qualcomm.hardware.lynx.commands.LynxMessage;
import com.qualcomm.hardware.lynx.commands.LynxRespondable;
import com.qualcomm.hardware.lynx.commands.standard.LynxAck;
import com.qualcomm.hardware.lynx.commands.standard.LynxNack;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.configuration.ConfigurationTypeManager;
import com.qualcomm.robotcore.hardware.configuration.UnspecifiedMotor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import com.qualcomm.robotcore.hardware.usb.RobotArmingStateNotifier;
import com.qualcomm.robotcore.util.SerialNumber;

import java.lang.reflect.Field;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Map;
import java.util.TreeMap;
import java.util.concurrent.Semaphore;

import teamcode.RobotMap;

/**
 * A pretend Control Hub and Expansion Hub. The FTC SDK's own hub code (LynxModule, the motor, servo
 * and I2C controllers, bulk reads, the Pinpoint driver) runs for real on top; only the answers that
 * would come back from the hub's chip are made here. So this catches what the simpler fakes can't:
 * wrong ports, commands the hub refuses, too many hub calls per loop, and what the SDK does when a
 * cable falls out.
 *
 * Ports are the real robot's (from its log, 2026-12-22). Every command takes as long as on the real
 * link, and our own code is slowed to Control Hub speed, so loop times are close to the robot's.
 */
class Hubs {
    /**
     * One command and its answer, in ms. The Expansion Hub's is from the robot (2026-12-18): the shooter
     * tuner's loop took 5.9 ms with one command in it and 14.8 ms with three to four. The Control Hub's
     * is a guess: it skips the cable between the hubs, so it should be quicker. Check on the robot.
     */
    static final double EXPANSION_MS = Double.parseDouble(System.getProperty("expansionMs", "3.5"));
    static final double CONTROL_MS = Double.parseDouble(System.getProperty("controlMs", "2.5"));
    /**
     * How many times slower the Control Hub runs our code than this laptop. The time our code spends
     * thinking between two hub commands is measured and stretched by this much.
     */
    static final double CPU = Double.parseDouble(System.getProperty("cpu", "10"));
    /** -Dtrace=true prints every motor command. */
    private static final boolean TRACE = Boolean.getBoolean("trace");
    static final int CONTROL = 173, EXPANSION = 5;

    private final World world;
    private final Semaphore wire = new Semaphore(1);
    private volatile LynxMessage onWire;
    /** On while packing a reply: the SDK would otherwise check it like one of our own commands. */
    private final ThreadLocal<Boolean> packing = ThreadLocal.withInitial(() -> false);
    /** Commands sent since the last clear, by name. */
    final Map<String, Integer> sent = new TreeMap<>();
    final Hub control = new Hub(CONTROL), expansion = new Hub(EXPANSION);
    private final java.util.Set<String> guessed = java.util.concurrent.ConcurrentHashMap.newKeySet();
    private final PinpointChip pinpoint = new PinpointChip();

    class Hub {
        final int address;
        final double[] power = new double[4], servoUs = new double[6];
        final boolean[] motorOn = new boolean[4], servoOn = new boolean[6];
        final String[] motorName = new String[4], servoName = new String[6];
        LynxModule module;
        final byte[] mode = new byte[4], floats = new byte[4];
        byte[] i2cAnswer;
        int i2cNack;
        Hub(int address) { this.address = address; }
    }

    Hubs(World world) throws Exception {
        this.world = world;
        SerialNumber serial = SerialNumber.createFake();
        LynxUsbDevice usb = World.fake(LynxUsbDevice.class, (name, a) -> {
            switch (name) {
                case "transmit": answer((LynxMessage) a[0]); return null;
                case "acquireNetworkTransmissionLock": wire.acquire(); onWire = (LynxMessage) a[0]; return null;
                case "releaseNetworkTransmissionLock": if (onWire == a[0]) { onWire = null; wire.release(); } return null;
                case "getSerialNumber": return serial;
                case "getArmingState": return packing.get() ? RobotArmingStateNotifier.ARMINGSTATE.DISARMED : RobotArmingStateNotifier.ARMINGSTATE.ARMED;
                case "isArmed": case "isEngaged": return true;
                default: return null;
            }
        });
        for (Hub h : new Hub[]{control, expansion}) {
            h.module = new LynxModule(usb, h.address, h == control, true);
            h.module.pingAndQueryKnownInterfacesAndEtc();
        }
    }

    void fill(HardwareMap map) throws Exception {
        ConfigurationTypeManager types = ConfigurationTypeManager.getInstance(); // the app finds these by scanning itself
        types.filterAllClassesStart();
        types.filterClass(UnspecifiedMotor.class);
        types.filterClass(Servo.class);
        types.filterAllClassesComplete();
        LynxDcMotorController[] motors = new LynxDcMotorController[2];
        LynxServoController[] servos = new LynxServoController[2];
        Hub[] hubs = {control, expansion};
        boolean alone = world.fault.equals("noExpansion"); // it was never plugged in
        for (int i = 0; i < (alone ? 1 : 2); i++) {
            motors[i] = new LynxDcMotorController(null, hubs[i].module);
            servos[i] = new LynxServoController(null, hubs[i].module);
            map.put("hub " + hubs[i].address, hubs[i].module);
            map.voltageSensor.put("hub " + hubs[i].address, new LynxVoltageSensor(null, hubs[i].module));
        }
        Object[][] m = {{RobotMap.BACK_RIGHT, 0, 0}, {RobotMap.FRONT_RIGHT, 0, 1}, {RobotMap.BACK_LEFT, 0, 2}, {RobotMap.FRONT_LEFT, 0, 3},
                {RobotMap.INTAKE, 1, 0}, {RobotMap.TRANSFER, 1, 1}, {RobotMap.SHOOTER, 1, 2}};
        for (Object[] d : m) {
            int hub = (Integer) d[1], port = (Integer) d[2];
            if (alone && hub == 1) continue;
            hubs[hub].motorName[port] = (String) d[0];
            DcMotorImplEx motor = new DcMotorImplEx(motors[hub], port, DcMotorSimple.Direction.FORWARD, MotorConfigurationType.getUnspecifiedMotorType());
            map.put((String) d[0], motor);
            map.dcMotor.put((String) d[0], motor);
        }
        Object[][] s = {{RobotMap.TURRET_LEFT, 0, 0}, {RobotMap.TURRET_RIGHT, 0, 1}, {RobotMap.LOADER_LEFT, 0, 2},
                {RobotMap.HOOD, 1, 0}, {RobotMap.LOADER_RIGHT, 1, 3}, {RobotMap.GATE, 1, 5}};
        for (Object[] d : s) {
            if (alone && (Integer) d[1] == 1) continue;
            hubs[(Integer) d[1]].servoName[(Integer) d[2]] = (String) d[0];
            map.put((String) d[0], new ServoImplEx(servos[(Integer) d[1]], (Integer) d[2], types.getStandardServoType()));
        }
        GoBildaPinpointDriver p = new GoBildaPinpointDriver(new LynxI2cDeviceSynchV2(null, control.module, 1), true);
        p.initialize();
        map.put(RobotMap.PINPOINT, p);
    }

    /** Which way + power spins each motor, the way it's mounted: forward / in / shooting = RobotMap's direction. */
    private static double mounted(String name) {
        DcMotorSimple.Direction d;
        if (name.equals(RobotMap.FRONT_LEFT)) d = RobotMap.FRONT_LEFT_DIR;
        else if (name.equals(RobotMap.FRONT_RIGHT)) d = RobotMap.FRONT_RIGHT_DIR;
        else if (name.equals(RobotMap.BACK_LEFT)) d = RobotMap.BACK_LEFT_DIR;
        else if (name.equals(RobotMap.BACK_RIGHT)) d = RobotMap.BACK_RIGHT_DIR;
        else if (name.equals(RobotMap.INTAKE)) d = RobotMap.INTAKE_DIR;
        else if (name.equals(RobotMap.TRANSFER)) d = RobotMap.TRANSFER_DIR;
        else d = RobotMap.SHOOTER_DIR;
        return d == DcMotorSimple.Direction.REVERSE ? -1 : 1;
    }

    // ---------------- The chip's side ----------------

    private final Map<Long, Long> thought = new java.util.concurrent.ConcurrentHashMap<>();
    /** CPU time our code used since the last clear, already stretched, for the loop's thread. */
    volatile double thinkMs;

    /** Waits out the extra time a Control Hub would have needed for what this thread just computed. */
    private void think() {
        long me = Thread.currentThread().getId(), now = System.nanoTime();
        Long before = thought.get(me);
        if (before != null) {
            long own = Math.min(now - before, 20_000_000); // our own waits (sleep) are capped, not stretched much
            thinkMs += own * CPU / 1e6;
            long until = now + (long) (own * (CPU - 1));
            while (System.nanoTime() < until) Thread.onSpinWait();
        }
    }

    private void answer(LynxMessage msg) throws InterruptedException {
        think();
        try { command(msg); } finally { thought.put(Thread.currentThread().getId(), System.nanoTime()); }
    }

    private final java.util.List<Double> loops = java.util.Collections.synchronizedList(new java.util.ArrayList<>());
    private long lastLoop;

    /** Called on each Pinpoint read, which our code does once a loop. */
    private void loop() {
        long now = System.nanoTime();
        if (lastLoop != 0) loops.add((now - lastLoop) / 1e6);
        lastLoop = now;
    }

    /** Forget everything so far, so stats() covers only what comes next. */
    void clear() {
        synchronized (sent) { sent.clear(); }
        loops.clear();
        thinkMs = 0;
        lastLoop = 0;
    }

    private int total() {
        synchronized (sent) { return sent.values().stream().mapToInt(x -> x).sum(); }
    }

    String stats() {
        if (loops.isEmpty()) return "no Pinpoint reads, so loops can't be counted; hub commands sent: " + total();
        double[] d;
        synchronized (loops) { d = loops.stream().mapToDouble(x -> x).sorted().toArray(); }
        double all = java.util.Arrays.stream(d).sum();
        StringBuilder b = new StringBuilder(String.format(java.util.Locale.US, "loop %.1f ms (median %.1f, 95%% under %.1f, worst %.1f), thinking %.1f ms, hub commands per loop %.1f:",
                all / d.length, d[d.length / 2], d[(int) (d.length * .95)], d[d.length - 1], thinkMs / d.length, total() / (double) d.length));
        synchronized (sent) { sent.forEach((k, n) -> b.append(String.format(java.util.Locale.US, " %s %.2f", k, n / (double) d.length))); }
        return b.toString();
    }

    private void command(LynxMessage msg) throws InterruptedException {
        Hub h = msg.getModuleAddress() == CONTROL ? control : expansion;
        String name = msg.getClass().getSimpleName().replace("Lynx", "").replace("Command", "");
        long until = System.nanoTime() + (long) ((h == control ? CONTROL_MS : EXPANSION_MS) * 1e6);
        synchronized (sent) { sent.merge(name, 1, Integer::sum); }
        msg.noteHasBeenTransmitted();
        msg.setNanotimeLastTransmit(System.nanoTime());
        if (h == expansion && world.faulty("expansionHub")) return; // cable out: silence
        while (System.nanoTime() < until) Thread.onSpinWait();
        if (TRACE && name.contains("Motor")) System.out.printf("%.3f hub %d %s %s%n", world.seconds, h.address, name, java.util.Arrays.toString(msg.toPayloadByteArray()));
        LynxMessage reply;
        synchronized (world) {
            world.advance();
            reply = reply(h, name, msg);
        }
        reply.setReferenceNumber(msg.getMessageNumber());
        try {
            packing.set(true);
            LynxDatagram d;
            try { d = new LynxDatagram(reply); } finally { packing.set(false); }
            if (name.equals("I2cReadStatusQuery") && !reply.isNack())
                d.setPayloadData(ByteBuffer.allocate(2 + h.i2cAnswer.length).put((byte) 0).put((byte) h.i2cAnswer.length).put(h.i2cAnswer).array());
            d.setSourceModuleAddress(h.address);
            h.module.onIncomingDatagramReceived(d);
        } catch (Exception e) { throw new RuntimeException(name, e); }
    }

    private LynxMessage reply(Hub h, String name, LynxMessage msg) {
        ByteBuffer in = ByteBuffer.wrap(msg.toPayloadByteArray()).order(ByteOrder.LITTLE_ENDIAN);
        switch (name) {
            case "SetMotorConstantPower": {
                int port = in.get();
                h.power[port] = in.getShort() / 32767.0;
                motor(h, port);
                break;
            }
            case "SetMotorChannelEnable": {
                int port = in.get();
                h.motorOn[port] = in.get() != 0;
                motor(h, port);
                break;
            }
            case "SetMotorChannelMode": {
                int port = in.get();
                h.mode[port] = in.get();
                h.floats[port] = in.get();
                break;
            }
            case "SetServoPulseWidth": {
                int port = in.get();
                h.servoUs[port] = in.getShort() & 0xffff;
                servo(h, port);
                break;
            }
            case "SetServoEnable": {
                int port = in.get();
                boolean on = in.get() != 0;
                if (on && h.servoUs[port] == 0) return nack(h, LynxNack.StandardReasonCode.SERVO_NOT_CONFIG_BEFORE_ENABLED);
                h.servoOn[port] = on;
                servo(h, port);
                break;
            }
            case "I2cWriteReadMultipleBytes": {
                in.get(); in.get();
                int count = in.get(), register = in.get();
                boolean ok = pinpoint.answers();
                h.i2cNack = ok ? 0 : 1;
                h.i2cAnswer = ok ? pinpoint.read(register, count) : null;
                break;
            }
            case "I2cWriteMultipleBytes": {
                in.get(); in.get();
                byte[] data = new byte[in.get()];
                in.get(data);
                if (pinpoint.answers()) pinpoint.write(data);
                break;
            }
            case "I2cReadStatusQuery":
                if (h.i2cNack != 0) return nack(h, LynxNack.StandardReasonCode.I2C_TIMEOUT_SDA_STUCK);
                break;
            default:
        }
        if (!(msg instanceof LynxRespondable) || !((LynxRespondable<?>) msg).isResponseExpected()) return new LynxAck(h.module, false);
        LynxMessage r = blank(h, msg);
        switch (name) {
            case "QueryInterface": set(r, "commandNumberFirst", (short) 0x1000); set(r, "numberOfCommands", (short) 80); break;
            case "GetBulkInputData": {
                short[] v = new short[4];
                for (int i = 0; i < 4; i++) if (RobotMap.SHOOTER.equals(h.motorName[i])) v[i] = (short) (world.encoder() * mounted(RobotMap.SHOOTER));
                set(r, "velocities", v);
                break;
            }
            case "GetADC": {
                int channel = in.get();
                double value = channel == 13 ? world.volts * 1000 : channel == 7 ? 5000 : channel >= 8 && channel <= 11 ? 1000 + 2000 * Math.abs(h.power[channel - 8]) : 0;
                set(r, "value", (short) value);
                break;
            }
            // these have to be right: the SDK skips a command when it thinks the hub already has that value
            case "GetMotorConstantPower": set(r, "power", (short) Math.round(h.power[in.get()] * 32767)); break;
            case "GetMotorChannelEnable": set(r, "enabled", (byte) (h.motorOn[in.get()] ? 1 : 0)); break;
            case "GetMotorChannelMode": { int port = in.get(); set(r, "mode", h.mode[port]); set(r, "floatAtZero", h.floats[port]); break; }
            case "GetServoPulseWidth": set(r, "pulseWidth", (short) h.servoUs[in.get()]); break;
            case "GetServoEnable": set(r, "enabled", (byte) (h.servoOn[in.get()] ? 1 : 0)); break;
            case "I2cWriteStatusQuery": case "GetModuleStatus": break; // all zeros = fine
            case "I2cReadStatusQuery": set(r, "payload", new byte[0]); break; // command() packs it: the SDK's own packing can't
            default: if (guessed.add(name)) System.out.println("  pretend hub answered " + name + " with zeros, check Hubs.java");
        }
        return r;
    }

    private static LynxMessage nack(Hub h, LynxNack.StandardReasonCode why) { return new LynxNack(h.module, why); }

    /** A hub that hears nothing for 2.5 s turns its own motors off. */
    void failsafe() {
        for (String n : expansion.motorName) if (n != null) world.motor.get(n)[0] = 0;
    }

    private void motor(Hub h, int port) {
        if (h.motorName[port] == null) return;
        world.motor.get(h.motorName[port])[0] = h.motorOn[port] ? h.power[port] * mounted(h.motorName[port]) : 0;
    }

    private void servo(Hub h, int port) {
        if (h.servoName[port] == null) return;
        if (h.servoOn[port]) world.servo.put(h.servoName[port], (h.servoUs[port] - 500) / 2000);
        else world.servo.remove(h.servoName[port]);
    }

    /** The answer the SDK expects for this command, all zeros. */
    private static LynxMessage blank(Hub h, LynxMessage msg) {
        try {
            if (msg.getClass().getSimpleName().equals("LynxI2cReadStatusQueryCommand"))
                return (LynxMessage) Class.forName("com.qualcomm.hardware.lynx.commands.core.LynxI2cReadStatusQueryResponse")
                        .getConstructor(com.qualcomm.hardware.lynx.LynxModuleIntf.class, int.class).newInstance(h.module, h.i2cAnswer.length);
            Field f = LynxModule.class.getDeclaredField("responseClasses");
            f.setAccessible(true);
            Object entry = ((Map<?, ?>) f.get(null)).get(msg.getClass());
            Class<?> type;
            if (entry != null) {
                Field c = entry.getClass().getDeclaredField("clazz");
                c.setAccessible(true);
                type = (Class<?>) c.get(entry);
            } else type = Class.forName(msg.getClass().getName().replaceAll("Command$", "Response"));
            java.lang.reflect.Constructor<?> k = type.getDeclaredConstructors()[0];
            k.setAccessible(true);
            return (LynxMessage) k.newInstance(h.module);
        } catch (ReflectiveOperationException e) { throw new RuntimeException("no answer for " + msg.getClass(), e); }
    }

    private static void set(Object o, String field, Object value) {
        try {
            Field f = o.getClass().getDeclaredField(field);
            f.setAccessible(true);
            f.set(o, value);
        } catch (ReflectiveOperationException e) { throw new RuntimeException(e); }
    }

    /** The goBILDA Pinpoint, register by register. */
    private class PinpointChip {
        private int reads = 0;

        boolean answers() {
            return !(world.fault.equals("pinpoint0") && reads % 70 == 69 && ++reads > 0) && !world.faulty("pinpointDead");
        }

        byte[] read(int register, int count) {
            ByteBuffer b = ByteBuffer.allocate(Math.max(count, 64)).order(ByteOrder.LITTLE_ENDIAN);
            double mm = 25.4;
            if (register == 18) { // bulk: status, loop time, encoders, position, speed
                reads++;
                loop();
                b.putInt(1).putInt(500).putInt(0).putInt(0);
                boolean right = world.podsRight(); // the usual case, and tests that move the robot by hand
                double c = Math.cos(world.h), s = Math.sin(world.h);
                b.putFloat((float) ((right ? world.x : world.mx) * mm)).putFloat((float) ((right ? world.y : world.my) * mm)).putFloat((float) world.h);
                b.putFloat((float) ((right ? world.velX() : world.mf * c - world.ml * s) * mm));
                b.putFloat((float) ((right ? world.velY() : world.mf * s + world.ml * c) * mm)).putFloat((float) world.w);
                world.onStep.run();
            } else if (register == 1 || register == 2) b.putInt(register == 2 ? 2 : 1);
            else if (register == 3) b.putInt(1);
            return java.util.Arrays.copyOf(b.array(), count);
        }

        void write(byte[] data) {
            ByteBuffer b = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
            int register = b.get();
            if (register == 8) world.x = world.mx = b.getFloat() / 25.4;
            else if (register == 9) world.y = world.my = b.getFloat() / 25.4;
            else if (register == 10) world.h = b.getFloat();
        }
    }
}
