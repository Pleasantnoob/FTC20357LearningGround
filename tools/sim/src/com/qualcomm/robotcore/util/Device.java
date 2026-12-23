package com.qualcomm.robotcore.util;

/** Stand-in for the SDK's Device, which needs real Android. HardwareMap only asks this one thing. */
public final class Device {
    public static boolean isRevControlHub() { return true; }
}
