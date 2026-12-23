package com.acmerobotics.dashboard;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

/** Stand-in for FTC Dashboard: takes packets and drops them. */
public class FtcDashboard {
    private static final FtcDashboard ONE = new FtcDashboard();
    public static FtcDashboard getInstance() { return ONE; }
    public void sendTelemetryPacket(TelemetryPacket p) { }
}
