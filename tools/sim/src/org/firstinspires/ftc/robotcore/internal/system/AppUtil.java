package org.firstinspires.ftc.robotcore.internal.system;

import android.app.Application;

import org.firstinspires.ftc.robotcore.internal.ui.UILocation;

import java.io.File;

/** Stand-in for the SDK's app helper: the parts the hub code asks for. The real one needs a whole Android app. */
public class AppUtil {
    public static class DialogContext { }
    public static final File ROOT_FOLDER = new File(System.getProperty("java.io.tmpdir"), "biobuzz-sim/sdcard");
    public static final File FIRST_FOLDER = new File(ROOT_FOLDER, "FIRST"), LOG_FOLDER = ROOT_FOLDER, MATCH_LOG_FOLDER = new File(FIRST_FOLDER, "matchlogs");
    private static final AppUtil IT = new AppUtil();
    private static final Application APP = new Application();
    public static AppUtil getInstance() { return IT; }
    public static Application getDefContext() { return APP; }
    public Application getApplication() { return APP; }
    public String getApplicationId() { return "sim"; }
    public long getWallClockTime() { return System.currentTimeMillis(); }
    public boolean isDriverStation() { return false; }
    public boolean isRobotController() { return true; }
    public void exitApplication(int code) { throw new IllegalStateException("the app asked to quit, code " + code); }
    public DialogContext showAlertDialog(UILocation where, String title, String message) { System.err.println(title + ": " + message); return null; }
    public void showToast(UILocation where, String message) { System.err.println(message); }
}
