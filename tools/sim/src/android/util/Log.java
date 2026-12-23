package android.util;

/** Stand-in for Android's log, so robot code runs on a laptop. Keeps warnings and errors, drops the rest. */
public final class Log {
    public static final int VERBOSE = 2, DEBUG = 3, INFO = 4, WARN = 5, ERROR = 6, ASSERT = 7;
    private static int show(String level, String tag, String msg) {
        if (System.getProperty("log") != null) System.err.println(level + "/" + tag + ": " + msg);
        return 0;
    }
    public static int v(String t, String m) { return 0; }
    public static int d(String t, String m) { return 0; }
    public static int i(String t, String m) { return 0; }
    public static int w(String t, String m) { return show("W", t, m); }
    public static int w(String t, String m, Throwable e) { return show("W", t, m + " " + e); }
    public static int e(String t, String m) { return show("E", t, m); }
    public static int e(String t, String m, Throwable e) { return show("E", t, m + " " + e); }
    public static int println(int p, String t, String m) { return p >= WARN || "all".equals(System.getProperty("log")) ? show(String.valueOf(p), t, m) : 0; }
    public static boolean isLoggable(String t, int l) { return false; }
    public static String getStackTraceString(Throwable e) { return String.valueOf(e); }
}
