package android.content;

/** Stand-in for Android's Context. Text lookups just say which one was asked for. */
public class Context {
    public String getString(int id) { return "text " + id; }
    public String getString(int id, Object... args) { return "text " + id + " " + java.util.Arrays.toString(args); }
    public String getPackageName() { return "sim"; }
    public android.content.res.Resources getResources() { return new android.content.res.Resources(); }
    public Object getSystemService(String name) { return null; }
}
