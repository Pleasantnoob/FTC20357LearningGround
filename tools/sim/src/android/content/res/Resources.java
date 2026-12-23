package android.content.res;

/** Stand-in for Android's class of the same name. */
public class Resources {
    public int getIdentifier(String name, String type, String pkg) { return 0; }
    public String getString(int id) { return "text " + id; }
}
