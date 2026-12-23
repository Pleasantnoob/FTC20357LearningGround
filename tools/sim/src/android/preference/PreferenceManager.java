package android.preference;

import android.content.Context;
import android.content.SharedPreferences;

import java.lang.reflect.Proxy;

/** Stand-in for Android's class of the same name: nothing is ever saved, so every setting is its default. */
public class PreferenceManager {
    public static SharedPreferences getDefaultSharedPreferences(Context c) {
        return (SharedPreferences) Proxy.newProxyInstance(SharedPreferences.class.getClassLoader(), new Class<?>[]{SharedPreferences.class}, (self, m, a) -> {
            if (m.getName().startsWith("get") && a != null && a.length == 2) return a[1];
            return m.getReturnType() == boolean.class ? (Object) false : null;
        });
    }
}
