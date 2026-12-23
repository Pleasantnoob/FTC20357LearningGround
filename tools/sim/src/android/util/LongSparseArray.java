package android.util;

import java.util.TreeMap;

/** Stand-in for Android's class of the same name, just the parts the FTC SDK uses. */
public class LongSparseArray<E> {
    private final TreeMap<Long, E> map = new TreeMap<>();
    public LongSparseArray() { }
    public LongSparseArray(int size) { }
    public E get(long key) { return map.get(key); }
    public E get(long key, E other) { return map.getOrDefault(key, other); }
    public void put(long key, E value) { map.put(key, value); }
    public void append(long key, E value) { map.put(key, value); }
    public void remove(long key) { map.remove(key); }
    public void delete(long key) { map.remove(key); }
    public void clear() { map.clear(); }
    public int size() { return map.size(); }
    public long keyAt(int i) { return (Long) map.keySet().toArray()[i]; }
    @SuppressWarnings("unchecked") public E valueAt(int i) { return (E) map.values().toArray()[i]; }
}
