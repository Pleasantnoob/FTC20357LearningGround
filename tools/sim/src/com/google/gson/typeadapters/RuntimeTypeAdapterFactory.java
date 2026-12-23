package com.google.gson.typeadapters;

import com.google.gson.Gson;
import com.google.gson.TypeAdapter;
import com.google.gson.TypeAdapterFactory;
import com.google.gson.reflect.TypeToken;

/** Stand-in: the SDK sets one up at startup but nothing in a run uses it. */
public final class RuntimeTypeAdapterFactory<T> implements TypeAdapterFactory {
    public static <T> RuntimeTypeAdapterFactory<T> of(Class<T> base, String field) { return new RuntimeTypeAdapterFactory<>(); }
    public static <T> RuntimeTypeAdapterFactory<T> of(Class<T> base) { return new RuntimeTypeAdapterFactory<>(); }
    public RuntimeTypeAdapterFactory<T> registerSubtype(Class<? extends T> type, String label) { return this; }
    public RuntimeTypeAdapterFactory<T> registerSubtype(Class<? extends T> type) { return this; }
    @Override public <R> TypeAdapter<R> create(Gson gson, TypeToken<R> type) { return null; }
}
