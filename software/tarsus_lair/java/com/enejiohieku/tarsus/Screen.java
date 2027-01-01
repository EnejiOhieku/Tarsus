package com.enejiohieku.tarsus;

import android.app.Activity;
import android.content.Context;
import android.graphics.Rect;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.os.Looper;
import android.os.SystemClock;
import android.view.DisplayCutout;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowManager;
import android.view.inputmethod.InputMethodManager;
import java.util.Collections;

/**
 * What must run on Android's own threads. It is Java, because Python there would have to wait for the rest of the app's Python.
 * Meanwhile Android could not deliver touches, and after 5 s it closes such an app. Python only calls and reads.
 */
public class Screen {
    /** pixels at the left and right that the phone's camera takes */
    public static volatile int left = 0, right = 0;

    /** hides the status and navigation bars. A swipe shows them for a moment, and swipes from the edges belong to the app */
    public static void fill(final Activity activity) {
        activity.runOnUiThread(new Runnable() {
            @Override public void run() {
                View view = activity.getWindow().getDecorView();
                if (Build.VERSION.SDK_INT >= 28) {
                    WindowManager.LayoutParams a = activity.getWindow().getAttributes();
                    a.layoutInDisplayCutoutMode = WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
                    activity.getWindow().setAttributes(a);
                }
                // the app makes room for the keyboard itself, see main.py. Android's own ways do nothing in full screen
                activity.getWindow().setSoftInputMode(WindowManager.LayoutParams.SOFT_INPUT_ADJUST_NOTHING);
                view.setSystemUiVisibility(View.SYSTEM_UI_FLAG_LAYOUT_STABLE | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
                    | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_FULLSCREEN | View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY);
                if (Build.VERSION.SDK_INT >= 28) {
                    WindowInsets insets = view.getRootWindowInsets();
                    DisplayCutout hole = insets == null ? null : insets.getDisplayCutout();
                    left = hole == null ? 0 : hole.getSafeInsetLeft();
                    right = hole == null ? 0 : hole.getSafeInsetRight();
                }
                // else a swipe from an edge, where the side bar and Stop are, would mean "back"
                if (Build.VERSION.SDK_INT >= 29) view.setSystemGestureExclusionRects(Collections.singletonList(new Rect(0, 0, view.getWidth(), view.getHeight())));
            }
        });
    }

    /** pixels that the keyboard covers, from the lower edge */
    public static volatile int covered = 0;
    private static final Handler ui = new Handler(Looper.getMainLooper());
    private static volatile boolean wanted = false;
    private static int tries = 0, up = 0;
    private static Runnable watch;

    /** wanted: asks for the keyboard until it is up, because Android drops a request that comes before the field has the focus. Then watches its height */
    public static void keyboard(final Activity activity, final boolean on) {
        ui.post(new Runnable() {
            @Override public void run() {
                if (watch != null) ui.removeCallbacks(watch);
                wanted = on;
                tries = up = 0;
                if (!on) { covered = 0; return; }
                watch = new Runnable() {
                    @Override public void run() {
                        if (!wanted) return;
                        covered = height(activity);
                        up = covered > 0 ? up + 1 : 0;
                        if (up >= 5) tries = 100;           // it is up. If it goes from now on, the person closed it. Before, it may be the one of the last field on its way out
                        else if (up == 0 && tries < 12 && tries++ % 2 == 1) show(activity);
                        ui.postDelayed(this, tries < 12 || tries == 100 ? 100 : 250);
                    }
                };
                ui.postDelayed(watch, 80);
            }
        });
    }

    /** asks once, without looking whether it is up already. Then Android does nothing */
    public static void again(final Activity activity) {
        ui.post(new Runnable() { @Override public void run() { show(activity); } });
    }

    private static void show(Activity activity) {
        View field = activity.getCurrentFocus();
        if (field != null) ((InputMethodManager) activity.getSystemService(Context.INPUT_METHOD_SERVICE)).showSoftInput(field, 0);
    }

    private static int height(Activity activity) {
        View view = activity.getWindow().getDecorView();
        if (Build.VERSION.SDK_INT >= 30) {
            WindowInsets insets = view.getRootWindowInsets();
            return insets == null || !insets.isVisible(WindowInsets.Type.ime()) ? 0 : insets.getInsets(WindowInsets.Type.ime()).bottom;
        }
        try {                   // before Android 11 only the keyboard's own service knows
            Object manager = activity.getSystemService(Context.INPUT_METHOD_SERVICE);
            return (Integer) InputMethodManager.class.getMethod("getInputMethodWindowVisibleHeight").invoke(manager);
        } catch (Exception e) {
            Rect seen = new Rect();
            view.getWindowVisibleDisplayFrame(seen);
            return Math.max(0, view.getHeight() - seen.bottom);
        }
    }

    private static HandlerThread thread;
    private static SensorManager manager;
    private static Sensor sensor;
    private static volatile float[] newest;
    private static volatile long when;
    private static final SensorEventListener listener = new SensorEventListener() {
        @Override public void onSensorChanged(SensorEvent e) { newest = e.values.clone(); when = SystemClock.elapsedRealtime(); }
        @Override public void onAccuracyChanged(Sensor s, int accuracy) { }
    };

    /** the type of the motion sensor there is, or 0: 15 gyro and accelerometer without compass, 9 gravity, 1 plain accelerometer */
    public static synchronized int motion(Context context) {
        if (sensor == null) {
            manager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
            for (int type : new int[] {Sensor.TYPE_GAME_ROTATION_VECTOR, Sensor.TYPE_GRAVITY, Sensor.TYPE_ACCELEROMETER}) if (sensor == null) sensor = manager.getDefaultSensor(type);
        }
        return sensor == null ? 0 : sensor.getType();
    }

    /** 50 values a second from now on */
    public static synchronized boolean start() {
        if (thread == null) { thread = new HandlerThread("motion"); thread.start(); }
        newest = null;
        return manager.registerListener(listener, sensor, SensorManager.SENSOR_DELAY_GAME, new Handler(thread.getLooper()));
    }

    public static synchronized void stop() { if (manager != null) manager.unregisterListener(listener); newest = null; }

    /** the newest values, or null if they are older than 0.3 s */
    public static float[] read() { float[] v = newest; return v != null && SystemClock.elapsedRealtime() - when < 300 ? v : null; }
}
