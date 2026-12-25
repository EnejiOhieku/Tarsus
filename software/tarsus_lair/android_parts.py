"""What only a phone needs. Call all of it from the app's main thread: from others Android does not find the app's own classes."""
import json, os, time
_lock = None
SERVICE = 'com.enejiohieku.tarsus.tarsuslair.ServiceRouter'     # package.domain, package.name, and the service's name in buildozer.spec


def _context():
    from jnius import autoclass
    return autoclass('org.kivy.android.PythonService').mService or autoclass('org.kivy.android.PythonActivity').mActivity


def full_screen(then):
    """hides the status and navigation bars, and uses the strip beside the camera too. A swipe from the edge shows the bars for a
    moment. then(left, right): pixels to keep free of buttons because the camera is there"""
    from android.runnable import run_on_ui_thread
    from jnius import autoclass
    window, sdk = autoclass('org.kivy.android.PythonActivity').mActivity.getWindow(), autoclass('android.os.Build$VERSION').SDK_INT
    HIDE = 0x1706           # stable layout under both bars, both hidden, back to hidden after a swipe

    @run_on_ui_thread
    def hide():
        if sdk >= 28: a = window.getAttributes(); a.layoutInDisplayCutoutMode = 1; window.setAttributes(a)      # 1: short edges, where the camera is
        view = window.getDecorView(); view.setSystemUiVisibility(HIDE)
        if sdk >= 28:
            insets = view.getRootWindowInsets(); hole = insets.getDisplayCutout() if insets else None
            if hole: then(hole.getSafeInsetLeft(), hole.getSafeInsetRight())
    hide()


def choose_file(then, most):
    """opens Android's own file chooser. then(name, bytes), or then(None, None) if nothing was chosen. Needs no permission"""
    from android import activity
    from jnius import autoclass, cast
    Intent = autoclass('android.content.Intent'); here = autoclass('org.kivy.android.PythonActivity').mActivity; CODE = 7447

    def result(code, how, intent):
        if code != CODE: return
        activity.unbind(on_activity_result=result)
        if how != -1 or not intent: then(None, None); return
        try:
            uri, files = intent.getData(), here.getContentResolver(); name = 'a file'
            c = files.query(uri, None, None, None, None)
            if c:
                k = c.getColumnIndex('_display_name')
                if c.moveToFirst() and k >= 0: name = c.getString(k)
                c.close()
            with os.fdopen(files.openFileDescriptor(uri, 'r').detachFd(), 'rb') as f: then(name, f.read(most + 1))
        except Exception as e: print('file:', e); then('', b'')
    activity.bind(on_activity_result=result); i = Intent('android.intent.action.OPEN_DOCUMENT'); i.addCategory('android.intent.category.OPENABLE'); i.setType('*/*'); here.startActivityForResult(i, CODE)


def allow_multicast():
    """Android drops multicast unless an app holds this lock. Routers are found by multicast"""
    global _lock
    if _lock: return
    from jnius import autoclass, cast
    wifi = cast('android.net.wifi.WifiManager', _context().getApplicationContext().getSystemService(autoclass('android.content.Context').WIFI_SERVICE))
    _lock = wifi.createMulticastLock('tarsus_lair'); _lock.setReferenceCounted(False); _lock.acquire()


def start_router(partner='', join=True):
    """in a foreground service, so that it lives on when the screen is off"""
    from jnius import autoclass
    autoclass(SERVICE).start(autoclass('org.kivy.android.PythonActivity').mActivity, json.dumps([partner, join]))


def stop_router():
    from jnius import autoclass
    autoclass(SERVICE).stop(autoclass('org.kivy.android.PythonActivity').mActivity)


class Motion:
    """The phone's attitude, 50 times a second while started. Needs no permission"""
    def __init__(s):
        from jnius import PythonJavaClass, autoclass, cast, java_method
        import tilt
        s.newest, s.on = None, False; s.activity = autoclass('org.kivy.android.PythonActivity').mActivity
        s.manager = cast('android.hardware.SensorManager', s.activity.getSystemService(autoclass('android.content.Context').SENSOR_SERVICE))
        s.sensor = s.manager.getDefaultSensor(15); s.has_yaw = s.sensor is not None                  # game rotation vector: gyro and accelerometer, no compass, so magnets do not matter
        if not s.sensor: s.sensor = s.manager.getDefaultSensor(9) or s.manager.getDefaultSensor(1)   # gravity, or the plain accelerometer
        if not s.sensor: raise RuntimeError('no motion sensor')

        class Listener(PythonJavaClass):
            __javainterfaces__ = ['android/hardware/SensorEventListener']

            @java_method('(Landroid/hardware/SensorEvent;)V')
            def onSensorChanged(_, event):
                v = list(event.values); s.newest = time.monotonic(), tilt.from_quaternion(*v[:4]) if s.has_yaw else tilt.from_gravity(v[:3], s.right())

            @java_method('(Landroid/hardware/Sensor;I)V')
            def onAccuracyChanged(_, sensor, accuracy): pass
        s.listener = Listener(); s.edge = tilt.RIGHT; s.turned = 1

    def right(s): return s.edge[s.turned]
    def start(s):
        if s.on: return
        s.turned = s.activity.getWindowManager().getDefaultDisplay().getRotation(); s.newest = None; s.on = bool(s.manager.registerListener(s.listener, s.sensor, 1))
        if not s.on: raise RuntimeError('the motion sensor did not start')
    def stop(s):
        if s.on: s.manager.unregisterListener(s.listener); s.on = False
    def read(s):
        """the newest attitude, or None if there is no fresh one"""
        n = s.newest; return n[1] if s.on and n and time.monotonic() - n[0] < .3 else None
