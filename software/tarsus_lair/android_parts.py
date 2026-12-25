"""What only a phone needs. Call all of it from the app's main thread: from others Android does not find the app's own classes."""
import json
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
