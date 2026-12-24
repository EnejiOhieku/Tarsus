"""What only a phone needs. Not tested on a phone yet."""
import json
_lock = None
SERVICE = 'com.enejiohieku.tarsus.tarsuslair.ServiceRouter'     # package.domain, package.name, and the service's name in buildozer.spec


def _context():
    from jnius import autoclass
    return autoclass('org.kivy.android.PythonService').mService or autoclass('org.kivy.android.PythonActivity').mActivity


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
