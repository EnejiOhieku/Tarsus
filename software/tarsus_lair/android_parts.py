"""What only a phone needs. Call all of it from the app's main thread: from others Android does not find the app's own classes."""
import json, os, time
_lock = _awake = None
SERVICE = 'com.enejiohieku.tarsus.tarsuslair.ServiceRouter'     # package.domain, package.name, and the service's name in buildozer.spec


def _context():
    from jnius import autoclass
    return autoclass('org.kivy.android.PythonService').mService or autoclass('org.kivy.android.PythonActivity').mActivity


def _screen():
    """java/.../Screen.java: what must run on Android's own threads. No Python there, or Android closes the app when Python is busy"""
    from jnius import autoclass
    return autoclass('com.enejiohieku.tarsus.Screen')


def full_screen():
    """hides the status and navigation bars, uses the strip beside the camera too, and keeps swipes from the edges for the app"""
    from jnius import autoclass
    _screen().fill(autoclass('org.kivy.android.PythonActivity').mActivity)
def keyboard(on):
    """on: brings it up for the field that was just tapped, and tries again until it is there. Android sometimes ignores the first request"""
    from jnius import autoclass
    _screen().keyboard(autoclass('org.kivy.android.PythonActivity').mActivity, on)
def keyboard_again():
    """for a field that has it, in case the phone is wrong about its height"""
    from jnius import autoclass
    _screen().again(autoclass('org.kivy.android.PythonActivity').mActivity)
def keyboard_height(): return _screen().covered            # pixels from the lower edge


def camera_space():
    """pixels to keep free of buttons at the left and right because the camera is there. Known a moment after full_screen"""
    s = _screen(); return [s.left, s.right]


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


def _wifi():
    from jnius import autoclass, cast
    return cast('android.net.wifi.WifiManager', _context().getApplicationContext().getSystemService(autoclass('android.content.Context').WIFI_SERVICE))


def quick_wifi():
    """keeps the phone's Wi-Fi from dozing between packets, which holds messages back for up to 0.3 s. It counts while the app is in front"""
    global _awake
    if _awake: return
    from jnius import autoclass
    _awake = _wifi().createWifiLock(4 if autoclass('android.os.Build$VERSION').SDK_INT >= 29 else 3, 'tarsus_lair'); _awake.setReferenceCounted(False); _awake.acquire()         # low latency, or before Android 10 high performance


def allow_multicast():
    """Android drops multicast unless an app holds this lock. Routers are found by multicast"""
    global _lock
    if _lock: return
    _lock = _wifi().createMulticastLock('tarsus_lair'); _lock.setReferenceCounted(False); _lock.acquire()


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
        from jnius import autoclass
        import tilt
        s.activity = autoclass('org.kivy.android.PythonActivity').mActivity; s.screen = _screen(); s.tilt, s.on, kind = tilt, False, s.screen.motion(s.activity)
        if not kind: raise RuntimeError('no motion sensor')
        s.has_yaw = kind == 15; s.turned = 1

    def right(s): return s.tilt.RIGHT[s.turned]
    def start(s):
        if s.on: return
        s.turned = s.activity.getWindowManager().getDefaultDisplay().getRotation(); s.on = bool(s.screen.start())
        if not s.on: raise RuntimeError('the motion sensor did not start')
    def stop(s):
        if s.on: s.screen.stop(); s.on = False
    def read(s):
        """the newest attitude, or None if there is no fresh one"""
        v = s.screen.read() if s.on else None
        return None if v is None else s.tilt.from_quaternion(*v[:4]) if s.has_yaw else s.tilt.from_gravity(v[:3], s.right())


# photos and videos. Only Android's own classes, so any thread may call these
def to_gallery(name, kind, data=None, path=None):
    """copies a photo or a video into the phone's gallery, into an album called Tarsus. Android 10 and newer need no permission for it"""
    from jnius import autoclass
    video = kind.startswith('video'); files = _context().getContentResolver(); sdk = autoclass('android.os.Build$VERSION').SDK_INT
    if sdk < 29: raise ValueError('Saving to the gallery needs Android 10 or newer')
    v = autoclass('android.content.ContentValues')(); text = autoclass('java.lang.String'); v.put('_display_name', text(name)); v.put('mime_type', text(kind)); v.put('relative_path', text(('Movies' if video else 'Pictures') + '/Tarsus'))
    uri = files.insert(autoclass('android.provider.MediaStore$Video$Media' if video else 'android.provider.MediaStore$Images$Media').EXTERNAL_CONTENT_URI, v)
    if not uri: raise ValueError('The gallery did not take it')
    try:
        with os.fdopen(files.openFileDescriptor(uri, 'w').detachFd(), 'wb') as out:
            if data is not None: out.write(data)
            else:
                with open(path, 'rb') as f:
                    while part := f.read(1 << 20): out.write(part)
    except Exception: files.delete(uri, None, None); raise


def to_downloads(name, kind, data):
    """writes a file into Downloads, in a folder called Tarsus. Returns its address, for open_file"""
    from jnius import autoclass
    files = _context().getContentResolver(); text = autoclass('java.lang.String')
    if autoclass('android.os.Build$VERSION').SDK_INT < 29: raise ValueError('Saving a report needs Android 10 or newer')
    v = autoclass('android.content.ContentValues')(); [v.put(k, text(t)) for k, t in (('_display_name', name), ('mime_type', kind), ('relative_path', 'Download/Tarsus'))]; uri = files.insert(autoclass('android.provider.MediaStore$Downloads').EXTERNAL_CONTENT_URI, v)
    if not uri: raise ValueError('The phone did not take the file')
    try:
        with os.fdopen(files.openFileDescriptor(uri, 'w').detachFd(), 'wb') as out: out.write(data)
    except Exception: files.delete(uri, None, None); raise
    return uri.toString()


def open_file(address, kind):
    """shows a file of to_downloads in the browser, or asks which app shall do it"""
    from jnius import autoclass
    Intent = autoclass('android.content.Intent'); i = Intent('android.intent.action.VIEW'); i.setDataAndType(autoclass('android.net.Uri').parse(address), kind); i.addFlags(1); autoclass('org.kivy.android.PythonActivity').mActivity.startActivity(i)           # 1: may read it


class Recorder:
    """the phone's own video encoder. Every picture is drawn on its surface, and it keeps the time"""
    def __init__(s, w, h):
        from jnius import autoclass
        s.path = os.path.join(_context().getCacheDir().getAbsolutePath(), 'video.mp4'); s.bitmaps, Rect = autoclass('android.graphics.BitmapFactory'), autoclass('android.graphics.Rect'); s.all = Rect(0, 0, w, h); s.drawn = 0
        r = s.r = autoclass('android.media.MediaRecorder')(); r.setVideoSource(2); r.setOutputFormat(2); r.setOutputFile(s.path); r.setVideoEncoder(2); r.setVideoSize(w, h); r.setVideoFrameRate(30); r.setVideoEncodingBitRate(max(2_000_000, 5 * w * h)); r.prepare(); s.surface = r.getSurface(); r.start()       # surface, MPEG-4, H.264

    def add(s, jpeg):
        b = s.bitmaps.decodeByteArray(jpeg, 0, len(jpeg))
        if not b: return False
        c = s.surface.lockHardwareCanvas()
        try: c.drawBitmap(b, None, s.all, None)
        finally: s.surface.unlockCanvasAndPost(c); b.recycle()
        s.drawn += 1; return True

    def close(s, seconds):
        try: s.drawn and s.r.stop()
        finally: s.r.release()


# why Android closed the app
WHY = {2: 'was ended by a signal', 3: 'Android needed the memory', 4: 'crashed in Java', 5: 'crashed in native code', 6: 'did not answer, so Android closed it', 7: 'could not start', 9: 'used too much', 12: 'something it needs ended'}

def last_exits(since):
    """[(time in s, title, details)] of the times the app ended badly after since. Android 11 and newer"""
    import re
    from jnius import autoclass, cast
    if autoclass('android.os.Build$VERSION').SDK_INT < 30: return []
    here = _context(); found = cast('android.app.ActivityManager', here.getSystemService('activity')).getHistoricalProcessExitReasons(None, 0, 8); out = []
    for i in range(found.size()):
        x = cast('android.app.ApplicationExitInfo', found.get(i)); at, why = x.getTimestamp() / 1000, x.getReason()
        if at <= since or why not in WHY: continue
        more = f'{x.getProcessName()}: {x.getDescription()} (status {x.getStatus()}, {x.getPss() // 1024} MB)'
        try:
            stream = x.getTraceInputStream()
            if stream:
                text = autoclass('java.util.Scanner')(stream, 'ISO-8859-1').useDelimiter('\\A').next(); stream.close()
                if why == 6: text = '\n\n'.join(p[:1800] for p in text.split('\n\n') if p.startswith(('"main"', '"SDLThread"')))
                else: text = '\n'.join(t for t in re.findall(r'[\x20-\x7e]{5,}', text)[:150])            # a native crash is not plain text: only its words
                more += '\n' + text[:5000]
        except Exception as e: more += f'\n(no trace: {e})'
        out.append((at, f'The app {WHY[why]}' if ' ' in WHY[why] and not WHY[why].startswith('Android') else WHY[why], more))
    return sorted(out)


def share(title, text):
    """Android's own list of places to send it to"""
    from jnius import autoclass, cast
    Intent, Text = autoclass('android.content.Intent'), autoclass('java.lang.String'); i = Intent('android.intent.action.SEND'); i.setType('text/plain'); i.putExtra('android.intent.extra.SUBJECT', Text(title)); i.putExtra('android.intent.extra.TEXT', Text(text))
    autoclass('org.kivy.android.PythonActivity').mActivity.startActivity(Intent.createChooser(i, cast('java.lang.CharSequence', Text(title))))
