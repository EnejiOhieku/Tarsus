"""Photos and videos from the robot's camera. The robot sends single JPEG pictures; a photo is one of them, untouched.

Videos: on Android the phone's own encoder makes an MP4 in the gallery. On a computer the pictures go into an AVI file as they are,
and ffmpeg, if there is one, makes an MP4 of it. There is no sound: the robot has no microphone.
"""
import os, pathlib, shutil, struct, subprocess, threading, time

LONGEST, LARGEST = 1800, 1_000_000_000          # s, bytes: then a video ends by itself


def size(jpeg):
    """width, height; ValueError if it is not a whole JPEG"""
    if jpeg[:2] != b'\xff\xd8': raise ValueError('not a picture')
    i = 2
    while i + 9 < len(jpeg) and jpeg[i] == 255:
        kind, n = jpeg[i + 1], int.from_bytes(jpeg[i + 2:i + 4], 'big')
        if kind in (0xC0, 0xC1, 0xC2): return int.from_bytes(jpeg[i + 7:i + 9], 'big'), int.from_bytes(jpeg[i + 5:i + 7], 'big')
        i += 2 + n
    raise ValueError('not a picture')


def name(end): return time.strftime('Tarsus %Y-%m-%d %H.%M.%S') + end


def free(folder, end):
    """a file name that is not taken"""
    folder.mkdir(parents=True, exist_ok=True); first = name(''); n = 1; f = folder / (first + end)
    while f.exists(): n += 1; f = folder / f'{first} {n}{end}'
    return f


class Avi:
    """Motion JPEG. The speed is written at the end, from how long it really took"""
    def __init__(s, path): s.path, s.f, s.index, s.wh, s.largest = path, open(path, 'wb'), [], None, 0; s.f.write(bytes(224)); s.lock = threading.Lock()

    def add(s, jpeg):
        wh = size(jpeg)
        with s.lock:
            if s.f.closed or s.wh not in (None, wh): return False           # the size was changed on the way: one file has one size
            s.wh = wh; s.index.append((s.f.tell() - 220, len(jpeg))); s.f.write(b'00dc' + struct.pack('<I', len(jpeg)) + jpeg + b'\0' * (len(jpeg) % 2)); s.largest = max(s.largest, len(jpeg)); return True

    def close(s, seconds):
        with s.lock:
            n, (w, h) = len(s.index), s.wh or (0, 0); us = max(1, round(1e6 * seconds / max(1, n))); end = s.f.tell(); s.f.write(b'idx1' + struct.pack('<I', 16 * n) + b''.join(b'00dc' + struct.pack('<III', 16, at, k) for at, k in s.index)); total = s.f.tell()
            main = struct.pack('<14I', us, 0, 0, 0x10, n, 0, 1, s.largest, w, h, 0, 0, 0, 0); stream = b'vidsMJPG' + struct.pack('<IHHIIIIIIII4H', 0, 0, 0, 0, us, 1_000_000, 0, n, s.largest, 0xFFFFFFFF, 0, 0, 0, w, h); form = struct.pack('<IiiHH4sIiiII', 40, w, h, 1, 24, b'MJPG', 3 * w * h, 0, 0, 0, 0)
            chunk = lambda k, d: k + struct.pack('<I', len(d)) + d; strl = chunk(b'LIST', b'strl' + chunk(b'strh', stream) + chunk(b'strf', form)); head = b'RIFF' + struct.pack('<I', total - 8) + b'AVI ' + chunk(b'LIST', b'hdrl' + chunk(b'avih', main) + strl) + b'LIST' + struct.pack('<I', end - 220) + b'movi'
            assert len(head) == 224, len(head); s.f.seek(0); s.f.write(head); s.f.close()


class Camera:
    """photo() and start() / stop(). show(jpeg) gets every picture, from any thread. phone: android_parts, on a phone"""
    def __init__(s, folder=None, phone=None): s.folder, s.phone, s.film, s.newest, s.seen, s.lock, s.ended = pathlib.Path(folder or pathlib.Path.home() / 'Pictures' / 'Tarsus'), phone, None, None, 0., threading.RLock(), None; s.took = None          # took(jpeg) hears of every photo

    def show(s, jpeg):
        s.newest, s.seen = jpeg, time.monotonic()
        with s.lock:
            if not s.film: return
            try:
                if s.film.add(jpeg): s.count += 1; s.bytes += len(jpeg)
            except ValueError: return               # a damaged picture
            except Exception as e: print('video:', e); s.broken = str(e)
            if s.broken or s.seconds() > LONGEST or s.bytes > LARGEST: threading.Thread(target=s._over, daemon=True).start()
    def _over(s):
        try: where = s.stop()
        except (ValueError, OSError) as e: where = str(e)
        s.ended and s.ended(where)

    def photo(s):
        """saves the newest picture; returns where. ValueError with a reason if there is none"""
        if not s.newest or time.monotonic() - s.seen > 1.5: raise ValueError('There is no picture from the robot now')
        j = s.newest; size(j); s.took and s.took(j)
        if s.phone: s.phone.to_gallery(name('.jpg'), 'image/jpeg', data=j); return 'the gallery, in Tarsus'
        f = free(s.folder, '.jpg'); f.write_bytes(j); return str(f)

    @property
    def filming(s): return s.film is not None
    def seconds(s): return time.monotonic() - s.began if s.film else 0.

    def start(s):
        with s.lock:
            if s.film: raise ValueError('It is recording already')
            if not s.newest or time.monotonic() - s.seen > 1.5: raise ValueError('There is no picture from the robot now')
            s.count = s.bytes = 0; s.broken = ''; s.film = s.phone.Recorder(*size(s.newest)) if s.phone else Avi(free(s.folder, '.avi')); s.began = time.monotonic()

    def stop(s):
        """ends the video; returns where it is. Takes a moment"""
        with s.lock:
            film, took = s.film, s.seconds(); s.film = None
            if not film: raise ValueError('It is not recording')
            count = s.count
        film.close(took)
        if not count: os.path.exists(film.path) and os.remove(film.path); raise ValueError('No pictures came, so there is no video')
        if s.phone: s.phone.to_gallery(name('.mp4'), 'video/mp4', path=film.path); os.remove(film.path); return 'the gallery, in Tarsus'
        exe = shutil.which('ffmpeg')
        if exe:
            new = film.path.with_suffix('.mp4'); r = subprocess.run([exe, '-n', '-loglevel', 'error', '-i', str(film.path), '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(new)], stdin=subprocess.DEVNULL, capture_output=True)
            if r.returncode == 0 and new.exists() and new.stat().st_size: film.path.unlink(); return str(new)
            new.exists() and new.unlink()
        return str(film.path)
