"""Keeps what went wrong, so that the person can share it: errors in the app, and moments when it froze. On a phone, Android also
tells why it closed the last time, see android_parts.last_exits. Nothing leaves the device by itself.
"""
import json, sys, threading, time, traceback

MOST, FROZEN = 12000, 4.0           # characters kept; s without a new picture


class Trouble:
    """error(e) and beat() are called by the app; text is the report, or ''"""
    def __init__(s, folder, about=''):
        s.file, s.about, s.lock, s.last, s.main, s.asleep, s.frozen = folder / 'trouble.txt', about, threading.Lock(), time.monotonic(), threading.get_ident(), True, False; s.times = []
        try: s.text = s.file.read_text(errors='replace')
        except OSError: s.text = ''
        threading.Thread(target=s._watch, daemon=True).start()

    def add(s, title, more, secrets=()):
        for k in secrets:
            if k: more = more.replace(k, '(key)')
        with s.lock:
            s.text = f'{time.strftime("%Y-%m-%d %H:%M:%S")}  {title}  [{s.about}]\n{more.strip()[-6000:]}\n\n{s.text}'[:MOST]
            try: s.file.write_text(s.text)
            except OSError as e: print('report:', e)
        print('trouble:', title, more, file=sys.stderr)

    def error(s, e, secrets=()):
        """notes it. False if errors come so fast that going on makes no sense"""
        now = time.monotonic(); s.times = [t for t in s.times if now - t < 5] + [now]
        if len(s.times) in (1, 20): s.add(f'Error: {type(e).__name__}', ''.join(traceback.format_exception(type(e), e, e.__traceback__)), secrets)
        return len(s.times) < 20

    # it counts from the first beat on: starting may take longer
    def beat(s): s.last, s.frozen, s.asleep = time.monotonic(), False, False
    def sleep(s): s.asleep = True
    def _watch(s):
        while True:
            time.sleep(1)
            if s.asleep or s.frozen or time.monotonic() - s.last < FROZEN: continue
            s.frozen = True; f = sys._current_frames().get(s.main); s.add('The screen froze here', ''.join(traceback.format_stack(f)) if f else 'unknown')

    def clear(s):
        with s.lock: s.text = ''; s.file.unlink(missing_ok=True)
