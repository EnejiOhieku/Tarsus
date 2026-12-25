"""Photos and videos, without a robot"""
import io, shutil, subprocess, time
import pytest
from PIL import Image
import agent, footage
from test_guide import make, use


def jpeg(c, wh=(320, 240)): b = io.BytesIO(); Image.new('RGB', wh, c).save(b, 'JPEG'); return b.getvalue()


def test_photo_is_the_picture_itself(tmp_path):
    c = footage.Camera(tmp_path / 'new'); j = jpeg('red')
    with pytest.raises(ValueError, match='no picture'): c.photo()
    c.show(j); a, b = c.photo(), c.photo(); assert a != b and open(a, 'rb').read() == j and footage.size(j) == (320, 240)
    c.seen -= 9
    with pytest.raises(ValueError, match='no picture'): c.photo()               # an old one is not passed off as new


@pytest.mark.parametrize('convert', [False, True])
def test_video_plays(tmp_path, monkeypatch, convert):
    if not shutil.which('ffprobe'): pytest.skip('needs ffmpeg to check it')
    if not convert: monkeypatch.setattr(footage.shutil, 'which', lambda _: None)
    c = footage.Camera(tmp_path); c.show(jpeg('red')); c.start()
    with pytest.raises(ValueError, match='already'): c.start()
    for i in range(30): c.show(jpeg((8 * i, 0, 0))); time.sleep(.033)
    c.show(b'broken'); c.show(jpeg('blue', (640, 480))); assert c.filming; f = c.stop(); assert not c.filming and f.endswith('.mp4' if convert else '.avi') and len(list(tmp_path.iterdir())) == 1
    r = subprocess.run([monkeypatch.undo() or shutil.which('ffprobe'), '-v', 'warning', '-count_frames', '-show_entries', 'stream=width,height,nb_read_frames,duration', '-of', 'csv=p=0', f], capture_output=True, text=True); w, h, seconds, n = r.stdout.strip().split(','); assert (int(w), int(h), int(n)) == (320, 240, 30) and .9 < float(seconds) < 1.6 and not [l for l in r.stderr.splitlines() if 'EOI missing' not in l], r.stderr           # it says that of these small JPEGs themselves too
    with pytest.raises(ValueError, match='not recording'): c.stop()


def test_video_without_pictures_leaves_nothing(tmp_path):
    c = footage.Camera(tmp_path); c.show(jpeg('red')); c.start()
    with pytest.raises(ValueError, match='No pictures'): c.stop()
    assert not list(tmp_path.iterdir())


def test_video_ends_by_itself(tmp_path, monkeypatch):
    monkeypatch.setattr(footage, 'LONGEST', .2); out = []; c = footage.Camera(tmp_path); c.ended = out.append; c.show(jpeg('red')); c.start()
    for _ in range(40): c.show(jpeg('red')); time.sleep(.01)
    time.sleep(1); assert len(out) == 1 and not c.filming and len(list(tmp_path.iterdir())) == 1, out


def test_assistant_takes_them(tmp_path):
    c = footage.Camera(tmp_path / 'p'); c.show(jpeg('red')); v, g, a = make(tmp_path, [use('take_photo'), use('video', what='start'), use('video', what='maybe'), use('video', what='stop'), 'ok'], camera=c); a.ask('x')
    said = [q['messages'][-1]['content'] for q in v.asked[1:]]; assert said[0].startswith('Saved in') and said[1] == 'Recording' and 'start or stop' in said[2] and 'No pictures' in said[3]
