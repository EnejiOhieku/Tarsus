"""Tarsus Lair: see through the robot, steer it, stop it, and change its settings. Desktop and Android.

    python3 main.py                              is a Zenoh router, and links to the others on this network
    python3 main.py --router 192.168.1.5:7447    also links to this one, for when it is not found by itself
"""
import argparse, io, json, math, os, pathlib, re, sys, threading, time
import numpy as np
os.environ.setdefault('KIVY_NO_ARGS', '1')
from kivy.app import App
from kivy.base import ExceptionHandler, ExceptionManager
from kivy.clock import Clock, mainthread
from kivy.core.image import Image as CoreImage
from kivy.core.text import Label as CoreLabel, LabelBase
from kivy.core.window import Window
from kivy.factory import Factory
from kivy.graphics import Color, Ellipse, Line, Mesh, Rectangle
from kivy.graphics.texture import Texture
from kivy.lang import Builder
from kivy.metrics import dp, sp
from kivy.properties import BooleanProperty, ListProperty, NumericProperty, ObjectProperty, StringProperty, VariableListProperty
from kivy.uix.behaviors import ButtonBehavior
from kivy.uix.behaviors.focus import FocusBehavior
from kivy.uix.boxlayout import BoxLayout
from kivy.uix.floatlayout import FloatLayout
from kivy.uix.label import Label
from kivy.uix.scrollview import ScrollView
from kivy.uix.textinput import TextInput
from kivy.uix.widget import Widget
from kivy.utils import platform
from kivymd.app import MDApp
from kivymd.uix.menu import MDDropdownMenu
import android_parts as android
import agent, footage, network, nose, places, report, sight, splash, tilt, trouble
from guide import Guide
from ideas import ANYWHERE, IDEAS, INSPECT
from pilot import BOOL, DOUBLE, DOUBLES, EMOTES, FAULTS, GAITS, INT, LOST, NAN, ROS, STRING, Pilot
from rosz import PORT, ZenohLink, own_router

HERE = pathlib.Path(__file__).resolve().parent
VERSION = '0.11.0'          # the same as in buildozer.spec
LabelBase.register('B612', str(HERE / 'fonts/B612-Regular.ttf'), fn_bold=str(HERE / 'fonts/B612-Bold.ttf'))
HIPS = ((32, 53, 60), (55.5, 0, 0), (32, -53, -60), (-32, 53, 120), (-55.5, 0, 180), (-32, -53, -120))      # mm, degrees; rf rm rr lf lm lr
BODY = (32, 66, 60, 0, 32, -66, -32, -66, -60, 0, -32, 66)
AMBER, STEEL, SHELL = (1, .478, .102), (.812, .847, .863), (.216, .278, .310)

# depth colours: near is amber, far fades into the shell colour, unknown is darkest
def _ramp(c):
    lut = bytearray([round(255 * SHELL[c] * .4)]) * 256
    for v in range(1, 255): k = (1 - v / 254) ** 1.5; lut[v] = round(255 * (AMBER[c] * k + SHELL[c] * .55 * (1 - k)))
    return bytes(lut)
RAMP = [_ramp(c) for c in range(3)]


class RobotView(Widget):
    """The robot from above, legs where they are, each foot as bright as the load on it"""
    joints, feet, live = ListProperty(), ListProperty([0] * 6), BooleanProperty(False)
    def __init__(s, **k):
        super().__init__(**k); s.bind(joints=s.draw, feet=s.draw, live=s.draw, pos=s.draw, size=s.draw)

    def draw(s, *_):
        s.canvas.clear(); u = min(s.width, s.height) / 400; X, Y = s.center; q = s.joints if len(s.joints) == 18 else [0, .6, -.6] * 6
        with s.canvas:
            for i, (x, y, a) in enumerate(HIPS):
                a = math.radians(a) + q[3 * i]; r = lambda d: (X + u * (x + d * math.cos(a)), Y + u * (y + d * math.sin(a))); f, t = q[3 * i + 1], q[3 * i + 2]
                knee, foot = 30 + 55 * math.cos(f), 30 + 55 * math.cos(f) + 80 * math.sin(f + t)
                Color(*AMBER, 1 if s.live else .35); Line(points=[*r(0), *r(knee)], width=max(1, 6 * u), cap='round')
                Color(*STEEL, 1 if s.live else .35); Line(points=[*r(knee), *r(foot)], width=max(1, 4 * u), cap='round')
                load = max(0, min(1, s.feet[i])) if s.live else 0; k = 11 * u + 10 * u * load; c = r(foot)
                Color(*[p + (w - p) * load for p, w in zip(SHELL, (1, 1, 1))]); Ellipse(pos=(c[0] - k, c[1] - k), size=(2 * k, 2 * k)); Color(*STEEL, .5); Line(circle=(*c, k), width=1)
            pts = [p for i in range(0, 12, 2) for p in (X + u * BODY[i], Y + u * BODY[i + 1], 0, 0)]
            Color(*(AMBER if s.live else [c * .45 for c in AMBER])); Mesh(vertices=pts, indices=range(6), mode='triangle_fan')
            Color(*SHELL); Mesh(vertices=[p for x, y in ((-20, 56), (20, 56), (20, 37), (-20, 37)) for p in (X + u * x, Y + u * y, 0, 0)], indices=range(4), mode='triangle_fan')     # the head: this way is forward


class Horizon(Widget):
    """The robot from behind against the horizon, with a compass ring. Leans as the robot does"""
    yaw, pitch, roll, live = NumericProperty(0), NumericProperty(0), NumericProperty(0), BooleanProperty(False)
    def __init__(s, **k): super().__init__(**k); s.bind(yaw=s.draw, pitch=s.draw, roll=s.draw, live=s.draw, pos=s.draw, size=s.draw)

    def draw(s, *_):
        s.canvas.clear(); R = max(1, min(s.width, s.height) / 2 - dp(4)); X, Y = s.center; r = R * .80; a = math.radians(-s.roll if s.live else 0); up = max(-1, min(1, (s.pitch if s.live else 0) / 30)) * r; k = 1 if s.live else .35
        turn = lambda x, y: (X + x * math.cos(a) - y * math.sin(a), Y + x * math.sin(a) + y * math.cos(a))
        with s.canvas:
            Color(*SHELL); Ellipse(pos=(X - r, Y - r), size=(2 * r, 2 * r))
            Color(*STEEL, .35 * k)
            for tick in range(12): t = math.radians(30 * tick); l = R * (.86 if tick % 3 else .83); Line(points=[X + l * math.sin(t), Y + l * math.cos(t), X + R * .94 * math.sin(t), Y + R * .94 * math.cos(t)], width=1.2)
            t = -math.radians(s.yaw if s.live else 0); Color(*AMBER, k); Line(points=[X + R * .82 * math.sin(t), Y + R * .82 * math.cos(t), X + R * .98 * math.sin(t), Y + R * .98 * math.cos(t)], width=dp(3), cap='round')
            Color(*STEEL, .5 * k); Line(points=[X - r * .92, Y, X + r * .92, Y], width=1)                                   # level ground
            Color(*AMBER, k); Line(points=[*turn(-r * .62, up), *turn(-r * .2, up)], width=dp(3), cap='round'); Line(points=[*turn(r * .2, up), *turn(r * .62, up)], width=dp(3), cap='round')
            c = turn(0, up); Ellipse(pos=(c[0] - dp(6), c[1] - dp(6)), size=(dp(12), dp(12)))


class Chart(Widget):
    """The map from above, the start's forward upwards: floor, walls, the way ahead, things it recognised and the robot. A touch sends it there"""
    def __init__(s, **k): super().__init__(**k); s.texture = None; s.view = (0., 0., 1.); s.names = {}

    def show(s, g):
        with g.lock: sure, at, path, things, named, gas = g.map.sure, g.pose, list(g.path), g.known(), dict(g.names), [p for p in g.air.spots.values() if p[2] > nose.FAINT]
        known = np.argwhere(sure != 0); lo, hi = (known.min(0) - 2, known.max(0) + 3) if len(known) else ((100, 100), (140, 140)); lo, hi = np.maximum(lo, 0), np.minimum(hi, places.SIDE); part = sure[lo[0]:hi[0], lo[1]:hi[1]][:, ::-1]; n, m = part.shape
        px = np.empty((n, m, 3), np.uint8); px[:] = [round(255 * c * .55) for c in SHELL]; px[part < 0] = [round(255 * c * 1.35) for c in SHELL]; px[part > .5] = [round(255 * c) for c in STEEL]
        if not s.texture or s.texture.size != (m, n): s.texture = Texture.create(size=(m, n), colorfmt='rgb'); s.texture.mag_filter = 'nearest'
        s.texture.blit_buffer(px.tobytes(), colorfmt='rgb', bufferfmt='ubyte'); k = min(s.width / m, s.height / n); x0, y0 = s.center_x - k * m / 2, s.center_y - k * n / 2; s.view = x0, y0, k, lo, hi; s.canvas.clear()
        with s.canvas:
            Color(1, 1, 1); Rectangle(texture=s.texture, pos=(x0, y0), size=(k * m, k * n))
            for x, y, p in gas: q = min(1, math.sqrt(p / 3000)); r = k * (1 + 4 * q); c = s.on(x, y); Color(1, .30, .18, .12 + .28 * q); Ellipse(pos=(c[0] - r, c[1] - r), size=(2 * r, 2 * r))           # gas: the larger and redder, the more
            Color(*AMBER)
            if len(path) > 1: Line(points=[v for p in path for v in s.on(*p)], width=dp(1.5))
            for name, x, y in [(t['name'], t['x'], t['y']) for t in things] + [(n, *p) for n, p in named.items()]: c = s.on(x, y); Color(*AMBER); Ellipse(pos=(c[0] - dp(4), c[1] - dp(4)), size=(dp(8), dp(8))); s._name(name, c[0] + dp(6), c[1] - dp(7))
            tip = [s.on(*places.ahead(at, *p)) for p in ((.17, 0), (-.10, .11), (-.05, 0), (-.10, -.11))]; Color(*AMBER); Mesh(vertices=[v for p in tip for v in (*p, 0, 0)], indices=[0, 1, 2, 0, 2, 3], mode='triangles')

    def _name(s, text, x, y):
        if text not in s.names: l = CoreLabel(text=text, font_name='B612', font_size=sp(12)); l.refresh(); s.names[text] = l.texture
        t = s.names[text]; Color(*SHELL, .8); Rectangle(pos=(x, y), size=t.size); Color(1, 1, 1); Rectangle(texture=t, pos=(x, y), size=t.size)
    def on(s, x, y): x0, y0, k, lo, hi = s.view; h = places.SIDE / 2; return x0 + k * (hi[1] - (y / places.CELL + h)), y0 + k * (x / places.CELL + h - lo[0])
    def on_touch_down(s, t):
        if not s.collide_point(*t.pos) or len(s.view) < 5: return False
        x0, y0, k, lo, hi = s.view; h = places.SIDE / 2; App.get_running_app().go_to(((t.y - y0) / k + lo[0] - h) * places.CELL, (hi[1] - (t.x - x0) / k - h) * places.CELL); return True


class Sight(Widget):
    """the camera picture with frames around what was recognised. A touch sends the robot there"""
    texture = ObjectProperty(None, allownone=True)
    def __init__(s, **k): super().__init__(**k); s.names = {}
    def area(s): k = min(s.width / 4, s.height / 3); return s.center_x - 2 * k, s.center_y - 1.5 * k, 4 * k, 3 * k
    def show(s, seen):
        x, y, w, h = s.area(); s.canvas.clear()
        with s.canvas:
            Color(.09, .12, .14); Rectangle(pos=s.pos, size=s.size)
            if not s.texture: return
            Color(1, 1, 1); Rectangle(texture=s.texture, pos=(x, y), size=(w, h))
            for t in seen: l, a, r, b = t['box']; Color(*AMBER); Line(rectangle=(x + l * w, y + (1 - b) * h, (r - l) * w, (b - a) * h), width=dp(1.5)); Chart._name(s, t['name'], x + l * w, y + (1 - a) * h - dp(18))
    def on_touch_down(s, t):
        if not s.collide_point(*t.pos): return False
        x, y, w, h = s.area(); u, v = (t.x - x) / w, 1 - (t.y - y) / h
        if 0 <= u <= 1 and 0 <= v <= 1: App.get_running_app().go_there(u, v)
        return True


class Stick(Widget):
    """Springs back when released. x and y are -1..1"""
    x_, y_ = NumericProperty(0), NumericProperty(0); sideways_only = BooleanProperty(False); enabled = BooleanProperty(False)
    tilt = BooleanProperty(False); held = BooleanProperty(False)          # tilt: the finger only holds it, and the phone's tilt moves it
    def on_touch_down(s, t):
        if not s.enabled or not s.collide_point(*t.pos): return False
        t.grab(s); s.held = True; s.tilt or s._to(t); return True
    def on_touch_move(s, t):
        if t.grab_current is s: s.tilt or s._to(t); return True
    def on_touch_up(s, t):
        if t.grab_current is s: t.ungrab(s); s.release(); return True
    def release(s, *_): s.held = False; s.x_ = s.y_ = 0
    def on_enabled(s, *_): s.enabled or s.release()
    def on_tilt(s, *_): s.release()
    knob = NumericProperty(dp(52))
    def reach(s): return max(1, (s.width if s.sideways_only else min(s.size)) / 2 - s.knob / 2 - dp(4))
    def _to(s, t):
        x, y = (t.x - s.center_x) / s.reach(), 0 if s.sideways_only else (t.y - s.center_y) / s.reach(); r = max(1, math.hypot(x, y)); x, y = x / r, y / r
        s.x_, s.y_ = (0 if abs(v) < .1 else v for v in (x, y))      # a small dead zone at the centre


class Setting(BoxLayout):
    """one parameter, with an editor that fits its type"""
    name, text, limits, note, kind, value = StringProperty(), StringProperty(), StringProperty(), StringProperty(), StringProperty(), StringProperty()
    choices, on = ListProperty(), BooleanProperty(False)
    def __init__(s, node, p, **k):
        s.node, s.p = node, p; super().__init__(**k); s.name, s.text, s.choices = p.name, p.text, p.choices
        s.kind = 'switch' if p.type == BOOL else 'choice' if p.choices else 'text'; s.editor = e = {'switch': Factory.SwitchEditor, 'choice': Factory.ChoiceEditor, 'text': Factory.TextEditor}[s.kind](); s.ids.editor.add_widget(e); s.show(p.value)
        if s.kind == 'switch': e.bind(active=lambda _, on: on != s.p.value and s.apply(on))
        elif s.kind == 'choice': e.values = p.choices; e.bind(on_choose=lambda _, v: s.apply(v))
        else: e.height = dp(46); e.bind(on_text_validate=lambda x: s.apply(x.text), focus=lambda x, on: on or s.apply(x.text))
        if p.low is not None and p.type != DOUBLES: s.limits = f'{p.low:.4g} to {p.high:.4g}'

    def show(s, v):
        s.on = v is True; s.value = ', '.join(f'{x:.4g}' for x in v) if isinstance(v, list) else f'{v:.4g}' if isinstance(v, float) else str(v)
        if s.kind == 'switch': s.editor.active = s.on
        else: s.editor.text = s.value

    def apply(s, raw):
        try: v = {BOOL: bool, INT: int, DOUBLE: float, STRING: str}[s.p.type](raw) if s.p.type != DOUBLES else [float(x) for x in raw.split(',')]
        except ValueError: s.note = 'That is not a number'; return
        if v == s.p.value or raw == s.value: return
        s.note = 'Saving'; App.get_running_app().background(lambda: App.get_running_app().pilot.change(s.node, s.p.name, s.p.type, v), lambda r: s.done(v, *r))

    def done(s, v, ok, why):
        if ok: s.p.value = v; s.note = 'Saved'
        else: s.note = brief(why[:1].upper() + why[1:])
        s.show(s.p.value)


def brief(text, most=90):
    """an error a person can read on a phone: its first line, not the whole report"""
    line = (str(text).strip().splitlines() or [''])[0]; return line if len(line) <= most else line[:most - 1].rstrip() + '…'


def short(path):
    """a place on a computer, from the person's own folder on"""
    home = str(pathlib.Path.home()); return '~' + path[len(home):] if path.startswith(home + os.sep) else path


class Splash(Widget):
    """the moving logo over the whole window, once. A touch or a key ends it"""
    def __init__(s, **k):
        super().__init__(**k); s.start = time.monotonic(); s.size = Window.size; s.name = Label(text='Tarsus Lair', font_name='B612', bold=True, font_size='30sp'); s.name.texture_update(); s.tick = Clock.schedule_interval(s.draw, 0); Window.bind(on_key_down=s.end)

    def draw(s, _=0):
        t = time.monotonic() - s.start; stay = splash.UNFOLD + splash.WALK / 2; a = 1 - min(1, max(0, (t - stay) / .25)); s.size = Window.size
        if a == 0: s.end(); return
        u = min(s.width, s.height) / 420; X, Y = s.center_x, s.center_y + 30 * u; at = lambda p: (X + u * p[0], Y + u * p[1]); flat = lambda ps: [v for p in ps for v in (*at(p), 0, 0)]; s.canvas.clear(); feet = splash.legs(min(t, stay))
        with s.canvas:
            Color(*splash.DEEP, a); Rectangle(pos=(0, 0), size=s.size); Color(*splash.AMBER, a)
            for x, y, _r in feet: Line(points=[X, Y, *at((x, y))], width=splash.LINE / 2 * u, cap='round')
            Color(*splash.WHITE, a)
            for x, y, r in feet: c = at((x, y)); Ellipse(pos=(c[0] - r * u, c[1] - r * u), size=(2 * r * u, 2 * r * u))
            Color(*splash.AMBER, a); Mesh(vertices=flat(splash.BODY), indices=range(6), mode='triangle_fan'); Color(*splash.SHELL, a); Mesh(vertices=flat(splash.HEAD), indices=range(4), mode='triangle_fan')
            w, h = s.name.texture.size; Color(*STEEL, a * min(1, max(0, (t - .5) / .4))); Rectangle(texture=s.name.texture, pos=(X - w / 2, Y - 145 * u - h), size=(w, h))

    def on_touch_down(s, t): s.end()            # and let it through: it may be meant for Stop
    def end(s, *_): s.tick.cancel(); Window.unbind(on_key_down=s.end); Window.remove_widget(s)


class Press(ButtonBehavior, Label):
    """every button: a colour, its ink, and an icon if it has one"""
    fill, ink, radius, icon, menu = ListProperty([.216, .278, .310, 1]), ListProperty([.812, .847, .863, 1]), VariableListProperty([dp(21)]), StringProperty(), BooleanProperty(False); over = BooleanProperty(False)          # over: the mouse is on it
class Choice(Press):
    """opens a list; on_choose hears what was taken"""
    __events__ = ('on_choose',); values = ListProperty()
    def __init__(s, **k): super().__init__(**k); s.menu = True; s.list = None
    def on_choose(s, value): pass
    def on_release(s):
        if s.values: s.list = MDDropdownMenu(caller=s, position='auto', width=max(s.width, dp(200)), max_height=min(dp(48) * len(s.values), Window.height * .7), items=[dict(text=v, on_release=lambda v=v: s.take(v)) for v in s.values]); s.list.open()
    def take(s, v): s.list and s.list.dismiss(); s.dispatch('on_choose', v)
class Emote(Press): symbol = StringProperty()
class Hold(Label):
    """a button that counts only while a finger is on it"""
    enabled, held = BooleanProperty(False), BooleanProperty(False)
    def on_touch_down(s, t):
        if not s.enabled or not s.collide_point(*t.pos): return False
        t.grab(s); s.held = True; return True
    def on_touch_up(s, t):
        if t.grab_current is s: t.ungrab(s); s.held = False; return True
    def on_enabled(s, *_): s.held = s.held and s.enabled


class Row(Press): page = StringProperty()
class Key(Label):
    """a key of the keyboard, for the mouse: down as long as it is held"""
    key = StringProperty(); lit = BooleanProperty(False)
    def on_key(s, *_): s.text = s.key.upper()
    def on_touch_down(s, t):
        if not s.collide_point(*t.pos): return False
        t.grab(s); App.get_running_app().keys.add(s.key); return True
    def on_touch_up(s, t):
        if t.grab_current is s: t.ungrab(s); App.get_running_app().keys.discard(s.key); return True


class Said(FloatLayout):
    """one message of the talk. The steps in between share one, which shows the last three until it is tapped"""
    text, kind, mine = StringProperty(), StringProperty(), BooleanProperty(False)
    def __init__(s, kind, text, **k): s.lines, s.all = [text], False; super().__init__(kind=kind, mine=kind == 'you', **k); s.show()
    def add(s, text): s.lines.append(text); s.show()
    def show(s):
        if s.kind == 'plan': s.text = '\n'.join(('[color=9EADB5]' + l[4:].replace('[', '(').replace(']', ')') + '[/color]  [b]done[/b]' if l.startswith('[x]') else l[4:].replace('[', '(').replace(']', ')')) for l in s.lines[-1].split('\n')); return
        if s.kind != 'steps': s.text = s.lines[-1]; return
        n = len(s.lines); s.text = '\n'.join(s.lines if s.all else ([f'{n} steps. Tap to see all'] if n > 4 else []) + s.lines[-3 if n > 4 else -4:])
    def on_touch_up(s, t):
        if s.kind in ('steps', 'idea') and s.collide_point(*t.pos) and t.grab_current is None and math.dist(t.pos, t.opos) < dp(8):
            if s.kind == 'idea': MDApp.get_running_app().take(s.text)
            else: s.all = not s.all; s.show()
            return True
        return super().on_touch_up(t)
class ChatPage(BoxLayout): pass


# the side bar: name, icon, and its pages
SECTIONS = {'Drive': ('gamepad-variant-outline', {'drive': 'Drive'}), 'Go': ('map-marker-path', {'guide': 'Go'}), 'Body': ('spider', {'posture': 'Posture', 'emotes': 'Emotes'}),
            'AI': ('creation', {'chat': 'Assistant', 'assistant': 'Model', 'network': 'Walking'}), 'Settings': ('cog-outline', {'tarsus': 'Robot', 'tarsus_vision': 'Camera', 'connection': 'Connection'})}
# on a computer: every page by its name
ROWS = (('drive', 'Drive', 'gamepad-variant-outline'), ('guide', 'Go', 'map-marker-path'), ('posture', 'Posture', 'axis-arrow'), ('emotes', 'Emotes', 'spider'), ('network', 'AI walking', 'creation'), 'Settings', ('assistant', 'Assistant', 'brain'), ('tarsus', 'Robot', 'cog-outline'), ('tarsus_vision', 'Camera', 'camera-outline'), ('connection', 'Connection', 'wifi'))
class Tab(Press): page = StringProperty()
class Place(Press): symbol = StringProperty()
class Front(BoxLayout):
    def on_touch_down(s, t):
        """Stop comes first, whatever else is on the screen"""
        b = s.ids.stop; a = App.get_running_app(); f = a and a.field
        if f and platform == 'android' and f.collide_point(*f.to_widget(*t.pos)):
            if not android.keyboard_height(): a.open_again(f, t); return True
            android.keyboard_again()
        return b.on_touch_down(t) if b.collide_point(*t.pos) else super().on_touch_down(t)
class Lair(Front): """for fingers: a phone, a tablet"""
class Desk(Front): """for a mouse and a keyboard"""


class Mishap(ExceptionHandler):
    """without this, any error in a touch would close the app. The robot is told to stand still, and the error is kept for a report"""
    def __init__(s, app): super().__init__(); s.app = app
    def handle_exception(s, e): return ExceptionManager.PASS if isinstance(e, Exception) and s.app.mishap(e) else ExceptionManager.RAISE


class LairApp(MDApp):
    report = StringProperty()
    gas, gas_alarm = StringProperty(), BooleanProperty(False); lamp, lamp_mode, lamp_text = BooleanProperty(False), StringProperty('auto'), StringProperty(); writing = BooleanProperty(False); simulated = BooleanProperty(False)        # the reading in words; the light is there, what it does; a report is being made
    desk, beside, row, held = BooleanProperty(False), BooleanProperty(True), NumericProperty(dp(42)), ListProperty()          # the window of a computer, with the assistant beside the page; height of a button; keys that are down
    typing, keyboard = BooleanProperty(False), NumericProperty(0)         # a field is being written in and Android's keyboard is up; pixels it covers
    unfinished, talked, idea_places, ai_spare = BooleanProperty(False), BooleanProperty(False), ListProperty(list(k[:1].upper() + k[1:] for k in IDEAS)), StringProperty()
    section = StringProperty('Drive'); filming = StringProperty(); saving = BooleanProperty(False); ai_adding = BooleanProperty(False)
    yaw, pitch, roll = NumericProperty(0), NumericProperty(0), NumericProperty(0)      # degrees
    smart = BooleanProperty(False); net_about, net_from, net_note, net_doing = StringProperty(), StringProperty(), StringProperty(), StringProperty(); net_busy = BooleanProperty(False); net_url = StringProperty()        # the walking network
    stuck = StringProperty()           # why it does not get on while a person steers
    guiding = StringProperty(); guide_note = StringProperty(); chat = StringProperty(); thinking = BooleanProperty(False); has_key = BooleanProperty(False); ai_note = StringProperty(); ai_model, ai_address = StringProperty(), StringProperty(); ai_models = ListProperty(); ai_provider = StringProperty(); ai_providers = ListProperty(); ai_own = BooleanProperty(False); ai_keyed = BooleanProperty(False); ai_pictures = BooleanProperty(True)        # going by itself, and the assistant
    at_limit = BooleanProperty(False)       # the robot leans less than asked
    can_tilt = BooleanProperty(platform == 'android'); tilting = BooleanProperty(False)       # the phone's own motion sensor; steering with it
    camera = ListProperty([0, 0])           # pixels left and right that a phone's camera takes
    small = BooleanProperty(False)          # a phone: less room, so shorter buttons and a scrolling list
    phone = BooleanProperty(platform == 'android')
    title = 'Tarsus Lair'; icon = str(HERE / 'icon.png')
    pilot = ObjectProperty(None, allownone=True)
    headline, detail, message, battery, action, action_text = StringProperty('Looking for the robot'), StringProperty(), StringProperty(), StringProperty(), StringProperty(), StringProperty()
    page = StringProperty('drive'); steering = BooleanProperty(False); connected = BooleanProperty(False); depth_on = BooleanProperty(True); blocked = BooleanProperty(False); low = BooleanProperty(False); old_picture = StringProperty(''); delay = StringProperty(''); alarm = BooleanProperty(False)
    video, depth = ObjectProperty(None, allownone=True), ObjectProperty(None, allownone=True); joining = BooleanProperty(True); links = StringProperty(); emote = StringProperty(); gait = StringProperty('robot setting'); router_text = StringProperty(); where = StringProperty()

    def __init__(s, router='', port=PORT, desk=False, **k): super().__init__(**k); s.desk = desk; s.reports = s.written = None; s.row = dp(34) if desk else dp(42); s.log = []; s.field = None; s.lifted = s.shown = s.up_since = s.settle = 0.; s.auto = None; s.fixed_router, s.port = router, port; s.jobs = 0; s.seen_jpeg = s.seen_depth = 0; s.keys = set(); s.trying = s.leaving = False; s.said = 0; s.motion = s.grip = None; s.follow_turn = 0.0; s.backed = -9.

    def build(s):
        try: s.store = json.loads(s.file().read_text())
        except (OSError, ValueError): s.store = {}
        s.router_text = s.fixed_router or s.store.get('router', ''); s.joining = s.store.get('join', True); s.theme_cls.theme_style_switch_animation = False; s.theme_cls.theme_style, s.theme_cls.primary_palette = 'Dark', '#546E7A'; Builder.load_file(str(HERE / 'screens.kv')); desk = s.desk and Builder.load_file(str(HERE / 'desk.kv')); s.net_url = s.store.get('weights_url', ''); s.load_weights(); s.guide = Guide(); s.camera_ = footage.Camera(phone=android if platform == 'android' else None); s.camera_.ended = lambda where: s.say(f'Video ended. {brief(where)}'); s.camera_.took = lambda j: s.guide.note('Photo', grade='photo', jpeg=j); s.load_agent(); s.drawn = 0; s.fit(); s.view = Desk() if s.desk else Lair(); s.last = {}; s.furnish(); Window.bind(size=s.fit); s.bind(page=s.sense, tilting=s.sense)
        Window.clearcolor = (*splash.DEEP, 1); Window.bind(on_keyboard=s.go_back); s.trouble = trouble.Trouble(s.file().parent, f'{VERSION}, {platform}'); s.report = s.trouble.text; s.catch = Mishap(s); ExceptionManager.add_handler(s.catch)
        for e in ('on_key_down', 'on_key_up'): Window.bind(**{e: getattr(s, e.replace('on_', '_'))})
        Window.bind(on_drop_file=lambda _, f, *a: s.fetch_weights(f.decode()) if s.page == 'network' else None); Window.bind(focus=lambda _, on: None if on else s.look_away(s.desk)); Clock.schedule_interval(s.refresh, 1 / 30); Clock.schedule_interval(s.see_links, 2); s.connect()
        if platform != 'android': Clock.schedule_once(lambda _: Window.add_widget(Splash()))        # a phone has already shown it while Python was loading
        return s.view

    def furnish(s):
        """the side bar, and one list of all named parts, whichever page they are on"""
        names = {}; [names.update(w.ids) for p in s.view.walk() if type(p).__name__.endswith(('Page', 'Go', 'Drive')) for w in (p,)]; [s.view.ids.__setitem__(k, w) for k, w in names.items()]; box = s.view.ids.places
        if not s.desk: [box.add_widget(Place(text=n, symbol=i)) for n, (i, _) in SECTIONS.items()]
        else:
            for r in ROWS: box.add_widget(Factory.Group(text=r) if isinstance(r, str) else Row(page=r[0], text=r[1], icon=r[2]))
            box.add_widget(Widget()); Window.bind(mouse_pos=s.hover); Window.minimum_width, Window.minimum_height = dp(1000), dp(640)
        try: s.log = [tuple(x) for x in json.loads(s.file().with_name('talk.json').read_text())][-120:]
        except (OSError, ValueError, TypeError): s.log = []
        for kind, text in s.log: s._bubble(kind, text)
        s.welcome()
        s.talked, s.unfinished = bool(s.log), bool(s.agent.left)

    def hover(s, _, pos):
        """a computer shows what the mouse is on"""
        def under(w): return w.collide_point(*w.to_widget(*pos)) and w.get_root_window() is not None
        for w in s.view.walk():
            if isinstance(w, Press) and w.over != (o := under(w)): w.over = o

    # Android's keyboard. The window gets smaller while it is up, so that it never lies over the field, and Stop stays in sight
    def see_keyboard(s):
        field = next((w for w in FocusBehavior._keyboards.values() if isinstance(w, TextInput) and w.focus), None); now = time.monotonic()
        if platform == 'android':
            if field is not s.field: s.shown = 0.; android.keyboard(field is not None)
            s.keyboard = android.keyboard_height() if field else 0
            s.up_since = (s.up_since or now) if s.keyboard > 0 else 0.
            if s.up_since and now - s.up_since > .5: s.shown = now               # not a keyboard that only changes from one field to the next
            elif field and field is s.field and s.shown and now - s.shown > .4: field.focus = False          # the person closed it. Now a tap on the field opens it again
        if field is not s.field: s.settle = now + 3
        s.field = field; s.typing = field is not None and s.keyboard > 0; h = min(s.keyboard, Window.height * .75) if field else 0
        if h != s.lifted:
            s.lifted = h; s.view.size_hint_y = None if h else 1; s.view.height = Window.height - h; s.view.y = h; s.settle = now + 3
            if s.page == 'chat': Clock.schedule_once(lambda _: setattr(s.view.ids.talk_scroll, 'scroll_y', 0), .1)
        elif s.typing and now < s.settle:                # a slow phone takes a while to lay the page out again. After that the person may scroll it away
            y = field.to_window(*field.pos)[1]
            if y < h or y + field.height > s.view.ids.stop.to_window(*s.view.ids.stop.pos)[1]: s.into_view(field)
    def open_again(s, field, touch):
        """a tap on the field after its keyboard was closed. Kivy and SDL may not have noticed that, or have let go of the field a moment ago, before see_keyboard looked.
        The touch ends here: the page is on its way down, and where the finger leaves it there may be something else"""
        field.focus = False; field.focus = True; FocusBehavior.ignored_touch.append(touch); s.shown = s.up_since = 0.; s.settle = time.monotonic() + 3; android.keyboard(True)
    def into_view(s, field):
        p = field.parent
        while p and p is not s.view:
            if isinstance(p, ScrollView): p.height > dp(60) and p.children and p.children[0].height > p.height and p.scroll_to(field, padding=dp(8), animate=False); return
            p = p.parent

    # the side bar and the tabs beside the headline
    def on_page(s, _, page):
        if s.desk: return
        s.section = next(n for n, (_, pages) in SECTIONS.items() if page in pages); s.last[s.section] = page; box = s.view.ids.tabs; pages = SECTIONS[s.section][1]
        if [t.page for t in box.children[::-1]] != list(pages) or len(pages) == 1: box.clear_widgets(); [box.add_widget(Tab(text=t, page=p)) for p, t in pages.items() if len(pages) > 1]
    def open(s, page):
        if s.desk and page == 'chat': s.beside = True; s.view.ids.talk_words.focus = True; return
        if page == 'chat': Clock.schedule_once(lambda _: setattr(s.view.ids.talk_scroll, 'scroll_y', 0), .1)
        s.open_settings_page(page) if page in SECTIONS['Settings'][1] else setattr(s, 'page', page)
    def open_section(s, name): s.open(s.last.get(name) or next(iter(SECTIONS[name][1])))

    def mishap(s, e):
        """True to go on"""
        try:
            if s.pilot: s.pilot.drive(); s.background(s.pilot.let_go)
            s.keys.clear(); s.guide.cancel('Stopped by an error in the app')
        except Exception as x: print('while stopping:', x)
        ok = s.trouble.error(e, [p.get('key') for p in s.store.get('assistant', {}).get('providers', {}).values()]); s.report = s.trouble.text; s.say('Something went wrong. See Settings, Connection'); return ok
    def look_back(s, *_):
        """why did Android close it the last time?"""
        since = s.store.get('looked_back', 0); s.store['looked_back'] = time.time()
        try:
            for at, title, more in android.last_exits(since): s.trouble.add(f'{title}, at {time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(at))}', more)
            s.file().write_text(json.dumps(s.store))
        except Exception as e: print('last exits:', e)
        s.report = s.trouble.text
    def share_report(s):
        if platform == 'android': android.share('Tarsus Lair report', s.report)
        else:
            from kivy.core.clipboard import Clipboard
            Clipboard.copy(s.report); s.say('Copied')
    def clear_report(s): s.trouble.clear(); s.report = ''

    def go_back(s, _, key, *a):
        """Android's back button or gesture. By itself Kivy would leave the app at once; here only the second one in a row does"""
        if key != 27: return False
        field = next((w for w in s.view.walk() if isinstance(w, TextInput) and w.focus), None); menu = next((w for w in Window.children if hasattr(w, 'dismiss')), None)
        if field: field.focus = False
        elif menu: menu.dismiss()
        elif s.page != 'drive': s.page = 'drive'
        elif time.monotonic() - s.backed < 2.5: return False
        else: s.backed = time.monotonic(); s.say('Go back once more to leave the app')
        return True

    def fill_screen(s, *_):
        """again after every return to the app, because Android brings its bars back"""
        if platform != 'android': return
        def camera(_): s.camera = android.camera_space()
        try: android.full_screen(); Clock.schedule_once(camera, .7)
        except Exception as e: print('full screen:', e)

    def on_start(s): platform == 'android' and Clock.schedule_once(s.look_back, 1); s.fill_screen(); Clock.schedule_once(s.fill_screen, 2)          # the second time the camera's place is known
    def on_resume(s): s.trouble.beat(); s.sense(); s.fill_screen(); Clock.schedule_once(s.fill_screen, 1)
    def fit(s, *_): s.small = Window.height < dp(480)
    def file(s):
        if platform == 'linux': os.makedirs(os.environ.get('XDG_CONFIG_HOME') or os.path.expanduser('~/.config'), exist_ok=True)        # Kivy makes only its own folder inside. A new user has none
        return pathlib.Path(s.user_data_dir) / 'lair.json'

    # work that waits for the network stays off the screen's thread
    def background(s, work, then=None):
        def go():
            try: r = work()
            except Exception as e: r = (False, str(e) or type(e).__name__)
            then and Clock.schedule_once(lambda _: then(r))
        threading.Thread(target=go, daemon=True).start()

    def on_main(s, work, wait=60):
        """runs work on the app's main thread and waits for it. Android finds the app's own Java classes only from there"""
        done, out = threading.Event(), []
        def go(_):
            try: out.append((True, work()))
            except Exception as e: out.append((False, e))
            done.set()
        Clock.schedule_once(go)
        if not done.wait(wait): raise TimeoutError('the app was busy')
        ok, r = out[0]
        if not ok: raise r
        return r

    def phone_router(s, partner, join, again):
        """in Android's background service if that works, so that it survives a dark screen; else inside the app"""
        try:
            if again: s.on_main(android.stop_router); time.sleep(1)         # new settings need a new router
            s.on_main(lambda: android.start_router(partner, join))
            for wait in range(24):          # the service needs a moment to start
                try: return ZenohLink(f'127.0.0.1:{s.port}'), 'This phone is a router'
                except Exception: time.sleep(.5)
            why = 'the service did not answer'
        except Exception as e: why = str(e)
        print('router service:', why); return own_router(partner, join, s.port), 'This phone is a router while the app is open'

    def connect(s):
        if s.trying: return
        s.trying = True; old, s.pilot, s.where = s.pilot, None, 'Starting the router'; s.links = ''; wanted, join = s.router_text.strip(), s.joining; again = old is not None
        def work():
            if old: old.close()
            if platform == 'android':
                for f in (android.allow_multicast, android.quick_wifi):
                    try: s.on_main(f)
                    except Exception as e: print(f'{f.__name__}: {e}')          # the robot can still use the address, and slower Wi-Fi is Wi-Fi too
            domain = int(s.store.get('domain', 0)); partner = f'{wanted}:{PORT}' if wanted and ':' not in wanted else wanted
            if platform != 'android': return Pilot(own_router(partner, join, s.port), domain), 'This computer is a router'
            link, where = s.phone_router(partner, join, again); return Pilot(link, domain), where
        def done(r):
            s.trying = False
            if r[0] and not s.leaving: s.pilot, s.where = r; s.pilot.auto, s.pilot.guide, s.pilot.camera = s.auto, s.guide, s.camera_
            elif r[0]: r[0].close()
            else: print('router:', r[1]); s.where = 'Could not start the connection. Press Connect under Settings, Connection, to try again.'
        s.background(work, done)

    def see_links(s, _):
        p = s.pilot
        if p: s.background(p.node.link.linked, lambda r: setattr(s, 'links', ', '.join(r) if isinstance(r, list) else '') if p is s.pilot else None)

    def use_router(s, text, join=None):
        s.router_text = text.strip(); s.store['router'] = s.router_text
        if join is not None: s.joining = s.store['join'] = join
        try: s.file().write_text(json.dumps(s.store))
        except OSError as e: s.say(f'Could not save the address: {e}')
        s.connect()

    # the main button always offers the next sensible step
    def next_step(s, p):
        if not p or not p.connected: return '', ''
        m = p.mode
        if m == 'fault': return 'clear_fault', 'Clear fault'
        if not p.in_control: return 'arm', 'Take over from ROS' if p.status.owner == ROS else 'Switch servos on'
        if m == 'seated': return 'stand', 'Stand up'
        if m in ('standing', 'walking') and p.stopped: return 'stand', 'Continue'
        if m in ('standing', 'walking'): return 'sit', 'Sit down'
        return '', ''

    def refresh(s, _):
        s.trouble.beat(); s.see_keyboard(); s.held = sorted(s.keys); p = s.pilot; st = p.status if p else None; s.connected = bool(p and p.connected); s.action, s.action_text = s.next_step(p); robot = s.view.ids.robot; robot.live = s.connected
        s.steering = bool(s.connected and p.in_control and p.mode in ('standing', 'walking') and not p.stopped)          # a gap in the link does not take the stick away
        age = p.picture_age if s.connected and s.video else 0; s.old_picture = f'Picture from {age:.0f} s ago' if age > 1.5 else ''; s.delay = f'Commands and answers {p.late.now * 1000:.0f} ms, video {p.late_video.now * 1000:.0f} ms, depth {p.late_depth.now * 1000:.0f} ms behind the quickest ones' if s.connected else ''
        if s.message and time.monotonic() - s.said > 5: s.message = ''
        if not s.connected:
            s.headline, s.detail = 'No robot', ('The robot stopped sending. It stops by itself.' if st else 'Switch it on. It joins by itself when it is on this Wi-Fi.') if p else s.where
            s.battery = s.gas = ''; s.blocked = s.low = s.alarm = s.gas_alarm = s.lamp = s.simulated = False
        else:
            faults = [t for b, t in FAULTS.items() if st.faults & b]; s.alarm = p.mode == 'fault'; s.low = bool(st.faults & 24); s.battery = f'{st.battery_voltage:.1f} V' if st.battery_voltage == st.battery_voltage else ''
            s.headline = {'disarmed': 'Servos off', 'seated': 'Seated', 'rising': 'Standing up', 'standing': 'Standing', 'walking': 'Walking', 'sitting': 'Sitting down', 'fault': 'Fault'}.get(p.mode, p.mode)
            tilt = math.degrees(math.hypot(st.roll, st.pitch)); s.blocked = st.forward_blocked and p.mode in ('standing', 'walking')
            if st.emote: s.headline = next((t for t, n in EMOTES.items() if n == st.emote), st.emote)
            owner = 'ROS is driving. ' if st.owner == ROS else ''; why = f'{p.stopped[:1].upper()}{p.stopped[1:]}. ' if p.stopped else ''
            if p.weak or st.stop_reason == LOST and p.mode in ('standing', 'walking'): why = 'Weak connection. It stands still until it hears the app again. '
            see = '' if not s.blocked else f'Something is {st.obstacle_distance * 100:.0f} cm ahead. ' if st.obstacle_distance == st.obstacle_distance else 'Cannot see ahead. '
            a = s.guide.air; s.gas_alarm = a.alarm; s.gas = '' if not a.here else f'{nose.about(a.ppm)} ppm' if a.ready else 'warms up'; why += 'Gas! ' if a.alarm else ''; s.simulated = p.simulated
            s.lamp = p.light is not None; s.lamp_text = {'auto': 'Auto', 'on': 'On', 'off': 'Off'}[s.lamp_mode] + (f' {100 * p.light:.0f} %' if s.lamp and s.lamp_mode == 'auto' and p.light > .005 else '')
            s.detail = (owner + why + see + (', '.join(faults).capitalize() + '. ' if faults else '') + (f'Tilted {tilt:.0f}°.' if tilt >= 2 else 'Level.') + (' Simulated robot.' if s.simulated else '')).strip()
            robot.feet = p.feet; s.yaw, s.pitch, s.roll = p.angles()
            if p.joints: robot.joints = p.joints
        s.emote = st.emote if s.connected else ''; t = int(s.camera_.seconds()); s.filming = f'{t // 60}:{t % 60:02d}' if s.camera_.filming else ''
        if s.filming and time.monotonic() - s.camera_.seen > 5: s.film()            # the robot is gone: keep what there is
        s.at_limit = bool(s.steering and p.mode == 'standing' and st.command_limited)
        busy = bool(s.steering or s.thinking or s.camera_.filming)
        if Window.allow_screensaver == busy: Window.allow_screensaver = not busy            # a dark phone would send the app to sleep, and the robot with it
        s.follow(p); s.steer(); s.see_network(p); s.pictures(p); s.see_guide(p)
        if s.connected and not p.scaled: p.scaled = True; s.background(p.learn_scale); s.background(p.lamp_mode, lambda r: isinstance(r, str) and setattr(s, 'lamp_mode', r if r in ('auto', 'on', 'off') else 'auto'))

    def steer(s):
        if not s.pilot: return
        i = s.view.ids; down = lambda *k: any(x in s.keys for x in k); fwd, left = i.move.y_, -i.move.x_; turn = -i.turn.x_
        if s.steering and s.page == 'drive':
            fwd += down('w', 'up') - down('s', 'down'); left += down('a', 'left') - down('d', 'right'); turn += down('q') - down('e')
            if i.move.tilt: turn, left = turn + left, 0          # the phone tilted to the side turns the robot
        else: fwd = left = 0; turn = s.follow_turn if s.steering and s.page == 'posture' else 0
        if s.guide.job and (fwd or left or turn): s.end_guiding('You took over')
        n = max(1, math.hypot(fwd, left)); l = s.pilot.limits; s.pilot.drive(fwd / n * l['forward'], left / n * l['sideways'], max(-1, min(1, turn)) * l['turn'])

    # the walking network: its weights, and whether it drives
    def weights_file(s): return s.file().with_name('weights.npz')
    def load_weights(s):
        """at the start: the ones used last, else those that came with the app"""
        s.auto = None
        for f, name in ((s.weights_file(), s.store.get('weights', 'A file')), (network.BUILT_IN, 'Came with the app')):
            try: data = f.read_bytes(); s._take(name, data); return
            except (OSError, ValueError) as e: f.exists() and print('weights:', e)
    def _take(s, name, data):
        policy = network.check(data)
        if s.auto: s.auto.use(policy)
        else: s.auto = network.Autopilot(policy)
        s.net_from, s.net_about = name, network.about(policy, data)
        if s.pilot: s.pilot.auto = s.auto

    def use_weights(s, name, data):
        """checks them first; the old ones stay if anything is wrong"""
        old = s.net_about
        try: s._take(name, data)
        except ValueError as e: s.net_note = f'{e}. The network in use has not changed.'; return
        s.net_note = 'These are the ones in use already.' if s.net_about == old else 'In use now. Try it with room around the robot first.'
        try: s.weights_file().write_bytes(data); s.store['weights'] = name; s.file().write_text(json.dumps(s.store))
        except OSError as e: s.net_note += f' They could not be saved: {e}'

    def fetch_weights(s, text=''):
        """from the internet; without an address the newest ones of the project"""
        path = pathlib.Path(text.strip()).expanduser()
        if text.strip() and platform != 'android' and path.is_file(): s.use_weights(path.name, path.read_bytes()); return
        if s.net_busy: return
        s.net_busy, s.net_note = True, 'Downloading'
        if text.strip(): s.net_url = s.store['weights_url'] = text.strip()
        def work(): return network.fetch(text), ''
        def done(r):
            s.net_busy = False
            if r[0]: s.use_weights('Downloaded ' + time.strftime('%d %B %Y') + ('' if text.strip() else ', the newest of the project'), r[0])
            else: s.net_note = f'{r[1]}.'
        s.background(work, done)

    def choose_weights(s):
        def got(name, data):
            if name is None: s.net_note = 'No file chosen.'
            else: s.use_weights(name, data)
        try: android.choose_file(mainthread(got), network.MOST)
        except Exception as e: print('file:', e); s.net_note = 'The file chooser did not open.'

    def built_in_weights(s): s.use_weights('Came with the app', network.BUILT_IN.read_bytes())

    def use_network(s, on):
        s.smart = bool(on and s.auto)
        for k in ('smart', 'smarter'): s.view.ids[k].active = s.smart
        if s.smart and s.pilot and s.pilot.connected: s.background(s.pilot.learn_scale)

    def see_network(s, p):
        if not p: s.net_doing = ''; return
        p.smart = s.smart and s.page in ('drive', 'network', 'guide') and s.steering; c = p.chose
        if c: s.net_doing = f"{ {1: 'Tripod', 2: 'Ripple', 3: 'Wave'}.get(c['gait'])}, step {1e3 * c['step_height']:.0f} mm, body {1e3 * c['height']:.0f} mm, {100 * math.hypot(c['vx'], c['vy']):.0f} cm/s" + ('' if time.monotonic() - s.auto.heard['depth'] < 1 else '. No depth: walking by feel')
        else: s.net_doing = '' if not p.smart else 'Waiting for: ' + ', '.join(s.auto.silent()) if s.auto.silent() else ''

    # going by itself: guide.py does it, and the assistant can ask for it in words
    def see_guide(s, p):
        g = s.guide; g.watch = (s.page == 'guide' or s.thinking) and s.connected; s.guiding = g.doing; s.stuck = g.stuck if s.steering else ''
        s.guide_note = g.doing or g.result or ('Tap the picture or the map to send it there.' if s.steering else 'The robot must be standing, and under your control. Use the orange button on the Drive page.')
        if g.blind: s.guide_note += ' Recognising things does not work on this device.'
        i = s.view.ids
        if s.page != 'guide':
            if s.drawn: s.drawn = 0; i.sight.canvas.clear(); i.chart.canvas.clear()             # they draw where they were
            return
        if time.monotonic() - s.drawn < .15: return
        s.drawn = time.monotonic(); i.sight.texture = s.video; i.sight.show(g.now_seen if s.connected else []); i.chart.show(g)

    def may_guide(s):
        if s.thinking: s.say('The assistant is busy. Press Stop first'); return False
        if not s.steering: s.say('The robot must be standing first'); return False
        return True
    def guide_to(s, task, *a): s.may_guide() and s.guide.start(task, *a)
    def go_to(s, x, y): s.guide_to('go', x, y)
    def free_it(s):
        """the button: at once, also while it walks by itself. That task then goes on"""
        if not s.steering: s.say('The robot must be standing first'); return
        s.keys.clear(); g = s.guide; n = g.get_free(); s.say('Getting free' if g.job else g.result); s.background(lambda: g.wait(n, 120) if g.task == 'free' else '', lambda r: isinstance(r, str) and r and s.say(r))
    def go_there(s, u, v):
        if not s.may_guide(): return
        at = s.guide.floor_at(u, v)
        if at: s.guide.start('go', *at)
        else: s.say('Tap the floor, or something near')
    def end_guiding(s, why='Stopped'):
        if s.thinking: s.agent.stop()
        s.guide.cancel(why)
    def new_map(s): s.end_guiding(); s.guide.forget()
    def follow_what(s, what): s.guide_to('leak' if 'gas' in what else 'follow')
    def more(s, what):
        if 'assistant' in what: s.tell(INSPECT); s.desk or s.open('chat')
        elif what.startswith('Inspect'): s.inspect()
        elif 'map' in what: s.new_map()
        else: s.make_report()
    def inspect(s):
        """the robot's own round, and the report at its end"""
        if not s.may_guide(): return
        g = s.guide; n = g.start('inspect'); s.background(lambda: (g.wait(n, 3000), g.ok)[1], lambda ok: ok is True and s.make_report())

    # the camera light, and the inspection report
    def turn_lamp(s, mode=None):
        """the next of auto, on, off"""
        if not s.pilot: return
        mode = mode or {'auto': 'on', 'on': 'off'}.get(s.lamp_mode, 'auto'); p = s.pilot
        def done(r):
            if r[0]: s.lamp_mode = mode
            else: s.say(brief(r[1]))
        s.background(lambda: p.lamp(mode), done)
    def agent_light(s, mode, percent):
        if not s.pilot: return False, 'no robot'
        r = s.pilot.lamp(mode, percent)
        if r[0]: Clock.schedule_once(lambda _: setattr(s, 'lamp_mode', mode))
        return r
    def save_report(s, title='', summary=''):
        """from any thread. Returns where it is, in words"""
        where, s.written = report.save(s.guide.notes.page(title, summary, s.guide), android if platform == 'android' else None, s.reports); return where
    def make_report(s):
        if s.writing: return
        s.writing = True
        def done(r):
            s.writing = False; s.say(f'Report saved in {short(r[1])}' if r[0] else brief(r[1]))
            if r[0]: s.open_report()
        s.background(lambda: (True, s.save_report()), done)
    def open_report(s):
        try:
            if platform == 'android': android.open_file(s.written, 'text/html')
            else: import webbrowser; webbrowser.open(pathlib.Path(s.written).as_uri())
        except Exception as e: print('opening the report:', e); s.say('Saved, but nothing here opens it')

    # photos and videos of what the robot sees
    def photo(s): s.background(lambda: (True, s.camera_.photo()), lambda r: s.say(f'Photo saved in {short(r[1])}' if r[0] else brief(r[1])))
    def film(s):
        """starts a video, or ends the one running"""
        if s.saving: return
        if not s.camera_.filming: s.background(lambda: (True, s.camera_.start()), lambda r: r[0] or s.say(brief(r[1]))); return
        s.saving = True
        def done(r): s.saving = False; s.say(f'Video saved in {short(r[1])}' if r[0] else brief(r[1]))
        s.background(lambda: (True, s.camera_.stop()), done)
    def end_film(s):
        """now, because the app is about to sleep or end"""
        try: s.camera_.filming and s.camera_.stop()
        except Exception as e: print('video:', e)

    # the assistant's providers: each keeps its own address, key and model
    def load_agent(s):
        a = s.store.get('assistant', {})
        if 'providers' not in a:                # version 0.7.0 knew only one
            old = {k: a[k] for k in ('key', 'model', 'address') if a.get(k)}; name = next((n for n, (at, _) in agent.PROVIDERS.items() if at == old.get('address', agent.ADDRESS)), 'My provider'); a = s.store['assistant'] = dict(provider=name, providers={name: old}, pictures=a.get('pictures', True))
        s.ai_pictures = a.get('pictures', True); s.agent = agent.Agent(s.guide, s.file().parent, pictures=s.ai_pictures, emote=lambda name: s.pilot.emote(name) if s.pilot else (False, 'no robot'), told=s.heard, camera=s.camera_, body=s.agent_body, light=s.agent_light, report=s.save_report); s.agent.on_due = s.due; s.agent.spare = s.ai_spare = a.get('spare', ''); s.use_provider(a.get('provider', ''), save=False)

    def provider(s): return s.store['assistant']['providers'].setdefault(s.ai_provider, {})
    def use_provider(s, name, save=True):
        a, g = s.store['assistant'], s.agent; own = [n for n in a['providers'] if n not in agent.PROVIDERS]; s.ai_providers = [*agent.PROVIDERS, *own]; s.ai_provider = a['provider'] = name if name in s.ai_providers else next(iter(agent.PROVIDERS))
        p = s.provider(); at, model = agent.PROVIDERS.get(s.ai_provider, ('', '')); g.key = p.get('key') or (agent.key_from_environment() if s.ai_provider == 'Token Harbor' else ''); g.address = s.ai_address = p.get('address') or at; g.model = s.ai_model = p.get('model') or model
        g.sees = True; s.ai_models = []; s.ai_note = ''; s.ai_own = s.ai_provider in own; s.know_key(); save and s.save_agent()

    def choose_provider(s, name):
        s.ai_adding = name == 'Add another'
        if not s.ai_adding: s.use_provider(name)
    def add_provider(s, name):
        name = ' '.join(name.split())[:30]
        if not name: s.ai_note = 'Give the new provider a name first.'; return
        if name not in s.ai_providers: s.store['assistant']['providers'][name] = {}
        s.ai_adding = False; s.use_provider(name)
        if s.ai_own and not s.ai_address: s.ai_note = f'Now enter the address of {name}, then its key.'
    def remove_provider(s):
        if s.ai_own: s.store['assistant']['providers'].pop(s.ai_provider); s.use_provider('')

    def know_key(s): s.ai_keyed = bool(s.agent.key); s.has_key = bool(s.agent.key) or agent.at_home(s.agent.address)
    def set_agent(s, key=None, model=None, address=None, pictures=None, spare=None):
        """changes the provider in use"""
        a, p, g = s.store['assistant'], s.provider(), s.agent; before = json.dumps(a)
        if spare is not None: a['spare'] = g.spare = s.ai_spare = spare
        if address and address.strip():
            new = address.strip().rstrip('/')
            if new != g.address:
                if g.key and key is None: p.pop('key', None); g.key = ''; s.ai_note = 'New address: enter the key for it too.'          # a key is only for the service it came from
                p['address'] = g.address = s.ai_address = new; g.sees = True; s.ai_models = []
        if key is not None and key.strip(): p['key'] = g.key = key.strip()
        if key == '': p.pop('key', None); g.key = ''
        if model and model.strip() and model.strip() != g.model: p['model'] = g.model = s.ai_model = model.strip(); g.sees = True
        if pictures is not None: a['pictures'] = g.pictures = s.ai_pictures = pictures
        s.know_key()
        if json.dumps(a) != before: s.save_agent()

    def save_agent(s):
        try: f = s.file(); f.touch(0o600); f.chmod(0o600); f.write_text(json.dumps(s.store))           # there are keys in it
        except OSError as e: s.ai_note = f'Could not save it: {e}'

    def try_agent(s):
        """asks the provider for its models, which also shows whether the key works"""
        s.ai_note = 'Asking the provider'; name = s.ai_provider
        def done(r):
            if name != s.ai_provider: return
            if isinstance(r, tuple): s.ai_note = f'{r[1]}.'; return
            s.ai_models = r; s.ai_note = f'It answers. {len(r)} models to choose from.' if s.ai_model in r else f'It answers, but has no model called {s.ai_model}. Choose one from the list.' if s.ai_model else 'It answers. Now choose a model from the list.'
        s.background(s.agent.models, done)

    # talking with it
    def agent_body(s, **k):
        """the posture the assistant asks for; without anything, back to what the sliders say"""
        p = s.pilot
        if p and k: p.pose(**k)
        elif p: Clock.schedule_once(lambda _: (s.set_height(s.view.ids.height.value), s.lean(), s.set_gait(s.gait)))

    @mainthread
    def heard(s, text, kind):
        """what happens while it works: a line for the Go page, and the talk"""
        if kind in ('plan', 'print'): pass
        else: s.chat = f'{s.asked}\n{brief(text[:1].upper() + text[1:], 140)}'
        s.write('steps' if kind in ('step', 'print') else kind, text[:1].upper() + text[1:])

    def write(s, kind, text):
        s.log = (s.log + [(kind, text)])[-120:]; s.talked = True; s._bubble(kind, text)
        try: s.file().with_name('talk.json').write_text(json.dumps(s.log, ensure_ascii=False))
        except OSError as e: print('talk:', e)
    def _bubble(s, kind, text):
        box, view = s.view.ids.talk, s.view.ids.talk_scroll; low = view.scroll_y < .02 or box.height <= view.height; newest = box.children[0] if box.children else None; plan = next((b for b in box.children[:40] if b.kind == 'plan'), None); steps = lambda t: [re.sub(r'^\[.\] | \(.*\)$', '', l) for l in t.split('\n')]
        if kind == 'steps' and newest and newest.kind == 'steps': newest.add(text)
        elif kind == 'plan' and plan and steps(plan.lines[-1])[0] == steps(text)[0]: plan.lines = [text]; plan.show()              # one list that is ticked off, not a new one each time
        else: [box.remove_widget(b) for b in box.children[:] if b.kind in ('hint', 'idea')]; box.add_widget(Said(kind, text))
        while len(box.children) > 90: box.remove_widget(box.children[-1])
        if low or kind == 'you': Clock.schedule_once(lambda _: setattr(view, 'scroll_y', 0), .05)

    def welcome(s):
        """an empty talk shows what one could ask"""
        if not s.log: [s.view.ids.talk.add_widget(Said(k, t)) for k, t in [('hint', 'Say what the robot should do, or take one of these:')] + [('idea', t) for t in IDEAS[ANYWHERE][:4]] + [('hint', 'More under Ideas, also for each place of the simulator.')]]
    def take(s, text): """into the field, so that it can be changed before it is sent"""; f = s.view.ids.talk_words; f.text = text; f.focus = s.desk
    def send(s, field): text, field.text = field.text, ''; s.tell(text); s.desk and Clock.schedule_once(lambda _: setattr(field, 'focus', True))
    def show_ideas(s, place):
        """a list to choose from"""
        def take(text): m.dismiss(); s.take(text)
        b = s.view.ids.ideas; wide = min(Window.width * .8, dp(640)); m = MDDropdownMenu(caller=b, position='auto', width=wide, max_height=Window.height * .7, items=[dict(text=t, on_release=lambda t=t: take(t)) for t in IDEAS[next(k for k in IDEAS if k.lower() == place.lower())]]); m.open()

    def tell(s, text):
        """a new job, or a word about the one it is doing"""
        text = text.strip()
        if not text: return
        if s.thinking:
            s.write('you', text)
            if re.fullmatch(r'(stop|halt|stopp?|cancel|abort|enough)[\s.!]*', text.lower()): s.stop_robot()
            else: s.agent.say(text)
            return
        if not s.has_key: s.chat = 'The assistant needs a key first. Enter yours under AI, Model.'; s.write('wait', 'I need a key first. Enter yours ' + ('under Settings, Assistant.' if s.desk else 'under AI, Model.')); return
        if s.unfinished and re.fullmatch(r'(go on|continue|carry on|weiter)[\s.!]*', text.lower()): s.go_on(); return
        s.write('you', text); s._work(text, lambda: s.agent.ask(text))
    def go_on(s): s.unfinished and not s.thinking and (s.write('you', 'Go on.'), s._work(s.agent.left['request'], s.agent.resume))
    def new_talk(s): s.agent.forget_talk(); s.log = []; s.view.ids.talk.clear_widgets(); s.talked = s.unfinished = False; s.chat = ''; s.file().with_name('talk.json').unlink(missing_ok=True); s.welcome()
    @mainthread
    def due(s, task):
        """something it was asked to do later"""
        if s.thinking or not s.connected: s.write('wait', f'It is time for "{task}", but ' + ('I am busy' if s.thinking else 'the robot is not there') + '.'); return
        s.write('you', f'(Planned) {task}'); s._work(task, lambda: s.agent.ask(f'This was planned for now: {task}'))
    def _work(s, text, go):
        s.thinking, s.unfinished = True, False; s.asked = f'You: {brief(text, 70)}'; s.chat = f'{s.asked}\nThinking'
        def done(r):
            s.thinking = False; s.unfinished = bool(s.agent.left); t = f'{r[1]}.' if isinstance(r, tuple) else r; s.chat = f'{s.asked}\n{t}'; s.write('answer', t + (' You can say "go on" later.' if s.unfinished else ''))
        s.background(go, done)

    # the phone's motion. It counts only while a finger holds the stick or the button, from how the phone was held at that moment
    def sense(s, *_):
        """the sensor runs only where it is used"""
        if not s.can_tilt: return
        try:
            if s.page == 'posture' or s.page == 'drive' and s.tilting:
                if not s.motion: s.motion = android.Motion()
                s.motion.start()
            elif s.motion: s.motion.stop()
        except Exception as e: print('motion:', e); asked, s.tilting, s.can_tilt = s.tilting, False, False; asked and s.say('No motion sensor on this phone')          # said only to who switched it on: else the button just goes

    def use_tilt(s, on):
        s.tilting = on
        if s.tilting: s.say('Hold the left stick, then tilt the phone to walk and turn')

    def follow(s, p):
        i = s.view.ids; s.follow_turn = 0.0; holder = i.move if s.page == 'drive' and s.tilting else i.mirror if s.page == 'posture' else None; now = s.motion.read() if s.motion and holder and holder.held and s.steering else None
        if now is None:         # let go, or the sensor went silent: stand still. Holding on after that starts afresh
            s.grip = None
            if holder is i.move: i.move.x_ = i.move.y_ = 0
            return
        if not s.grip or s.grip[0] is not holder: s.grip = holder, now, i.pitch.value, i.roll.value, p.heading
        _, start, pitch0, roll0, heading0 = s.grip; yaw, pitch, roll = tilt.moved(start, now, s.motion.right())
        if holder is i.move: i.move.x_, i.move.y_ = tilt.stick(roll), tilt.stick(-pitch); return
        i.pitch.value, i.roll.value = max(-15, min(15, pitch0 + pitch)), max(-15, min(15, roll0 + roll))
        if s.motion.has_yaw and time.monotonic() - p.imu_seen < .3:         # turns until it has turned as far as the phone
            off = math.remainder(math.radians(yaw) - (p.heading - heading0), 2 * math.pi); s.follow_turn = 0 if abs(off) < .05 else max(-1, min(1, 2.5 * off))

    def let_go_of_tilt(s): s.view.ids.move.release(); s.view.ids.mirror.held = False; s.grip = None

    def pictures(s, p):
        if p and p.jpeg_n != s.seen_jpeg and p.jpeg:
            s.seen_jpeg = p.jpeg_n
            try: s.video = CoreImage(io.BytesIO(p.jpeg), ext='jpg', nocache=True).texture
            except Exception: pass          # a damaged picture: wait for the next one
        if p and s.depth_on and p.depth_n != s.seen_depth and p.depth:
            s.seen_depth = p.depth_n; w, h, px = p.depth
            if len(px) != w * h: return
            rgb = bytearray(3 * w * h)
            for c in range(3): rgb[c::3] = px.translate(RAMP[c])
            t = s.depth if s.depth and s.depth.size == (w, h) else Texture.create(size=(w, h), colorfmt='rgb'); t.mag_filter = 'nearest'
            if t is not s.depth: t.flip_vertical()
            t.blit_buffer(bytes(rgb), colorfmt='rgb', bufferfmt='ubyte'); s.depth = t; s.view.ids.depth.canvas.ask_update()
        if not s.connected and s.video: s.video = None; s.depth = None      # never show an old picture as if it were live

    @mainthread
    def say(s, text): s.message, s.said = text, time.monotonic()

    def ask(s, what):
        p = s.pilot
        if not p: return
        s.background(lambda: p.ask(what), lambda r: None if r[0] else s.say(brief(r[1][:1].upper() + r[1][1:])))

    def play(s, title):
        """the same one again ends it"""
        p = s.pilot; name = EMOTES[title]
        if p: s.background(lambda: p.emote('' if s.emote == name else name), lambda r: None if r[0] else s.say(brief(r[1][:1].upper() + r[1][1:])))

    def stop_robot(s):
        """asks again until the robot confirms, for up to 3 s. The robot also stops by itself when it hears nothing"""
        p = s.pilot; s.keys.clear(); s.end_guiding(); s.say('Stopping')
        if not p: return
        p.drive()
        def work():
            for _ in range(6):
                r = p.ask('stop', .5)
                if r[0]: return r
            return r
        s.background(work, lambda r: s.say('Stopped' if r[0] else f'No confirmation: {r[1]}'))

    def look_away(s, near=False):
        """near: only another window is in front, on a computer. Then the hands are off, but a job that it was given goes on"""
        s.keys.clear(); s.let_go_of_tilt(); p = s.pilot
        if near and (s.thinking or s.guide.job): return
        s.end_guiding('Stopped, because the app was not in front')
        if p and p.in_control and p.mode in ('standing', 'walking', 'rising') and not p.stopped: s.background(p.let_go, lambda r: s.say('Stopped, because the app was not in front'))

    def set_gait(s, g): s.gait = g; s.pilot and s.pilot.pose(gait=g)
    def set_height(s, mm): s.pilot and s.pilot.pose(height=mm / 1000)
    def lean(s): i = s.view.ids; s.pilot and s.pilot.pose(pitch=i.pitch.value, roll=i.roll.value)
    def level(s): i = s.view.ids; i.pitch.value = i.roll.value = 0; s.lean()
    def zero_yaw(s): s.pilot and s.pilot.zero_yaw()

    def open_settings_page(s, node):
        s.page = node; box = s.view.ids.settings; box.clear_widgets(); p = s.pilot
        if node == 'connection': return
        s.where_settings = node; s.view.ids.settings_note.text = 'Reading the settings' if p and p.connected else 'No robot. Settings appear when it is connected.'
        if not p or not p.connected: return
        def done(r):
            if s.page != node: return
            if isinstance(r, tuple): s.view.ids.settings_note.text = f'Could not read the settings: {r[1]}'; return
            s.view.ids.settings_note.text = 'Changes apply at once, and the robot keeps them.'
            for q in r: box.add_widget(Setting(node, q))
            s.view.ids.scroll.scroll_y = 1
        s.background(lambda: p.settings(node), done)

    # keyboard: W A S D or arrows, Q and E to turn, space to stop
    def _key(s, code, char): return {273: 'up', 274: 'down', 275: 'right', 276: 'left', 32: 'space'}.get(code) or (chr(code) if 97 <= code <= 122 else '')
    def _typing(s): return any(isinstance(w, TextInput) and w.focus for w in s.view.walk())
    def _key_down(s, _, code, scan, char, mods):
        if s.desk and ('ctrl' in mods or 'meta' in mods):
            rows = [r[0] for r in ROWS if not isinstance(r, str)]; n = code - 49
            if 0 <= n < len(rows): s.open(rows[n]); return True
            if code == 106: s.beside = not s.beside; s.beside and s.open('chat'); return True
            return False
        if s.desk and code == 292: Window.fullscreen = False if Window.fullscreen else 'auto'; return True          # F11
        if s._typing(): return False
        k = s._key(code, char)
        if k == 'space': 'space' in s.keys or s.stop_robot(); s.keys.add(k); return True
        if k: s.keys.add(k)
    def _key_up(s, _, code, *a): s.keys.discard(s._key(code, ''))

    def on_pause(s): s.trouble.sleep(); s.look_away(); s.end_film(); s.motion and s.motion.stop(); return True
    def keep_window(s):
        if s.desk and not Window.fullscreen: s.store['window'] = list(Window.size); s.save_agent()
    def on_stop(s): s.trouble.sleep(); s.keep_window(); ExceptionManager.remove_handler(s.catch); s.leaving = True; s.end_guiding(); s.end_film(); s.guide.close(); s.motion and s.motion.stop(); s.pilot and s.pilot.close(); platform == 'android' and android.stop_router()


def main():
    if platform == 'android': LairApp().run(); return
    p = argparse.ArgumentParser(); p.add_argument('--router', default='', help='ip:port of another router to link to'); p.add_argument('--touch', action='store_true', help='the layout for fingers, as on a phone'); a = p.parse_args(); app = LairApp(a.router, desk=not a.touch)
    try: w, h = json.loads(app.file().read_text())['window']
    except (OSError, ValueError, KeyError, TypeError): w, h = dp(1280), dp(800)
    if app.desk: Window.size = max(dp(1000), w), max(dp(640), h)
    app.run()


if __name__ == '__main__': main()
