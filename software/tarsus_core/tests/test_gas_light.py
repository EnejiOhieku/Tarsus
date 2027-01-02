"""The gas sensor and the camera light: what the vision MCU makes of a voltage, and how bright the light gets."""
import math, random
import pytest
from tarsus_core import C, ffi

AIR = 150.                  # kohm in clean air, a typical sensor


def volts(ppm, air=AIR): return 5 * 25 / (25 + air * C.tc_gas_ratio(ppm))


class Gas:
    def __init__(s, clean=0., alarm=1000.): s.g, s.c, s.states = ffi.new('struct tc_gas *'), ffi.new('struct tc_gas_config *', (clean, alarm)), []
    def feed(s, seconds, v, noise=0.):
        rng = random.Random(1)
        for i in range(round(seconds * 10)):
            C.tc_gas_update(s.g, s.c, .1, (v(i / 10) if callable(v) else v) + rng.gauss(0, noise))
            if not s.states or s.states[-1] != s.g.state: s.states.append(s.g.state)
        return s
    def warm(s, air=AIR): return s.feed(90, lambda t: volts(0, air) + 2.5 * math.exp(-t / 12))


def test_curve():
    for ppm in (100, 300, 1000, 3000, 9000): assert C.tc_gas_ppm(C.tc_gas_ratio(ppm)) == pytest.approx(ppm, rel=.01)
    assert C.tc_gas_ppm(1) == 0 and C.tc_gas_ratio(0) == pytest.approx(1) and C.tc_gas_ppm(.001) == 10000
    assert 150 < volts(0) * 1000 < volts(1000) * 1000 < 5000 and volts(10000) * .6 < 3.1       # fits the pin


def test_warms_up_then_measures():
    g = Gas().warm(); assert g.states == [C.TC_GAS_WARMING, C.TC_GAS_CLEAR] and g.g.ppm < 60
    g.feed(10, volts(500)); assert g.g.ppm == pytest.approx(500, rel=.1) and g.g.state == C.TC_GAS_CLEAR
    g.feed(10, volts(3000), .01); assert g.g.ppm == pytest.approx(3000, rel=.15) and g.g.state == C.TC_GAS_ALARM
    g.feed(300, volts(3000)); assert g.g.ppm == pytest.approx(3000, rel=.1), 'it must not get used to the gas'
    g.feed(1, volts(900)); g.feed(5, volts(900)); assert g.g.state == C.TC_GAS_ALARM          # not low enough to end
    g.feed(10, volts(0)); assert g.g.state == C.TC_GAS_CLEAR and g.g.ppm < 20
    assert Gas().feed(300, lambda t: 1 + .5 * math.sin(t / 3)).g.state >= C.TC_GAS_CLEAR, 'a restless sensor must not warm up for ever'


def test_short_peaks_do_not_alarm():
    g = Gas().warm(); g.feed(.3, volts(4000)); g.feed(5, volts(0)); assert C.TC_GAS_ALARM not in g.states


def test_no_sensor():
    g = Gas().feed(60, .005); assert g.states == [C.TC_GAS_NO_SENSOR] and math.isnan(g.g.ppm) and math.isnan(g.g.ratio)
    g.warm(); assert g.g.state == C.TC_GAS_CLEAR
    g.feed(1, 0); assert g.g.state == C.TC_GAS_CLEAR                # a loose contact for a moment
    g.feed(3, 0); assert g.g.state == C.TC_GAS_NO_SENSOR
    g.feed(1, volts(0)); assert g.g.state == C.TC_GAS_WARMING
    g.feed(1, float('nan')); g.feed(1, 99.); assert g.g.volts <= 5


def test_switched_on_in_gas():
    """it takes the air it wakes up in as clean. Cleaner air corrects it soon, and a stored value avoids it"""
    g = Gas().warm(AIR * C.tc_gas_ratio(2000)); assert g.g.ppm < 60
    g.feed(90, volts(0)); g.feed(10, volts(2000)); assert g.g.ppm > 1500
    g = Gas(clean=AIR).warm(AIR * C.tc_gas_ratio(2000)); g.feed(3, volts(2000)); assert g.g.state == C.TC_GAS_ALARM and g.g.ppm == pytest.approx(2000, rel=.1)


def camera(ambient, near, seconds=12, mode=None, most=1., light=0., delay=.3):
    """a camera whose automatic exposure follows the light after a moment. ambient, near: brightness of the scene by day and from the full light; 1 needs the longest exposure without gain"""
    e, b, out = ffi.new('struct tc_exposure *', dict(known=True, time=1, gain=1)), ambient + 1e-4, []
    for i in range(round(seconds / .05)):
        b += (ambient + near * light + 1e-4 - b) * min(1, .05 / delay)
        if i % 4 == 0: need = 1 / b; e.time, e.gain = min(1, need), min(8, max(1, need))
        light = C.tc_light_update(light, C.TC_LIGHT_AUTO if mode is None else mode, most, e, .05); out.append(light)
    return out


def test_light_follows_the_exposure():
    assert max(camera(5, 3)) == 0 and camera(5, 3, light=1.)[-1] == 0          # daylight: stays off, goes off
    dark = camera(0, 4); assert .1 < dark[-1] < .6 and max(dark[-60:]) - min(dark[-60:]) < .02       # dark and near: as much as needed, steady
    assert camera(0, 400)[-1] < .02 and camera(0, .2)[-1] == 1                  # very near; far away: all it has
    assert camera(0, .2, most=.4)[-1] == pytest.approx(.4)
    assert dark[20] < .5, 'no flash in the face'


def test_light_by_hand():
    e = ffi.new('struct tc_exposure *')
    assert camera(5, 1, 1, C.TC_LIGHT_ON, .7)[-1] == pytest.approx(.7) and camera(0, 1, 1, C.TC_LIGHT_OFF, light=1.)[-1] == 0
    assert C.tc_light_update(.5, C.TC_LIGHT_AUTO, 1, e, .05) == .5 and C.tc_light_update(float('nan'), C.TC_LIGHT_AUTO, 1, e, .05) == 0


def test_alarm_reaches_the_buzzer():
    from test_robot import Robot
    r = Robot().standing(); beeps = lambda: sum(C.tc_robot_beep(r.r, ms) for ms in range(0, 1000, 20))
    assert beeps() == 0
    r.i.gas_alarm = True; r.tick(.1); assert beeps() == 16 and r.r.mode == C.TC_STANDING
    r.r.cfg.gas_buzzer = False; r.tick(.1); assert beeps() == 0
