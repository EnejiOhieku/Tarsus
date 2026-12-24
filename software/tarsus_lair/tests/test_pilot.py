"""The app drives the simulated robot, without a screen: once through its own router, once through somebody else's."""
import importlib.util, time
import pytest
from conftest import free_port, wait
if not importlib.util.find_spec('mujoco'): pytest.skip('needs mujoco', allow_module_level=True)
from core import SimRobot
from pilot import BOOL, DOUBLE, STRING, Pilot
from robot import Networked, run
from rosz import ZenohLink, own_router
import threading


@pytest.fixture(scope='module', params=['app is the router', 'app joins a router', 'app and robot at linked routers'])
def w(request):
    class World: pass
    x = World(); at = f'127.0.0.1:{free_port()}'; other = None
    if request.param == 'app is the router': link = ZenohLink(listen=at)
    elif request.param == 'app joins a router': other = ZenohLink(listen=at); link = ZenohLink(at)
    else: link = own_router(port=free_port()); other = ZenohLink(listen=at); wait(link.linked)       # the app was there first
    x.p = Pilot(link); x.sim = SimRobot('flat'); x.net = Networked(x.sim, at); x.net.start(video=False)
    t = threading.Thread(target=run, args=(x.sim, x.net)); t.start()
    try: wait(lambda: x.p.connected and x.p.status.vision_ok); yield x
    finally: x.net.stop.set(); t.join(); x.p.close(); x.net.close(); other and other.close()


def test_drive_and_let_go(w):
    p = w.p; assert p.mode == 'disarmed' and p.ask('stand') == (False, 'not armed'); assert p.ask('arm')[0] and p.ask('stand')[0]; wait(lambda: p.mode == 'standing'); assert p.in_control
    p.pose(gait='ripple', height=.075); p.drive(forward=.06); wait(lambda: p.mode == 'walking'); time.sleep(2); y = w.sim.position()[1]
    assert p.status.vx == pytest.approx(.06, abs=.002) and p.status.gait == 2 and p.status.height == pytest.approx(.075, abs=.002) and y > .05
    p.drive(); wait(lambda: p.status.vx == 0); wait(lambda: p.mode == 'standing'); p.drive(turn=.5); time.sleep(1.5); assert w.sim.heading() > .2      # left is positive
    assert p.let_go()[0]; time.sleep(1.2); p.drive(forward=.06); time.sleep(.6); assert p.status.vx == 0 and p.status.stop_reason == 'stopped by the operator'
    assert p.ask('stand')[0]; p.drive(forward=.06); wait(lambda: p.status.vx > .05); p.drive()
    assert p.ask('sit')[0]; wait(lambda: p.mode == 'seated'); assert p.ask('sit')[0]; wait(lambda: p.mode == 'disarmed')
    assert max(p.feet) <= 1 and 7 < p.status.battery_voltage < 8.5 and p.depth[:2] == (100, 100) and len(p.depth[2]) == 10000


def test_settings(w):
    all_ = {q.name: q for q in w.p.settings('tarsus') + w.p.settings('tarsus_vision')}
    g = all_['gait.type']; assert g.type == STRING and g.choices == ['tripod', 'ripple', 'wave', 'custom'] and g.value == 'tripod' and g.text
    f = all_['limits.forward']; assert (f.type, f.low) == (DOUBLE, 0) and f.high == pytest.approx(.17) and f.value == pytest.approx(.12) and all_['camera.enabled'].type == BOOL
    assert w.p.change('tarsus', 'limits.forward', DOUBLE, .1) == (True, '') and w.p.limits['forward'] == .1
    ok, why = w.p.change('tarsus', 'safety.command_timeout', DOUBLE, 5.0); assert not ok and why
    assert w.p.change('tarsus', 'limits.forward', DOUBLE, .12)[0]


def test_robot_goes_silent(w):
    w.p.status = None; assert not w.p.connected and w.p.mode == 'offline' and w.p.let_go() == (True, '')
