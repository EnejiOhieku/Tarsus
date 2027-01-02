"""Every place loads, what lies loose stays put, and the robot stands up and walks in it."""
import numpy as np, pytest
from core import C, SimRobot, ffi, worlds


@pytest.mark.parametrize('name', worlds.NAMES)
def test_place(name):
    s = SimRobot(name, seed=1); things = [i for i in range(s.m.nbody) if s.m.body(i).name.startswith('loose')]; s.run(1, s.clear); start = s.d.xpos[things].copy(); s.stand_up()
    assert np.linalg.norm(s.d.xpos[things] - start, axis=1).max() < .03, name          # nothing falls over or slides by itself
    def walk(): c = ffi.new('struct tc_command *', C.tc_command_velocity(0, .08, 0)); c.height, c.step_height = .08, .03; s.command(c); s.clear()
    a = s.position(); s.run(5, walk); assert (s.position() - a)[1] > .22 and s.tilt() < 15 and s.mode == 'walking', (name, s.position() - a, s.tilt())
    assert not any(w.number for w in s.d.warning) and s.robot.gait.ik_errors == 0


def test_every_place_has_things_to_try():
    import robot; from ideas import ANYWHERE, IDEAS             # robot.py knows where they are
    assert set(IDEAS) == {ANYWHERE, *worlds.NAMES} and all(len(x) >= 6 and len(set(x)) == len(x) and all(len(t) < 125 and t[-1] in '.?' for t in x) for x in IDEAS.values())


def test_what_the_tasks_name_can_be_seen():
    """the gauge shows 6 bar, and the depth sensor sees the gap in the fence"""
    s = SimRobot('pipeline'); names = [s.m.mat(i).name for i in range(s.m.nmat)]; assert any(n.startswith('dial(6.0') for n in names) and sum(n.startswith("sign('V") for n in names) == 3
    import mujoco
    def hit(y): at = np.zeros(1, np.int32); return mujoco.mj_ray(s.m, s.d, np.array([-2.2, y, .15]), np.array([-1., 0, 0]), None, 1, -1, at)
    assert hit(.7) == -1 and .6 < hit(-.05) < .75 and .6 < hit(1.7) < .75           # there is no wire between y .46 and .94


@pytest.mark.parametrize('x,y,a', [(.2, 1.4, -.1), (.3, 1.71, .3)])
def test_rests_still_on_gravel(x, y, a):
    """if the feet creep, the robot takes its own slow turn for the gyro's error, and then counts every later turn wrongly"""
    s = SimRobot('pipeline'); s.d.qpos[:2] = x, y; s.d.qpos[3], s.d.qpos[6] = np.cos(a / 2), np.sin(a / 2); s.stand_up(); s.drive(1.3, .08, 0, .5); s.drive(2); h = s.heading(); s.run(8, s.clear)
    assert abs(s.heading() - h) < np.radians(.03) and abs(s.att.bias[2] - s.gyro_bias[2]) < .0003


def test_seed_changes_the_place():
    a, b, c = (SimRobot('garden', seed=k).m for k in (1, 2, 1)); assert not np.array_equal(a.hfield_data, b.hfield_data) and np.array_equal(a.hfield_data, c.hfield_data)


def test_depth_sensor_sees_the_place():
    from core import Eyes
    s = SimRobot('parlour'); s.stand_up(); rows, cols, px = s.depth(Eyes(s).packet()); assert np.mean(np.frombuffer(px, np.uint8) < 255) > .5


def test_lying_on_rough_ground_is_faster_than_real_time():
    """else its answers come too late until it stands. In processor time, so that a busy computer matters less"""
    import time, robot; from core import CROWD
    r = robot.rough('steps', .9, 1); r.run(.5); assert r.d.ncon > CROWD; t = time.process_time(); r.run(1); assert time.process_time() - t < .9
    r.stand_up(); r.run(.02); assert r.d.ncon < CROWD and r.m.opt.noslip_iterations == r.noslip > 0
