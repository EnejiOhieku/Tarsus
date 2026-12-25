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


def test_seed_changes_the_place():
    a, b, c = (SimRobot('garden', seed=k).m for k in (1, 2, 1)); assert not np.array_equal(a.hfield_data, b.hfield_data) and np.array_equal(a.hfield_data, c.hfield_data)


def test_depth_sensor_sees_the_place():
    from core import Eyes
    s = SimRobot('parlour'); s.stand_up(); rows, cols, px = s.depth(Eyes(s).packet()); assert np.mean(np.frombuffer(px, np.uint8) < 255) > .5
