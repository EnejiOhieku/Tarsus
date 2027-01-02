"""The trained network drives the simulated robot over rough ground through real ROS 2, with rendered depth. In a sourced
workspace, like test_ros_robot.py"""
import os, re, signal, subprocess
import pytest
pytest.importorskip('rclpy')
from test_ros_robot import HERE, Driver, Router, St, free_port, sys
from geometry_msgs.msg import Twist
from tarsus_msgs.msg import BodyCommand


@pytest.fixture(scope='module', params=['rough', 'steps'])
def w(request, tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); d = x.d = Driver(port); env = {**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'connect/endpoints=["tcp/127.0.0.1:{port}"]', 'PYTHONUNBUFFERED': '1'}; f = tmp_path_factory.mktemp('walk'); x.sim_log, log = f / 'sim', f / 'launch'
    clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}
    x.p = [subprocess.Popen([os.environ.get('SIM_PYTHON', sys.executable), str(HERE / 'robot.py'), '--router', f'127.0.0.1:{port}', '--no-video', '--world', request.param, '--level', '.9', '--truth'], env=clean, stdout=open(x.sim_log, 'w'), stderr=subprocess.STDOUT),
           subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'tarsus.launch.py', 'router:=false', 'rviz:=false', 'walk:=true'], env=env, start_new_session=True, stdout=open(log, 'w'), stderr=subprocess.STDOUT)]
    x.sent = []; d.listen(BodyCommand, '/tarsus/body_command', x.sent.append); x.want = d.n.create_publisher(Twist, '/walk/cmd_vel', 1)
    try: d.spin(until=lambda: d.st and d.st.vision_ok, timeout=30); yield x
    finally: print(x.sim_log.read_text()[-1500:], log.read_text()[-3000:]); x.p[0].terminate(); os.killpg(x.p[1].pid, signal.SIGINT); [p.wait(15) for p in x.p]; d.close(); x.router.stop()


def test_over_rough_ground_and_stop(w):
    d = w.d; go = lambda v: lambda: w.want.publish(Twist(linear=type(Twist().linear)(x=v))); d.spin(1, send=go(.09)); assert not w.sent                   # not before the robot is armed and stands
    d.up(); d.spin(15, send=go(.09)); far = float(re.findall(r'^truth (\S+)', w.sim_log.read_text(), re.M)[-1]); assert d.st.mode == St.WALKING and d.st.owner == St.ROS and not d.st.gait_rejected, d.st
    kinds = {(round(m.height, 3), round(m.step_height, 3), m.gait) for m in w.sent}; print(f'\nsimulated: {far:.2f} m of {.09 * 15:.2f} m asked, {len(kinds)} different settings'); assert far > .7 and len(kinds) > 5
    n = len(w.sent); d.spin(1); assert len(w.sent) - n < 14; n = len(w.sent); d.spin(until=lambda: d.st.stop_reason == 'commands lost' and d.st.vx == 0, timeout=3)          # the operator goes silent: so does the network, and the robot stands still
    d.spin(until=lambda: d.st.mode in (St.SITTING, St.SEATED, St.DISARMED), timeout=d.get('safety.lost_timeout').double_value + 4); assert len(w.sent) == n          # and sits down later
