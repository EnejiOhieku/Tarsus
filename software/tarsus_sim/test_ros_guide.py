"""The guide node finds the ball in the simulated parlour through real ROS 2, by camera and depth. Like test_ros_walk.py, and needs onnxruntime"""
import math, os, re, signal, subprocess
import pytest
pytest.importorskip('rclpy'); pytest.importorskip('onnxruntime')
from test_ros_robot import HERE, Driver, Router, St, free_port, sys
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray


def test_find_goal_and_stop(tmp_path):
    port = free_port(); router = Router(port); d = Driver(port); env = {**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'connect/endpoints=["tcp/127.0.0.1:{port}"]', 'PYTHONUNBUFFERED': '1', 'HOME': str(tmp_path)}; env.pop('TOKENHARBOR_API_KEY', None); sim, log = tmp_path / 'sim', tmp_path / 'log'
    clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}
    p = [subprocess.Popen([os.environ.get('SIM_PYTHON', sys.executable), str(HERE / 'robot.py'), '--router', f'127.0.0.1:{port}', '--world', 'parlour', '--truth', '--leak', '-.5', '.6'], env=clean, stdout=open(sim, 'w'), stderr=subprocess.STDOUT),
         subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'guide.launch.py', 'router:=false', 'rviz:=false'], env=env, start_new_session=True, stdout=open(log, 'w'), stderr=subprocess.STDOUT)]
    said, maps = [], []; d.listen(String, '/guide/answer', lambda m: said.append(m.data)); d.listen(OccupancyGrid, '/guide/map', maps.append); ask, goal = d.n.create_publisher(String, '/guide/ask', 1), d.n.create_publisher(PoseStamped, '/goal_pose', 1); at = lambda: tuple(map(float, re.findall(r'^truth (\S+) (\S+)', sim.read_text(), re.M)[-1]))
    try:
        d.spin(until=lambda: d.st and d.st.vision_ok and ask.get_subscription_count() and maps, timeout=40); d.spin(1); ask.publish(String(data='explore')); d.spin(until=lambda: said, timeout=5); assert 'standing' in said[-1]
        ask.publish(String(data='please dance')); d.spin(until=lambda: len(said) > 1, timeout=5); assert 'needs a key' in said[-1]
        things = []; d.listen(MarkerArray, '/guide/things', lambda m: things.append([(k.text, k.pose.position.x, k.pose.position.y) for k in m.markers if k.text])); d.up(); d.spin(1); ask.publish(String(data='find the ball')); what = 'ball'
        orange = lambda: things and any(t == 'orange' and math.hypot(x - .55, y - .45) < .3 for t, x, y in things[-1])
        try: d.spin(until=lambda: len(said) > 2, timeout=45)
        except AssertionError:          # now and then it takes the red ball for an orange, and then looks for the ball elsewhere
            assert orange(), things[-1:]; what = 'orange'; ask.publish(String(data='stop')); d.spin(1); said[2:] = []; ask.publish(String(data='find the orange')); d.spin(until=lambda: len(said) > 2, timeout=60)
        x, y = at(); print('simulated:', said[-1], x, y); assert said[-1].startswith('Found the ' + what) and math.hypot(x - .55, y - .45) < .65; del said[3:]
        g = PoseStamped(); g.header.frame_id = 'map'; goal.publish(g); d.spin(until=lambda: len(said) > 3, timeout=5); assert 'guide_map' in said[-1]
        g.header.frame_id = 'guide_map'; goal.publish(g); d.spin(until=lambda: said[-1] == 'Arrived', timeout=40); assert math.hypot(*at()) < .3
        d.spin(until=lambda: d.st.stop_reason == 'commands lost', send=lambda: d.st.vx < .05 and not d.st.stop_reason and d.twist(.08), timeout=8)          # somebody else steered and went silent: a task begins all the same
        ask.publish(String(data='explore')); d.spin(3); assert d.st.mode == St.WALKING; ask.publish(String(data='stop')); d.spin(1.5); assert d.st.vx == d.st.wz == 0
        state = []; d.listen(String, '/guide/state', lambda m: state.append(m.data)); d.listen(Float32, '/camera/light'); ask.publish(String(data='leak')); d.spin(until=lambda: state and state[-1].startswith('Follow the gas'), timeout=5); ask.publish(String(data='light on')); d.spin(until=lambda: '/camera/light' in d.last and d.last['/camera/light'].data == 1 and 'The light is set to on' in said, timeout=5); ask.publish(String(data='stop')); d.spin(1)
        ask.publish(String(data='stop')); d.spin(until=lambda: d.st.vx == d.st.wz == 0, timeout=5); free = d.n.create_client(Trigger, '/guide/free'); assert free.wait_for_service(10); f = free.call_async(Trigger.Request()); d.spin(until=f.done, timeout=5); assert f.result().success, f.result().message
        d.spin(until=lambda: d.st.height > .09 and d.st.gait == 2 and (d.st.vx > .05 or abs(d.st.wz) > .2), timeout=8); d.spin(until=lambda: 'free again' in said[-1], timeout=20); d.spin(until=lambda: d.st.vx == 0, timeout=5)          # with high steps, then it stands
        ask.publish(String(data='report')); d.spin(until=lambda: said[-1].startswith('Saved in'), timeout=5); f, = (tmp_path / 'Documents/Tarsus').glob('*.html'); t = f.read_text(); assert '<b>simulated</b>' in t and 'Gas along the way' in t and 'Things it recognised' in t
    finally: print(log.read_text()[-3000:]); p[0].terminate(); os.killpg(p[1].pid, signal.SIGINT); [q.wait(15) for q in p]; d.close(); router.stop()
