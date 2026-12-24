"""Drive the simulated robot around a room and compare the map with the room. In a sourced workspace, like test_ros_robot.py.
SLAM_OUT=folder keeps the map; SLAM_ARGS adds launch arguments, such as params:=file."""
import math, os, pathlib, re, signal, subprocess, time
import numpy as np, pytest
rclpy = pytest.importorskip('rclpy')
from test_ros_robot import HERE, Driver, Router, St, free_port, sys
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy.time
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener

ROOM = eval(re.search(r'^ROOM = (.*)$', (HERE / 'core.py').read_text(), re.M)[1])       # that module needs MuJoCo, which may be in another Python
ROUTE = [(6, 0, 0), (5, 0, .6), (6, .09, 0), (5.3, 0, .6), (9, .09, 0), (5.3, 0, -.6), (6, .09, 0), (10.5, 0, .6), (8, .09, 0), (10.5, 0, .6)]       # s, m/s, rad/s


def distance_to_room(x, y):
    """m from points to the nearest wall face; ROS convention: x is the simulator's +Y, y its -X"""
    d = np.full(len(x), 9.0)
    for (cx, cy), (hx, hy) in ROOM:
        a, b = np.abs(-y - cx) - hx, np.abs(x - cy) - hy; d = np.minimum(d, np.hypot(np.maximum(a, 0), np.maximum(b, 0)) + np.abs(np.minimum(np.maximum(a, b), 0)))
    return d


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); d = x.d = Driver(port); env = {**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'connect/endpoints=["tcp/127.0.0.1:{port}"]', 'PYTHONUNBUFFERED': '1'}
    clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}; f = tmp_path_factory.mktemp('slam'); x.sim_log = f / 'sim'; log = f / 'launch'
    x.p = [subprocess.Popen([os.environ.get('SIM_PYTHON', sys.executable), str(HERE / 'robot.py'), '--router', f'127.0.0.1:{port}', '--no-video', '--world', 'room', '--truth'], env=clean, stdout=open(x.sim_log, 'w'), stderr=subprocess.STDOUT),
           subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'slam.launch.py', 'router:=false', 'rviz:=false', *os.environ.get('SLAM_ARGS', '').split()], env=env, start_new_session=True, stdout=open(log, 'w'), stderr=subprocess.STDOUT)]
    x.maps = []; d.n.create_subscription(OccupancyGrid, '/map', x.maps.append, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)); d.listen(Odometry, '/odom'); x.tf = Buffer(); x.l = TransformListener(x.tf, d.n)
    try: d.spin(until=lambda: d.st and d.st.vision_ok and '/odom' in d.last, timeout=30); yield x
    finally: print(log.read_text()[-3000:]); x.p[0].terminate(); os.killpg(x.p[1].pid, signal.SIGINT); [p.wait(15) for p in x.p]; d.close(); x.router.stop()


def where(w):
    """x, y, yaw: really, from SLAM, from odometry"""
    true = [float(v) for v in re.findall(r'^truth (\S+) (\S+) (\S+)$', w.sim_log.read_text(), re.M)[-1]]; t = w.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform; p = w.d.last['/odom'].pose.pose
    flat = lambda x, y, q: (x, y, 2 * math.atan2(q.z, q.w)); return true, flat(t.translation.x, t.translation.y, t.rotation), flat(p.position.x, p.position.y, p.orientation)


def test_map_of_a_room(w):
    d = w.d; d.up(); d.spin(2, send=lambda: d.twist()); off = []
    for seconds, v, turn in ROUTE:
        d.spin(seconds, send=lambda: d.twist(v, 0, turn)); true, *seen = where(w)
        off.append([f(a) for a in seen for f in (lambda a: math.hypot(a[0] - true[0], a[1] - true[1]) * 100, lambda a: abs(math.degrees(math.remainder(a[2] - true[2], 2 * math.pi))))])
    d.spin(3, send=lambda: d.twist()); m = w.maps[-1]; g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width); r = m.info.resolution; o = m.info.origin.position; true, here, guess = where(w)
    v, u = np.nonzero(g > 60); e = distance_to_room(o.x + (u + .5) * r, o.y + (v + .5) * r); free = np.sum(g == 0) * r * r; off = np.array(off); last = math.hypot(here[0] - true[0], here[1] - true[1]) * 100
    if os.environ.get('SLAM_OUT'): np.savez(pathlib.Path(os.environ['SLAM_OUT']) / 'map.npz', g=g, r=r, o=[o.x, o.y], true=true, here=here, guess=guess)
    print(f'\nsimulated: {len(e)} wall cells, median error {np.median(e) * 100:.1f} cm, within 8 cm {np.mean(e < .08) * 100:.0f} %, open floor {free:.1f} m2, SLAM off by {last:.1f} cm at the end\nafter each leg: SLAM cm, deg, odometry cm, deg\n{off.round(1)}')
    assert len(e) > 150 and np.mean(e < .08) > .85 and free > 2 and last < 12 and off[:, 0].max() < 20 and off[:, 1].max() < 10
