"""Test helper: a private Zenoh router, a robot process, and a ROS 2 node that drives it. Shared with the simulator's tests."""
import os, pathlib, signal, socket, subprocess, time
import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters, SetParameters
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger
from tarsus_msgs.msg import BodyCommand, RobotStatus as St


def free_port():
    with socket.socket() as s: s.bind(('127.0.0.1', 0)); return s.getsockname()[1]


class Router:
    def __init__(s, port, search=False): s.port, s.extra = port, ';scouting/multicast/enabled=true' if search else ''; s.start()
    def start(s):
        from ament_index_python.packages import get_package_prefix
        exe = pathlib.Path(get_package_prefix('rmw_zenoh_cpp')) / 'lib/rmw_zenoh_cpp/rmw_zenohd'
        s.p = subprocess.Popen([str(exe)], env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'listen/endpoints=["tcp/0.0.0.0:{s.port}"]{s.extra}'}, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.time() + 10
        while time.time() < end:
            try: socket.create_connection(('127.0.0.1', s.port), .2).close(); return
            except OSError: time.sleep(.05)
        raise RuntimeError('router did not start')
    def stop(s): s.p.send_signal(signal.SIGINT); s.p.wait(5)


class Driver:
    """A ROS 2 node with everything a test needs"""
    def __init__(s, port):
        os.environ['ZENOH_CONFIG_OVERRIDE'] = f'connect/endpoints=["tcp/127.0.0.1:{port}"]'; os.environ['ZENOH_ROUTER_CHECK_ATTEMPTS'] = '20'
        rclpy.init(); s.n = rclpy.create_node('tester'); s.st = None; s.clients = {}; s.count = {}; s.last = {}; s.history = []
        s.vel = s.n.create_publisher(Twist, '/cmd_vel', 1); s.body = {k: s.n.create_publisher(BodyCommand, k, 1) for k in ('/tarsus/body_command', '/tarsus/app/body_command')}
        s.listen(St, '/tarsus/status', s._status)

    def _status(s, m):
        if not s.history or s.history[-1][1] != m.mode: s.history.append((time.time(), m.mode))
        s.st = m; s.status_at = time.time()

    def listen(s, cls, topic, also=None):
        def got(m): s.count[topic] = s.count.get(topic, 0) + 1; s.last[topic] = m; also and also(m)
        s.n.create_subscription(cls, topic, got, qos_profile_sensor_data)

    def spin(s, seconds=0, until=None, send=None, timeout=15):
        """run for a time, or until a condition holds, sending a command at 20 Hz meanwhile"""
        end = time.time() + (timeout if until else seconds); due = 0
        while time.time() < end:
            if send and time.time() >= due: due = time.time() + .05; send()
            rclpy.spin_once(s.n, timeout_sec=.01)
            if until and until(): return True
        assert not until, f'timed out; last status {s.st}'

    def call(s, cls, name, req=None, timeout=5):
        """keeps its clients: with a new one for each call, the Zenoh session of this node hung in about one of five runs of a test file"""
        c = s.clients.get(name) or s.clients.setdefault(name, s.n.create_client(cls, name)); assert c.wait_for_service(timeout), name; f = c.call_async(req or cls.Request()); s.spin(until=f.done, timeout=timeout); return f.result()

    def ask(s, name): return s.call(Trigger, name)
    def twist(s, x=0., y=0., w=0.): m = Twist(); m.linear.x, m.linear.y, m.angular.z = float(x), float(y), float(w); s.vel.publish(m)

    def command(s, topic='/tarsus/body_command', **kw):
        nan = float('nan'); m = BodyCommand(height=nan, roll=nan, pitch=nan, step_height=nan, period=nan, duty=nan, phase=[nan] * 6)
        for k, v in kw.items(): setattr(m, k, v)
        s.body[topic].publish(m)

    def mode(s, m): return lambda: s.st and s.st.mode == m
    def up(s, prefix='/tarsus'): r = s.ask(prefix + '/arm'); assert r.success, r.message; assert s.ask(prefix + '/stand').success; s.spin(until=s.mode(St.STANDING))
    def get(s, name, node='/tarsus'): return s.call(GetParameters, node + '/get_parameters', GetParameters.Request(names=[name])).values[0]

    def set(s, name, v, node='/tarsus'):
        p = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=v) if isinstance(v, str) else ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=v) if isinstance(v, bool) else \
            ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=v) if isinstance(v, int) else ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=v)
        return s.call(SetParameters, node + '/set_parameters', SetParameters.Request(parameters=[Parameter(name=name, value=p)])).results[0]

    def close(s): s.n.destroy_node(); rclpy.shutdown()
