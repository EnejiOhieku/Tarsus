"""The network half of the vision firmware, as a Linux program, against real ROS 2 Lyrical.

    cmake -S software/tarsus_vision_firmware/tests/host -B build_native && cmake --build build_native -j
    VISION_HOST=build_native/vision_host pytest software/tarsus_vision_firmware/tests
"""
import os, pathlib, subprocess, sys, time
import pytest
pytest.importorskip('rclpy')
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'tarsus_firmware/tests'))
from ros_robot import Driver, Router, free_port
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Float32
from tarsus_msgs.msg import Gas
from rcl_interfaces.srv import ListParameters

EXE = os.environ.get('VISION_HOST')
pytestmark = pytest.mark.skipif(not EXE, reason='set VISION_HOST to the host build')
VIDEO, DEPTH, NODE = '/camera/image/compressed', '/depth/image_raw', '/tarsus_vision'


@pytest.fixture(scope='module')
def w(tmp_path_factory):
    class World: pass
    x = World(); port = free_port(); x.router = Router(port); x.d = Driver(port); x.log = tmp_path_factory.mktemp('v') / 'log'
    x.seen = {VIDEO: [], DEPTH: []}; x.d.listen(CompressedImage, VIDEO, lambda m: x.seen[VIDEO].append(m.data[2])); x.d.listen(Image, DEPTH, lambda m: x.seen[DEPTH].append(m.data[0]))        # the counter in each
    x.d.listen(Gas, '/gas'); x.d.listen(Float32, '/camera/light')
    x.p = subprocess.Popen([EXE, f'127.0.0.1:{port}'], stdout=open(x.log, 'w'), stderr=subprocess.STDOUT)
    x.d.spin(until=lambda: VIDEO in x.d.last and DEPTH in x.d.last); yield x
    assert x.p.poll() is None, 'the program crashed'; x.p.kill(); x.d.close(); x.router.stop()


def test_streams_arrive_whole(w):
    v, z = w.d.last[VIDEO], w.d.last[DEPTH]; b = bytes(v.data); i = (b[2] - 14) % 256
    assert v.format == 'jpeg' and v.header.frame_id == 'camera_optical_frame' and abs(v.header.stamp.sec - time.time()) < 3
    assert b == b'\xff\xd8' + bytes((k * 7 + i) % 256 for k in range(2, 40000))
    assert (z.height, z.width, z.step, z.encoding, z.header.frame_id) == (100, 100, 100, '8UC1', 'depth_optical_frame') and len(z.data) == 10000 and len(set(z.data)) == 1
    for v in w.seen.values(): v.clear()
    w.d.spin(4)
    for name, v in w.seen.items(): assert len(v) > 48 and sum((b - a) % 256 != 1 for a, b in zip(v, v[1:])) <= 1, (name, len(v), v)      # 15 per second, and the two streams do not push each other out


def test_parameters(w):
    names = w.d.call(ListParameters, NODE + '/list_parameters').result.names
    assert {'camera.size', 'camera.quality', 'depth.binning', 'obstacle.min_pixels', 'obstacle.ground', 'obstacle.step', 'obstacle.slope', 'net.router'} <= set(names)
    assert w.d.get('depth.unit_mm', NODE).integer_value == 9
    assert w.d.set('camera.fps', 5, NODE).successful and w.d.set('depth.enabled', False, NODE).successful
    w.d.spin(.5); w.d.count.clear(); w.d.spin(3); assert 12 <= w.d.count[VIDEO] <= 17 and DEPTH not in w.d.count
    assert w.d.set('camera.fps', 15, NODE).successful and w.d.set('depth.enabled', True, NODE).successful
    r = w.d.set('depth.binning', 3, NODE); assert not r.successful and r.reason
    assert w.d.set('camera.size', 'SVGA', NODE).successful or w.d.set('camera.size', '800x600', NODE).successful
    assert 'changed 1' in w.log.read_text()


def test_gas_and_light(w):
    w.d.spin(until=lambda: '/gas' in w.d.last and w.d.last['/gas'].state == Gas.ALARM and '/camera/light' in w.d.last, timeout=15); g = w.d.last['/gas']
    assert g.ppm == 1500 and g.alarm == 1000 and g.header.frame_id == 'gas_link' and abs(g.header.stamp.sec - time.time()) < 3 and w.d.last['/camera/light'].data == .25
    assert w.d.get('light.mode', NODE).string_value == 'auto' and w.d.set('light.mode', 'on', NODE).successful and not w.d.set('light.mode', 'disco', NODE).successful
    assert w.d.set('gas.alarm', 2000., NODE).successful; w.d.spin(.5); assert w.d.last['/gas'].alarm == 2000 and w.d.set('gas.alarm', 1000., NODE).successful


def test_ros2_tools_see_the_node(w):
    r = subprocess.run(['ros2', 'topic', 'info', DEPTH, '--no-daemon', '--spin-time', '3', '--verbose'], capture_output=True, text=True, timeout=30).stdout
    assert 'sensor_msgs/msg/Image' in r and 'Node name: tarsus_vision' in r


def test_router_restart(w):
    w.router.stop(); time.sleep(1.5); w.router.start(); w.d.count.clear()
    w.d.spin(until=lambda: w.d.count.get(VIDEO, 0) > 5 and w.d.count.get(DEPTH, 0) > 5, timeout=20)
    assert w.log.read_text().count('connected') == 2


def test_finds_a_router_by_itself(tmp_path):
    port = free_port(); r = Router(port, search=True); log = tmp_path / 'log'; p = subprocess.Popen([EXE, 'search'], stdout=open(log, 'w'), stderr=subprocess.STDOUT); end = time.time() + 10
    while time.time() < end and 'connected' not in log.read_text(): time.sleep(.1)
    p.kill(); r.stop(); assert 'connected' in log.read_text()
