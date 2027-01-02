"""Every message against ROS 2's own serializer. Run in a sourced workspace: pytest software/tarsus_core/tests/ros"""
import math, sys, pathlib
import pytest
rclpy = pytest.importorskip('rclpy')
from rclpy.serialization import deserialize_message as load, serialize_message as dump
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, CompressedImage, Image, Imu, JointState
from std_msgs.msg import Float32
from tarsus_msgs.msg import BodyCommand, FootLoads, Gas, RobotStatus
from rcl_interfaces.msg import Parameter, ParameterType as T, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, GetParameterTypes, ListParameters, SetParameters, SetParametersAtomically
from std_srvs.srv import Trigger
from tarsus_msgs.srv import Emote
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from tarsus_core import C, ffi
from test_protocols import Params
from test_robot import Robot

NOW = ffi.new('struct tc_stamp *', (12, 345))[0]


def call(f, *a, cap=4096): b = ffi.new('uint8_t[]', cap); n = f(b, cap, *a); assert n; assert f(b, n - 1, *a) == 0; f(b, cap, *a); return bytes(b[0:n])


def same(raw, cls):
    """ROS 2 writes the same bytes, except that it leaves padding undefined where we write zero, and may add some at the end"""
    m = load(raw, cls); again = dump(m); assert 0 <= len(again) - len(raw) < 12 and all(a == b or a == 0 for a, b in zip(raw[4:], again[4:])); return m


def telemetry(**k):
    d = dict(quat=[math.cos(.1), math.sin(.1), 0, 0], gyro=[1, 2, 3], accel=[4, 5, 6], battery=7.5, imu_ok=True, vision_ok=True, obstacle_seen=True, obstacle=.7, servo_errors=3); d.update(k)
    return ffi.new('struct tc_telemetry *', d)


def test_published_messages():
    q = [i / 10 for i in range(18)]; m = same(call(C.tc_msg_joint_state, NOW, q), JointState)
    assert m.header.stamp.sec == 12 and m.header.stamp.nanosec == 345 and m.name[4] == 'joint_femur_rm' and list(m.position) == pytest.approx(q)
    m = same(call(C.tc_msg_imu, NOW, telemetry()), Imu)
    assert m.header.frame_id == 'base_forward' and (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z) == (5, -4, 6) and m.angular_velocity.x == 2
    assert (m.orientation.x, m.orientation.y) == (0, pytest.approx(-math.sin(.1)))      # front up is negative pitch in ROS
    m = same(call(C.tc_msg_battery, NOW, 7.5), BatteryState); assert m.voltage == 7.5 and m.present and m.power_supply_technology == 3
    m = same(call(C.tc_msg_foot_loads, NOW, [0, .1, .2, .3, .4, .5]), FootLoads); assert m.load[5] == .5
    g = ffi.new('struct tc_gas *', dict(state=C.TC_GAS_ALARM, volts=2.5, ratio=.2, ppm=1500)); m = same(call(C.tc_msg_gas, NOW, g, 1000), Gas)
    assert (m.state, m.voltage, m.ratio, m.ppm, m.alarm) == (Gas.ALARM, 2.5, pytest.approx(.2), 1500, 1000) and m.header.frame_id == 'gas_link'
    g.state = C.TC_GAS_WARMING; m = same(call(C.tc_msg_gas, NOW, g, 1000), Gas); assert math.isnan(m.ppm) and math.isnan(m.ratio) and same(call(C.tc_msg_float, .25), Float32).data == .25
    r = Robot().walking(); m = same(call(C.tc_msg_status, NOW, r.r, telemetry()), RobotStatus)
    assert m.mode == RobotStatus.WALKING and m.owner == RobotStatus.ROS and m.gait == BodyCommand.TRIPOD and m.vx == pytest.approx(.08) and m.pitch == pytest.approx(-.2) and m.servo_errors == 3 and m.stabilise_enabled
    jpeg = b'\xff\xd8' + bytes(range(200)); m = load(call(C.tc_msg_compressed_image_head, NOW, b'cam', len(jpeg)) + jpeg, CompressedImage); assert bytes(m.data) == jpeg and m.format == 'jpeg'
    px = bytes(10000); m = load(call(C.tc_msg_depth_image_head, NOW, b'tof', 100, 100) + px, Image); assert (m.height, m.width, m.step, m.encoding, len(m.data)) == (100, 100, 100, '8UC1', 10000)
    assert same(call(C.tc_msg_trigger_reply, False, b'no'), Trigger.Response).message == 'no'


def test_emote():
    d = dump(Emote.Request(name='hula')); n = ffi.new('size_t *'); assert ffi.unpack(C.tc_msg_read_emote(d, len(d), n), n[0]) == b'hula'; assert C.tc_msg_read_emote(d, 6, n) == ffi.NULL
    assert same(call(C.tc_msg_trigger_reply, True, b'ok'), Emote.Response).message == 'ok'
    r = Robot().standing(); r.r.emote = C.TC_EMOTE_HULA; assert same(call(C.tc_msg_status, NOW, r.r, telemetry()), RobotStatus).emote == 'hula'


def test_constants_match():
    for n in ('DISARMED', 'SEATED', 'RISING', 'STANDING', 'WALKING', 'SITTING', 'FAULT'): assert getattr(C, 'TC_' + n) == getattr(RobotStatus, n)
    for n in ('TILT', 'SERVO_BUS', 'IMU', 'BATTERY_LOW', 'BATTERY_CRITICAL', 'VISION'): assert getattr(C, 'TC_FAULT_' + n) == getattr(RobotStatus, 'FAULT_' + n)
    for n in ('DEFAULT', 'TRIPOD', 'RIPPLE', 'WAVE', 'CUSTOM'): assert getattr(C, 'TC_GAIT_' + n) == getattr(BodyCommand, n)
    for n in ('NO_SENSOR', 'WARMING', 'CLEAR', 'ALARM'): assert getattr(C, 'TC_GAS_' + n) == getattr(Gas, n)
    assert (C.TC_ROS, C.TC_APP) == (RobotStatus.ROS, RobotStatus.APP)


def test_commands():
    c = ffi.new('struct tc_command *'); t = Twist(); t.linear.x, t.linear.y, t.angular.z = .1, .02, .5; d = dump(t)
    assert C.tc_msg_read_twist(d, len(d), c) and (c.vy, c.vx, c.wz) == pytest.approx((.1, -.02, .5)) and math.isnan(c.height)
    assert not C.tc_msg_read_twist(d, 30, c)
    b = BodyCommand(vx=.1, vy=.02, wz=.5, height=.07, roll=.1, pitch=.2, gait=4, step_height=.02, period=1., duty=.7, phase=[0, .1, .2, .3, .4, .5]); d = dump(b)
    assert C.tc_msg_read_body_command(d, len(d), c) and (c.vy, c.vx, c.height, c.ry, c.rx, c.gait, c.step_height, c.duty, c.phase[5]) == pytest.approx((.1, -.02, .07, .1, -.2, 4, .02, .7, .5))


def value(v):
    if isinstance(v, bool): return ParameterValue(type=T.PARAMETER_BOOL, bool_value=v)
    if isinstance(v, int): return ParameterValue(type=T.PARAMETER_INTEGER, integer_value=v)
    if isinstance(v, float): return ParameterValue(type=T.PARAMETER_DOUBLE, double_value=v)
    if isinstance(v, str): return ParameterValue(type=T.PARAMETER_STRING, string_value=v)
    return ParameterValue(type=T.PARAMETER_DOUBLE_ARRAY, double_array_value=v)


def setp(p, atomic=False, **kw):
    srv = SetParametersAtomically if atomic else SetParameters; r = srv.Request(parameters=[Parameter(name=k.replace('__', '.'), value=value(v)) for k, v in kw.items()])
    a = load(p.serve(C.TC_PARAM_SET_ATOMICALLY if atomic else C.TC_PARAM_SET, dump(r)), srv.Response); return a.result if atomic else a.results


def getp(p, *names): return load(p.serve(C.TC_PARAM_GET, dump(GetParameters.Request(names=list(names)))), GetParameters.Response).values


def test_parameter_services():
    p = Params(); names = load(p.serve(C.TC_PARAM_LIST, dump(ListParameters.Request())), ListParameters.Response).result.names; assert list(names) == p.names and len(names) > 25
    assert load(p.serve(C.TC_PARAM_LIST, dump(ListParameters.Request(prefixes=['gait', 'net']))), ListParameters.Response).result.names == [n for n in p.names if n.startswith(('gait.', 'net.'))]
    v = getp(p, 'gait.type', 'limits.forward', 'stabilise.enabled', 'telemetry.motion_rate', 'gait.custom_phase', 'limits.tilt', 'nope')
    assert (v[0].string_value, v[1].double_value, v[2].bool_value, v[3].integer_value, list(v[4].double_array_value), v[5].double_value, v[6].type) == ('tripod', .12, True, 50, [0, .5, 0, .5, 0, .5], 15., 0)
    d = load(p.serve(C.TC_PARAM_DESCRIBE, dump(DescribeParameters.Request(names=names))), DescribeParameters.Response).descriptors
    assert [x.name for x in d] == p.names and all(x.description for x in d); f = d[p.names.index('limits.forward')].floating_point_range[0]; assert (f.from_value, f.to_value) == (0, .17)
    assert d[0].additional_constraints == 'tripod, ripple, wave, custom'
    assert list(load(p.serve(C.TC_PARAM_GET_TYPES, dump(GetParameterTypes.Request(names=['gait.type', 'x']))), GetParameterTypes.Response).types) == [4, 0]
    print('describe-all answer:', len(p.serve(C.TC_PARAM_DESCRIBE, dump(DescribeParameters.Request(names=names)))), 'bytes')


def test_setting_parameters():
    p = Params(); r = setp(p, gait__type='wave', limits__forward=.1, telemetry__motion_rate=20, stabilise__enabled=False); assert all(x.successful for x in r) and p.changed and p.c.robot.gait_type == C.TC_GAIT_WAVE
    assert setp(p, limits__accel=1.)[0].reason == 'outside the allowed range' and not p.changed
    assert setp(p, limits__turn=1)[0].successful                                       # an integer for a decimal
    for bad in (dict(gait__type='gallop'), dict(limits__forward='x'), dict(limits__forward=math.nan), dict(nope=1), dict(telemetry__motion_rate=1.5), dict(net__router='nonsense'), dict(net__router='x' * 60), dict(gait__custom_phase=[0.])): assert not setp(p, **bad)[0].successful, bad
    assert setp(p, limits__tilt=10.)[0].successful and p.c.robot.max_tilt_command == pytest.approx(math.radians(10))


def test_safety_can_only_get_stricter():
    p = Params()
    for k, looser, stricter in (('command_timeout', .5, .2), ('lost_timeout', 6., 2.), ('idle_timeout', 60., 10.), ('battery_critical', 6., 6.8), ('battery_warn', 6.5, 7.2), ('tilt_fault', 60., 20.), ('obstacle_stop', .1, .5)):
        assert not setp(p, **{'safety__' + k: looser})[0].successful, k; assert setp(p, **{'safety__' + k: stricter})[0].successful, k
    v = Params('vision')
    for k, looser, stricter in (('step', .05, .02), ('slope', 20., 5.)): assert not setp(v, **{'obstacle__' + k: looser})[0].successful, k; assert setp(v, **{'obstacle__' + k: stricter})[0].successful, k
    assert setp(v, obstacle__ground=False)[0].successful and not v.c.obstacle.ground


def test_impossible_combinations_are_undone():
    p = Params(); before = bytes(ffi.buffer(p.c))
    r = setp(p, True, limits__forward=.05, gait__custom_phase=[0.] * 6, gait__type='custom'); assert not r.successful and 'unsupported' in r.reason and bytes(ffi.buffer(p.c)) == before
    assert not setp(p, body__height=.05)[0].successful or setp(p, gait__step_height=.035)[0].successful is False


def test_no_parameter_names_a_joint():
    for w in ('main', 'vision'): assert not any(k in n for n in Params(w).names for k in ('coxa', 'femur', 'tibia', 'joint', 'servo'))
