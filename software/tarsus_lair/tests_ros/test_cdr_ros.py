"""The app's message encoding against ROS 2's own. Run in a sourced workspace."""
import importlib, math
import pytest
rclpy = pytest.importorskip('rclpy')
from rclpy.serialization import deserialize_message, serialize_message
import pathlib, sys; sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from cdr import TYPES, decode, encode

PLACE = {'geometry_msgs.msg': ['Twist'], 'sensor_msgs.msg': ['JointState', 'Imu', 'BatteryState', 'CompressedImage', 'Image'], 'tarsus_msgs.msg': ['BodyCommand', 'FootLoads', 'Gas', 'RobotStatus'], 'std_msgs.msg': ['Float32', 'Bool'],
         'std_srvs.srv': ['Trigger'], 'rcl_interfaces.srv': ['ListParameters', 'GetParameters', 'DescribeParameters', 'SetParameters']}
CASES = [(p, c, part) for p, cs in PLACE.items() for c in cs for part in (('',) if p.endswith('msg') else ('Request', 'Response'))]


def fill(m, depth=0):
    """a different value in every field"""
    n = 1
    for name, t in m.get_fields_and_field_types().items():
        n += 1; v = getattr(m, name)
        if name == 'structure_needs_at_least_one_member': continue
        if isinstance(v, bool): setattr(m, name, True)
        elif isinstance(v, (int, float)): setattr(m, name, type(v)(n + .5))
        elif isinstance(v, str): setattr(m, name, 'x' * n)
        elif hasattr(v, 'get_fields_and_field_types'): fill(v, depth + 1)
        elif t.startswith('sequence<') and '/' in t:
            pkg, cls = t[9:-1].split(',')[0].split('/'); c = getattr(importlib.import_module(pkg + '.msg'), cls); setattr(m, name, [fill(c()), fill(c())][:1 if ',' in t else 2])
        elif t == 'sequence<string>': setattr(m, name, ['a', 'bcd'])
        elif t == 'sequence<boolean>': setattr(m, name, [True, False, True])
        elif t == 'sequence<octet>': setattr(m, name, [b'\1', b'\2'])
        elif t.startswith('sequence'): setattr(m, name, [1, 2, 3] if 'int' in t else [1., 2., 3.])
        else: setattr(m, name, [float(i) for i in range(len(v))])
    return m


def plain(x):
    if hasattr(x, '__dict__') and not hasattr(x, 'get_fields_and_field_types'): return {k: plain(v) for k, v in vars(x).items()}
    if hasattr(x, 'get_fields_and_field_types'): return {k: plain(getattr(x, k)) for k in x.get_fields_and_field_types() if k != 'structure_needs_at_least_one_member'}
    if isinstance(x, (bytes, bytearray)): return list(x)
    if hasattr(x, 'tolist'): x = x.tolist()
    if isinstance(x, (list, tuple)): return [y[0] if isinstance(y, bytes) else plain(y) for y in x]
    return x


@pytest.mark.parametrize('place,name,part', CASES, ids=lambda x: x)
def test_both_ways(place, name, part):
    cls = getattr(importlib.import_module(place), name); ours = f'{name}_{part}' if part else name; cls = getattr(cls, part) if part else cls
    m = fill(cls()); got = plain(decode(ours, serialize_message(m))); want = plain(m); got.pop('unused', None)
    assert got == want
    assert plain(deserialize_message(encode(ours, **got), cls)) == want


def test_broken_messages_are_refused():
    raw = encode('RobotStatus', stop_reason='x' * 20)
    for n in range(len(raw)):
        with pytest.raises(ValueError): decode('RobotStatus', raw[:n])
    with pytest.raises(ValueError): decode('ListParameters_Response', b'\0\1\0\0\xff\xff\xff\x7f')
