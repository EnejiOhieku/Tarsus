"""ROS 2 message encoding (CDR) for the messages Tarsus uses. Plain Python, so it also runs on a phone.

encode('Trigger_Request')              -> bytes
decode('RobotStatus', data).mode       -> attributes, nested messages too
"""
import struct
from types import SimpleNamespace as Message

# type name: fields as "name:type". Types: struct letters, s string, B[] bytes, x[] sequence, x[6] array, or another type.
TYPES = {k: [tuple(f.split(':')) for f in v.split()] for k, v in {
    'Time': 'sec:i nanosec:I', 'Header': 'stamp:Time frame_id:s',
    'Vector3': 'x:d y:d z:d', 'Quaternion': 'x:d y:d z:d w:d', 'Twist': 'linear:Vector3 angular:Vector3',
    'JointState': 'header:Header name:s[] position:d[] velocity:d[] effort:d[]',
    'Imu': 'header:Header orientation:Quaternion orientation_covariance:d[9] angular_velocity:Vector3 angular_velocity_covariance:d[9] linear_acceleration:Vector3 linear_acceleration_covariance:d[9]',
    'BatteryState': 'header:Header voltage:f temperature:f current:f charge:f capacity:f design_capacity:f percentage:f power_supply_status:B '
                    'power_supply_health:B power_supply_technology:B present:? cell_voltage:f[] cell_temperature:f[] location:s serial_number:s',
    'CompressedImage': 'header:Header format:s data:B[]',
    'Image': 'header:Header height:I width:I encoding:s is_bigendian:B step:I data:B[]',
    'BodyCommand': 'vx:f vy:f wz:f height:f roll:f pitch:f gait:B step_height:f period:f duty:f phase:f[6]',
    'Float32': 'data:f', 'Bool': 'data:?', 'Gas': 'header:Header state:B voltage:f ratio:f ppm:f alarm:f',
    'FootLoads': 'header:Header load:f[6]',
    'RobotStatus': 'header:Header mode:B owner:B faults:I stop_reason:s gait:B vx:f vy:f wz:f height:f roll:f pitch:f battery_voltage:f obstacle_distance:f '
                   'command_limited:? gait_rejected:? forward_blocked:? stabilise_enabled:? vision_ok:? clock_synchronised:? servo_errors:I ik_errors:I emote:s',
    'Emote_Request': 'name:s', 'Emote_Response': 'success:? message:s',
    'Trigger_Request': 'unused:B', 'Trigger_Response': 'success:? message:s',
    'ParameterValue': 'type:B bool_value:? integer_value:q double_value:d string_value:s byte_array_value:B[] bool_array_value:?[] integer_array_value:q[] double_array_value:d[] string_array_value:s[]',
    'Parameter': 'name:s value:ParameterValue', 'SetParametersResult': 'successful:? reason:s',
    'FloatingPointRange': 'from_value:d to_value:d step:d', 'IntegerRange': 'from_value:q to_value:q step:Q',
    'ParameterDescriptor': 'name:s type:B description:s additional_constraints:s read_only:? dynamic_typing:? floating_point_range:FloatingPointRange[] integer_range:IntegerRange[]',
    'ListParametersResult': 'names:s[] prefixes:s[]',
    'ListParameters_Request': 'prefixes:s[] depth:Q', 'ListParameters_Response': 'result:ListParametersResult',
    'GetParameters_Request': 'names:s[]', 'GetParameters_Response': 'values:ParameterValue[]',
    'DescribeParameters_Request': 'names:s[]', 'DescribeParameters_Response': 'descriptors:ParameterDescriptor[]',
    'SetParameters_Request': 'parameters:Parameter[]', 'SetParameters_Response': 'results:SetParametersResult[]',
}.items()}
SIZE = {c: struct.calcsize("<" + c) for c in "?BbifIdqQ"}


def decode(type_name, data):
    """ValueError if the message is broken"""
    at = 4
    def take(n, align=1):
        nonlocal at
        at += (4 - at) % align; start = at; at += n
        if at > len(data): raise ValueError(f'short {type_name}')
        return start
    def numbers(c, n): return list(struct.unpack_from(f'<{n}{c}', data, take(n * SIZE[c], SIZE[c]))) if n else []
    def read(t):
        if t.endswith(']'):
            t, n = t[:-1].split('['); n = int(n) if n else numbers('I', 1)[0]
            if n > len(data): raise ValueError(f'broken {type_name}')
            if t == 'B': start = take(n); return data[start:start + n]
            return numbers(t, n) if t in SIZE else [read(t) for _ in range(n)]
        if t == 's': n = numbers('I', 1)[0]; start = take(n); return bytes(data[start:start + max(0, n - 1)]).decode('utf-8', 'replace')
        if t in SIZE: return numbers(t, 1)[0]
        return Message(**{name: read(f) for name, f in TYPES[t]})
    if len(data) < 4 or data[0] != 0 or data[1] != 1: raise ValueError('not little-endian CDR')
    return read(type_name)


def encode(type_name, **fields):
    """fields not given are zero or empty; nested messages are dicts"""
    out = bytearray(b'\0\1\0\0')
    def number(c, *v): out.extend(bytes((4 - len(out)) % SIZE[c])); out.extend(struct.pack(f'<{len(v)}{c}', *v))
    def write(t, v):
        if t.endswith(']'):
            t, n = t[:-1].split('['); v = v if v is not None else [0] * int(n) if n else []
            if n: assert len(v) == int(n), f'{type_name} needs {n} values'
            else: number('I', len(v))
            if t in SIZE: v and number(t, *v)
            else: [write(t, x) for x in v]
        elif t == 's': b = (v or '').encode() + b'\0'; number('I', len(b)); out.extend(b)
        elif t in SIZE: number(t, v or 0)
        else:
            v = v or {}; unknown = set(v) - {n for n, _ in TYPES[t]}; assert not unknown, f'{t} has no {unknown}'
            for name, f in TYPES[t]: write(f, v.get(name))
    write(type_name, fields); return bytes(out)
