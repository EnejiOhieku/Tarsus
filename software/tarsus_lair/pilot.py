"""What the app knows about the robot and can ask of it. No user interface here, so scripts and tests can use it too.

    p = Pilot(ZenohLink('192.168.1.5:7447')); p.ask('arm'); p.ask('stand'); p.drive(forward=.05)
"""
import math, threading, time
from types import SimpleNamespace
from cdr import decode, encode
from rosz import Node

MODES = ('disarmed', 'seated', 'rising', 'standing', 'walking', 'sitting', 'fault')
NOBODY, ROS, APP = 0, 1, 2
GAITS = {'robot setting': 0, 'tripod': 1, 'ripple': 2, 'wave': 3}
EMOTES = {'Wave hello': 'hello', 'Bow': 'bow', 'Wiggle': 'wiggle', 'Push-ups': 'pushups', 'Spider threat': 'threat', 'Leg ripple': 'ripple', 'Hula': 'hula', 'Twist': 'twist', 'Stomp': 'stomp', 'Full dance': 'dance'}
FAULTS = {1: 'tipped over', 2: 'servo driver does not answer', 4: 'IMU does not answer', 8: 'battery low', 16: 'battery empty', 32: 'no depth sensor'}
NAN = float('nan')
BOOL, INT, DOUBLE, STRING, DOUBLES = 1, 2, 3, 4, 8          # ROS parameter types
FIELD = {BOOL: 'bool_value', INT: 'integer_value', DOUBLE: 'double_value', STRING: 'string_value', DOUBLES: 'double_array_value'}


LOST = 'commands lost'          # the robot's word for it: it stands and waits, and walks on when it hears commands again
GONE, HOLD = 2.5, 6.0           # s without a word from the robot: then it counts as gone; so long it is told what to do all the same


class Late:
    """how much later a message comes than the quickest ones did. The robot's clock and ours need not agree"""
    def __init__(s): s.least, s.at, s.now = None, 0.0, 0.0
    def __call__(s, stamp):
        t = time.monotonic(); d = t - stamp.sec - stamp.nanosec * 1e-9
        s.least = d if s.least is None or d < s.least or d - s.least > 30 else s.least + 1e-4 * (t - s.at); s.at = t; s.now = d - s.least; return s.now


class Pilot:
    def __init__(s, link, domain=0):
        s.node = Node(link, 'tarsus_lair', domain); s.closed = threading.Event(); s.lock = threading.Lock()
        s.status, s.seen, s.battery, s.feet, s.imu, s.jpeg, s.depth = None, 0.0, NAN, [0.0] * 6, None, None, None      # the newest of each
        s.joints = None; s.jpeg_n = s.depth_n = 0; s.want = SimpleNamespace(forward=0.0, left=0.0, turn=0.0, height=NAN, pitch=0.0, roll=0.0, gait=0); s.heading = s.north = s.imu_seen = 0.0; s.auto, s.smart, s.chose = None, False, None; s.guide = s.camera = None; s.scaled = s.simulated = False; s.gas = s.light = None; s.limits = dict(forward=.12, sideways=.10, turn=.8)
        def on(topic, type_, use, keep=4): s.node.subscribe(topic, type_, lambda d: use(decode(type_.split('/')[1], d)), keep)
        s.heard = s.jpeg_at = 0.0; s.late_depth, s.late_video, s.late = Late(), Late(), Late()
        on('tarsus/status', 'tarsus_msgs/RobotStatus', s._status); on('foot_loads', 'tarsus_msgs/FootLoads', s._feet)
        on('imu', 'sensor_msgs/Imu', s._imu)
        on('joint_states', 'sensor_msgs/JointState', lambda m: setattr(s, 'joints', m.position), 1)
        on('camera/image/compressed', 'sensor_msgs/CompressedImage', s._jpeg, 1); on('depth/image_raw', 'sensor_msgs/Image', s._depth, 1)          # of pictures only the newest: an old one is worse than none
        on('gas', 'tarsus_msgs/Gas', s._gas); on('camera/light', 'std_msgs/Float32', lambda m: setattr(s, 'light', m.data), 1); on('simulated', 'std_msgs/Bool', s._simulated, 1)
        s._body = s.node.publish('tarsus/app/body_command', 'tarsus_msgs/BodyCommand', first=True)
        s._ask = {k: s.node.client(f'tarsus/{"" if k == "stop" else "app/"}{k}', 'std_srvs/Trigger') for k in ('arm', 'stand', 'sit', 'clear_fault', 'stop')}
        s._ask['emote'] = s.node.client('tarsus/app/emote', 'tarsus_msgs/Emote')
        s._param = {(n, k): s.node.client(f'{n}/{f}', f'rcl_interfaces/{k}') for n in ('tarsus', 'tarsus_vision') for k, f in
                    (('ListParameters', 'list_parameters'), ('DescribeParameters', 'describe_parameters'), ('GetParameters', 'get_parameters'), ('SetParameters', 'set_parameters'))}
        s.thread = threading.Thread(target=s._send, daemon=True); s.thread.start()

    # guide is a guide.Guide: while it has a task, its speeds count instead of drive()'s
    # auto is a network.Autopilot, smart lets it choose how to walk, chose is what it chose last
    def _status(s, m):
        s.status, s.seen = m, time.monotonic(); s.heard = s.seen; s.late(m.header.stamp)
        up = s.mode in ('standing', 'walking')
        if s.auto: s.auto.status(m, up)
        if s.guide: s.guide.status(m, up and s.in_control)
    def _feet(s, m):
        s.feet = m.load
        if s.auto: s.auto.feet(m.load)
        if s.guide: s.guide.feet(m.load)
    def _imu(s, m): q = m.orientation; s.imu = m; s.imu_seen = s.heard = time.monotonic(); s.auto and s.auto.imu(m); s.guide and s.guide.imu(m); s.heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def angles(s):
        """yaw, pitch, roll in degrees: turned left, nose up and right side down are positive. Measured by the robot's IMU. It has
        no compass, so yaw counts from zero_yaw() and drifts slowly"""
        return math.degrees(math.remainder(s.heading - s.north, 2 * math.pi)), -math.degrees(s.status.pitch), math.degrees(s.status.roll)
    def zero_yaw(s): s.north = s.heading

    def _jpeg(s, m): s.jpeg = bytes(m.data); s.jpeg_n += 1; late = s.late_video(m.header.stamp); s.jpeg_at = time.monotonic() - late; s.guide and s.guide.picture(s.jpeg, late); s.camera and s.camera.show(s.jpeg)
    def _depth(s, m): s.depth = (m.width, m.height, bytes(m.data)); s.depth_n += 1; s.auto and s.auto.depth(*s.depth); late = s.late_depth(m.header.stamp); s.guide and s.guide.depth(*s.depth, late)

    def _gas(s, m): s.gas = m; s.guide and s.guide.gas(m)
    def _simulated(s, m):
        s.simulated = m.data
        if s.guide: s.guide.notes.simulated = m.data

    @property
    def connected(s): return s.status is not None and time.monotonic() - s.heard < GONE
    @property
    def weak(s): return s.connected and time.monotonic() - s.heard > .6
    @property
    def picture_age(s): return time.monotonic() - s.jpeg_at if s.jpeg else 0.0
    @property
    def stopped(s):
        """why it will not walk until somebody asks it to stand again, or ''. A gap in the link is no such reason"""
        return '' if s.status is None or s.status.stop_reason == LOST and s.mode in ('standing', 'walking') else s.status.stop_reason
    @property
    def mode(s): return MODES[s.status.mode] if s.connected and s.status.mode < len(MODES) else 'offline'
    @property
    def in_control(s): return s.connected and s.status.owner == APP

    def drive(s, forward=0.0, left=0.0, turn=0.0):
        """m/s and rad/s. Sent 20 times a second until changed, but only while the app is in control"""
        with s.lock: s.want.forward, s.want.left, s.want.turn = forward, left, turn

    def pose(s, height=None, gait=None, pitch=None, roll=None):
        """m, a name from GAITS, and degrees: nose up and right side down are positive"""
        with s.lock:
            if pitch is not None: s.want.pitch = -math.radians(pitch)      # ROS counts nose down
            if roll is not None: s.want.roll = math.radians(roll)
            if height is not None: s.want.height = height
            if gait is not None: s.want.gait = GAITS[gait]

    def _send(s):
        while not s.closed.wait(.05):
            m = s.status            # what it said last, even if that is a while ago: it may hear us although we do not hear it. It takes nothing from who is not in control
            if not m or m.owner != APP or MODES[min(m.mode, 6)] not in ('standing', 'walking') or time.monotonic() - s.heard > HOLD: s.chose = None; continue
            with s.lock: w = SimpleNamespace(**vars(s.want))
            go, how = (s.guide.want, s.guide.how) if s.guide else (None, None)
            if go: w.forward, w.left, w.turn = (max(-l, min(l, v)) for v, l in zip(go, (s.limits['forward'], s.limits['sideways'], s.limits['turn'])))
            if go and how:                  # getting free: its own way of walking, also with the network switched on
                s.chose = None; s._body(encode('BodyCommand', **dict(dict(vx=w.forward, vy=w.left, wz=w.turn, roll=0., pitch=0., step_height=NAN, period=NAN, duty=NAN, phase=[NAN] * 6), **how))); continue
            if s.auto and s.smart and not s.status.emote:
                try: s.chose = s.auto.decide((w.forward, w.left, w.turn))
                except Exception as e: print('network:', e); s.chose = None
                if s.chose: s._body(encode('BodyCommand', **s.chose, phase=[NAN] * 6))         # else silence: the robot stops by itself when a sense is missing
                continue
            s.chose = None
            s._body(encode('BodyCommand', vx=w.forward, vy=w.left, wz=w.turn, height=w.height, roll=w.roll, pitch=w.pitch, gait=w.gait, step_height=NAN, period=NAN, duty=NAN, phase=[NAN] * 6))

    def ask(s, what, timeout=2.0):
        """arm, stand, sit, stop or clear_fault. Waits; returns (done, reason)"""
        try: r = s._ask[what](encode('Trigger_Request'), timeout).result(timeout + 1)
        except Exception as e: return False, str(e) or 'the robot did not answer'
        if r is None: return False, 'the robot did not answer'
        m = decode('Trigger_Response', r); return m.success, m.message

    def emote(s, name):
        """one of EMOTES' values, or '' to end the one playing. Waits; returns (accepted, reason)"""
        s.drive()           # a moving stick would end it at once
        try: r = s._ask['emote'](encode('Emote_Request', name=name), 2.0).result(3)
        except Exception as e: return False, str(e) or 'the robot did not answer'
        if r is None: return False, 'the robot did not answer'
        m = decode('Emote_Response', r); return m.success, m.message

    def let_go(s):
        """the person can no longer see or steer: stop now"""
        s.drive()
        return s.ask('stop') if s.in_control and s.mode in ('standing', 'walking', 'rising') else (True, '')

    # settings
    def _call(s, node, kind, **fields):
        r = s._param[node, kind](encode(kind + '_Request', **fields), 3.0).result(4)
        if r is None: raise TimeoutError(f'{node} did not answer')
        return decode(kind + '_Response', r)

    def settings(s, node):
        """every parameter of 'tarsus' or 'tarsus_vision': name, type, text, value, low, high, choices"""
        names = s._call(node, 'ListParameters').result.names; out = []
        for i in range(0, len(names), 8):
            part = names[i:i + 8]
            for d, v in zip(s._call(node, 'DescribeParameters', names=part).descriptors, s._call(node, 'GetParameters', names=part).values):
                r = (d.floating_point_range or d.integer_range or [None])[0]; c = d.additional_constraints.removeprefix('one of: ') if d.type == STRING else ''
                out.append(SimpleNamespace(name=d.name, type=d.type, text=d.description, value=getattr(v, FIELD[d.type]), low=r and r.from_value, high=r and r.to_value, choices=c.split(', ') if c else []))
        for p in out:
            if p.name.startswith('limits.') and p.name[7:] in s.limits: s.limits[p.name[7:]] = p.value
        return out

    def change(s, node, name, type_, value):
        """returns (done, reason)"""
        try: r = s._call(node, 'SetParameters', parameters=[dict(name=name, value={'type': type_, FIELD[type_]: value})]).results[0]
        except Exception as e: return False, str(e) or 'the robot did not answer'
        if r.successful and name == 'depth.unit_mm': s._scale(value)
        if r.successful and name.startswith('limits.') and name[7:] in s.limits: s.limits[name[7:]] = value
        return r.successful, r.reason

    def lamp(s, mode=None, percent=None):
        """the camera light: auto, on or off, and the most it may use. Waits; returns (done, reason)"""
        r = True, ''
        if percent is not None: r = s.change('tarsus_vision', 'light.brightness', INT, round(percent))
        return s.change('tarsus_vision', 'light.mode', STRING, mode) if r[0] and mode else r

    def lamp_mode(s): return s._call('tarsus_vision', 'GetParameters', names=['light.mode']).values[0].string_value

    def learn_scale(s):
        """asks the robot how many millimetres one step of its depth picture is. Waits"""
        s._scale(s._call('tarsus_vision', 'GetParameters', names=['depth.unit_mm']).values[0].integer_value); s.scaled = True
    def _scale(s, mm):
        for x in (s.auto, s.guide):
            if x and mm: x.unit = float(mm)

    def close(s): s.let_go(); s.closed.set(); s.thread.join(1); s.node.close()
