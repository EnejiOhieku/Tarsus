"""The simulated robot without a network: MuJoCo physics, simulated sensors, and the firmware's own C code in control.

    s = SimRobot('obstacles'); s.stand_up(); s.drive(5, forward=.08); print(s.position())

Simulated sensors follow the real signal path as far as the C code goes: volts for the feet, raw IMU readings with noise,
A010 packets for depth, UART frames for the obstacle distance. All noise and battery figures are ASSUMED.
"""
import math, os, pathlib, sys, threading
if sys.platform == 'linux': os.environ.setdefault('MUJOCO_GL', 'egl')           # video and depth are drawn in two threads, and GLFW, the default with a display, crashes on that
import mujoco, numpy as np
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'tarsus_core'))
from tarsus_core import C, ffi
import gas, worlds

LEGS = ('rf', 'rm', 'rr', 'lf', 'lm', 'lr')
ACCEL_NOISE, ACCEL_BIAS = 0.02, 0.10        # m/s2, ASSUMED
GYRO_NOISE, GYRO_BIAS = 0.003, 0.01         # rad/s, ASSUMED
FOOT_OHM_NEWTON = 10e3                      # ASSUMED: foot sensor resistance = this / force
CELL_FULL, CELL_EMPTY, PACK_OHM = 4.15, 3.45, 0.06      # 2S pack, ASSUMED
PACK_AH, IDLE_A, STALL_A = 1.5, 0.5, 0.7    # ASSUMED; stall current is for one servo
CROWD = 100                                 # contacts. With more, as when it lies on rough ground, the work against creeping feet would take longer than real time
DEPTH_NOISE = 0.01                          # share of the distance, ASSUMED
BOXES = [((0, .85, .09), (.12, .05, .09), (.85, .3, .25, 1)), ((-.45, .6, .05), (.06, .06, .05), (.2, .45, .8, 1)), ((.5, .4, .07), (.05, .1, .07), (.25, .65, .4, 1)), ((.1, -.7, .06), (.2, .04, .06), (.9, .7, .2, 1))]
# a 2.6 x 2.8 m room with a partition and two boxes: centre x y, half size x y. ROOM is also what the map test compares with
ROOM = [((0, 2.0), (1.32, .02)), ((0, -.8), (1.32, .02)), ((1.3, .6), (.02, 1.42)), ((-1.3, .6), (.02, 1.42)), ((-.45, 1.45), (.02, .55)), ((.75, 1.1), (.12, .12)), ((-.85, .1), (.10, .15))]
WALL = 0.15                                 # m, half height
EXPOSED, LONGEST, GAINS = .42, 4., 8.        # ASSUMED: how bright the camera makes a picture on average, how much more light its longest exposure catches than an ordinary one, and how much it can amplify
SIZES = [(320, 240), (640, 480), (800, 600), (1024, 768)]


def world(kind='flat', slope=0.0, change=None, seed=0, dark=None):
    """change(spec) may alter the world before it is built. dark: how much of the light is left, 0 to 1; None: dark in the pipe only. flat; obstacles: four boxes; room: walls to map; and those of worlds.py. slope in degrees, uphill to the front"""
    s = mujoco.MjSpec.from_file(str(HERE / 'tarsus.xml')); a = math.radians(slope) / 2
    s.geom('floor').quat = [math.cos(a), math.sin(a), 0, 0]
    if kind == 'obstacles':
        for p, size, c in BOXES: s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=p, size=size, rgba=c, group=2)
    elif kind == 'room':
        for i, ((x, y), (a_, b_)) in enumerate(ROOM): s.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=[x, y, WALL], size=[a_, b_, WALL], rgba=[*[(.80, .78, .72), (.55, .66, .72), (.72, .55, .45)][i % 3], 1], group=2)
    elif kind in worlds.NAMES: worlds.add(s, kind, seed)
    elif kind != 'flat': raise ValueError(kind)
    if change: change(s)
    k = worlds.LIGHT.get(kind, 1) if dark is None else dark
    if k < 1: worlds.darken(s, k)
    s.visual.quality.numquads = 12               # the camera light draws smooth spots on large faces
    s.visual.global_.offwidth, s.visual.global_.offheight = SIZES[-1]
    return s.compile()


class Eyes:
    """Renders one of the robot's cameras. Use it in the thread that made it."""
    def __init__(s, sim): s.sim, s.d, s.r = sim, mujoco.MjData(sim.m), {}
    def _renderer(s, w, h, depth):
        if (w, h, depth) not in s.r:
            r = s.r[w, h, depth] = mujoco.Renderer(s.sim.m, h, w); depth and r.enable_depth_rendering()
        return s.r[w, h, depth]
    def _look(s, camera, w, h, depth):
        with s.sim.lock: s.d.qpos[:] = s.sim.d.qpos; s.d.mocap_pos[:], s.d.mocap_quat[:] = s.sim.d.mocap_pos, s.sim.d.mocap_quat
        mujoco.mj_kinematics(s.sim.m, s.d); mujoco.mj_comPos(s.sim.m, s.d); mujoco.mj_camlight(s.sim.m, s.d)
        r, head, k = s._renderer(w, h, depth), s.sim.m.vis.headlight, s.sim.dim
        if depth or k == 1: r.update_scene(s.d, camera)
        else:
            with s.sim.lock:                # darker than in the window
                was = head.ambient.copy(), head.diffuse.copy(); head.ambient[:], head.diffuse[:] = was[0] * k, was[1] * k; r.update_scene(s.d, camera); head.ambient[:], head.diffuse[:] = was
        return r.render()

    def picture(s):
        v = s.sim.vision; w, h = SIZES[v.camera_size]; p = s._expose(s._look('ov2640', w, h, False)); return p[::-1, ::-1] if v.camera_flip else p

    def _expose(s, p):
        """the camera's automatic exposure: it brightens dark pictures, with noise, and tells the light how hard that was"""
        mean = max(.004, float(p[::8, ::8].mean()) / 255) ** 2.2; want = math.log(min(LONGEST * GAINS, max(.05, EXPOSED ** 2.2 / mean))); s.boost = getattr(s, 'boost', want) + .5 * (want - getattr(s, 'boost', want)); a = math.exp(s.boost) / LONGEST
        s.sim.exposure = min(1., a), max(1., min(GAINS, a))
        if a * LONGEST <= 1.05: return p
        noise = 1.2 * math.sqrt(s.sim.exposure[1]); k = (a * LONGEST) ** (1 / 2.2); return np.clip(p * np.float32(k) + np.float32(noise) * s.sim.rng2.standard_normal(p.shape, np.float32), 0, 255).astype(np.uint8)

    def jpeg(s):
        import io
        from PIL import Image
        b = io.BytesIO(); Image.fromarray(s.picture()).save(b, 'JPEG', quality=max(5, 100 - 2 * s.sim.vision.camera_quality)); return b.getvalue()

    def packet(s):
        """one frame as the A010 sends it"""
        v = s.sim.vision; z = s._look('a010', 121, 100, True)[:, np.linspace(0, 120, 100).round().astype(int)]
        z = z[::v.depth_binning, ::v.depth_binning] * (1 + DEPTH_NOISE * s.sim.rng2.standard_normal((100 // v.depth_binning,) * 2))
        px = np.clip(np.nan_to_num(z * 1e3 / v.depth_unit, nan=255, posinf=255).round(), 1, 255).astype(np.uint8); n = px.shape[0]; s.id = (getattr(s, 'id', 0) + 1) % 65536
        head = bytes([0, 1, 0, 0, 0, 0, 0, 0, 0, 0, n, n]) + s.id.to_bytes(2, 'little') + b'\xff\0'
        b = b'\0\xff' + (16 + px.size).to_bytes(2, 'little') + head + px.tobytes(); return b + bytes([sum(b) & 255, 0xdd])


class SimRobot:
    def __init__(s, kind='flat', slope=0.0, seed=0, change=None, dark=None, leaks=None, cold=False):
        s.kind = kind; """leaks: [(place, ppm at 1 m, wind)], None: the world's own. cold: the gas sensor has just been switched on"""
        s.m, s.lock, s.rng, s.rng2 = world(kind, slope, change, seed, dark), threading.RLock(), np.random.default_rng(seed), np.random.default_rng(seed + 1)
        s.d = mujoco.MjData(s.m); s.noslip = s.m.opt.noslip_iterations; s.slope = math.radians(slope)
        # the two microcontrollers' settings, and their parameter tables
        s.main, s._b1, s.main_table = ffi.new('struct tc_main_config *'), ffi.new('struct tc_main_config *'), ffi.new('struct tc_param_table *')
        s.vision, s._b2, s.vision_table = ffi.new('struct tc_vision_config *'), ffi.new('struct tc_vision_config *'), ffi.new('struct tc_param_table *')
        C.tc_main_config_init(s.main_table, s.main, s._b1); C.tc_vision_config_init(s.vision_table, s.vision, s._b2)
        s.robot, s.tele, s.att = ffi.new('struct tc_robot *'), ffi.new('struct tc_telemetry *'), ffi.new('struct tc_attitude *')
        C.tc_robot_init(s.robot, ffi.addressof(s.main.robot)); s.tele.clock_ok = True
        s.a010, s._buf, s.link = ffi.new('struct tc_a010 *'), ffi.new('uint8_t[]', 10022), ffi.new('struct tc_link_decoder *'); s.a010.buf = s._buf
        s.link_back, s.posture, s.posture_ms, s.tilt_told = ffi.new('struct tc_link_decoder *'), ffi.new('struct tc_posture *'), None, True         # what the vision MCU knows from the main MCU. tilt_told False: it hears nothing
        s.seen_ms, s.step_n, s.charge, s.volts_forced, s.volts, s.vision_alive, s.keep = None, 0, 1.0, None, float('nan'), True, None
        s.accel_bias, s.gyro_bias = s.rng.normal(0, ACCEL_BIAS / 2, 3), s.rng.normal(0, GYRO_BIAS / 2, 3); s.acc_sum, s.gyr_sum = np.zeros(3), np.zeros(3)
        k = worlds.LIGHT.get(kind, 1) if dark is None else dark; s.dim = k / max(k, worlds.WATCH) if k < 1 else 1
        s.air, s.mq4, s.gas = gas.Air([gas.LEAKS[kind]] if leaks is None and kind in gas.LEAKS else leaks or [], np.random.default_rng(seed + 2)), gas.MQ4(np.random.default_rng(seed + 3)), ffi.new('struct tc_gas *')
        s.gas_ms, s.gas_state, s.light, s.exposure = None, 0, 0., None; s.lamp = s.m.light('camera_light').id; s.glow = s.m.light_diffuse[s.lamp].copy(); s.m.light_diffuse[s.lamp] = 0; s.nose = s.m.body('gas_link').id
        for _ in range(0 if cold else 1000): C.tc_gas_update(s.gas, ffi.addressof(s.vision.gas), .1, s.mq4.volts(0, .1))          # it has been on for a while
        s.kp = s.m.actuator_gainprm[:, 0].copy(); s.fsr = [s.m.sensor(f'fsr_{l}').adr[0] for l in LEGS]; s.acc, s.gyr = s.m.sensor('accel').adr[0], s.m.sensor('gyro').adr[0]
        seated = [0, math.radians(75), math.radians(-45)] * 6; q = [math.cos(s.slope / 2), math.sin(s.slope / 2), 0, 0]
        s.d.qpos[:7] = [0, -math.sin(s.slope) * .0375, math.cos(s.slope) * .0375, *q]; s.d.qpos[7:25] = seated; s.d.ctrl[:] = seated; s._servos(0)
        mujoco.mj_forward(s.m, s.d); s.belly = [i for i in range(s.m.ngeom) if s.m.body(s.m.geom_bodyid[i]).name == 'base_link']

    # time and physics
    def ms(s): return s.step_n + 1000
    def _servos(s, legs):
        """a servo without a signal does not hold"""
        on = np.repeat([legs >> i & 1 for i in range(6)], 3) * s.kp; s.m.actuator_gainprm[:, 0], s.m.actuator_biasprm[:, 1] = on, -on

    def step(s):
        """one millisecond"""
        s.m.opt.noslip_iterations = s.noslip if s.d.ncon < CROWD else 0; mujoco.mj_step(s.m, s.d); s.step_n += 1; x = s.d.sensordata; s.acc_sum += x[s.acc:s.acc + 3]; s.gyr_sum += x[s.gyr:s.gyr + 3]
        if s.step_n % 5 == 0: s._sense()
        if s.step_n % 20 == 0: s._tick()
        if s.step_n % 50 == 0: s._light()
        if s.step_n % 100 == 0: s._smell()

    def run(s, seconds, each=None):
        """each is called every 20 ms"""
        for i in range(round(seconds * 1000)):
            if each and i % 20 == 0: each()
            with s.lock: s.step()

    def _sense(s):
        t = s.tele; acc = s.acc_sum / 5 + s.accel_bias + s.rng.normal(0, ACCEL_NOISE, 3); gyr = s.gyr_sum / 5 + s.gyro_bias + s.rng.normal(0, GYRO_NOISE, 3); s.acc_sum[:] = s.gyr_sum[:] = 0
        C.tc_attitude_update(s.att, .005, list(gyr), list(acc)); t.imu_ok = s.att.started; t.quat = list(s.att.q); t.accel = list(acc); t.gyro = [gyr[i] - s.att.bias[i] for i in range(3)]
        for i, a in enumerate(s.fsr):
            r = FOOT_OHM_NEWTON / max(s.d.sensordata[a], 1e-3); t.foot[i] += .3 * (C.tc_foot_load(r / (r + 10e3)) - t.foot[i])
        if s.step_n % 100 == 0:
            amps = IDLE_A + STALL_A * float(np.sum(np.abs(s.d.actuator_force) / s.m.actuator_forcerange[:, 1])); s.charge = max(0, s.charge - amps * .1 / 3600 / PACK_AH)
            v = s.volts_forced or 2 * (CELL_EMPTY + (CELL_FULL - CELL_EMPTY) * s.charge) - PACK_OHM * amps; s.volts = v if math.isnan(s.volts) else s.volts + .2 * (v - s.volts); t.battery = s.volts

    def _smell(s):
        """the vision firmware's part: gas sensor to state, and the message to the main MCU"""
        C.tc_gas_update(s.gas, ffi.addressof(s.vision.gas), .1, s.mq4.volts(s.air.ppm(s.d.xpos[s.nose], .1), .1)); m, wire, got = ffi.new('struct tc_link_message *', dict(type=C.TC_LINK_GAS)), ffi.new('uint8_t[]', 64), ffi.new('struct tc_link_message *'); m.u.gas.state = s.gas.state; m.u.gas.ppm = 0 if math.isnan(s.gas.ppm) else int(s.gas.ppm)
        for b in wire[0:C.tc_link_encode(m, wire)]:
            if s.vision_alive and C.tc_link_decode(s.link, b, got): s.gas_ms, s.gas_state = s.ms(), got.u.gas.state

    def _light(s):
        """the camera light, as the vision firmware dims it."""
        v = s.vision; e = ffi.new('struct tc_exposure *')
        if s.exposure: e.known, e.time, e.gain = True, *s.exposure
        if v.light_mode == C.TC_LIGHT_AUTO and not v.camera_on: s.light = 0.
        s.light = C.tc_light_update(s.light, v.light_mode, v.light_percent / 100, e, .05); s.m.light_active[s.lamp] = s.light > 0; s.m.light_diffuse[s.lamp] = s.glow * s.light

    def noise(s):
        """for sounds.py: whether the buzzer is on, how fast the servos turn together (rad/s), the load on each foot (N)"""
        return bool(C.tc_robot_beep(s.robot, s.ms())), float(np.abs(s.d.qvel[6:24]).sum()), [float(s.d.sensordata[a]) for a in s.fsr]

    def _tick(s):
        t, r = s.tele, s.robot; i = ffi.new('struct tc_inputs *', dict(dt=.02, imu_ok=t.imu_ok, servo_ok=True, battery_ok=not math.isnan(t.battery), battery=t.battery))
        t.vision_ok = s.seen_ms is not None and s.ms() - s.seen_ms < 500; i.vision_ok, i.obstacle_seen, i.obstacle_clear, i.obstacle = t.vision_ok, t.obstacle_seen, t.obstacle_clear, t.obstacle; i.gas_alarm = s.gas_state == C.TC_GAS_ALARM and s.ms() - s.gas_ms < 3000
        a, b = ffi.new('float *'), ffi.new('float *'); C.tc_attitude_tilt(s.att, a, b); i.rx, i.ry = a[0], b[0]
        C.tc_robot_tick(r, i, s.ms()); s.d.ctrl[:] = list(r.q); s._servos(r.legs_on if r.outputs_on else 0)
        if t.imu_ok and s.tilt_told:        # how the body stands, for the obstacle stop
            m, wire, got = ffi.new('struct tc_link_message *', dict(type=C.TC_LINK_POSTURE)), ffi.new('uint8_t[]', 64), ffi.new('struct tc_link_message *'); p = m.u.posture; p.rx, p.ry, p.height = a[0], b[0], C.tc_robot_height(r)
            for x in wire[0:C.tc_link_encode(m, wire)]:
                if C.tc_link_decode(s.link_back, x, got): p = got.u.posture; s.posture.rx, s.posture.ry, s.posture.height, s.posture_ms = p.rx, p.ry, p.height, s.ms()

    # what the network, or a test, does to it
    def request(s, what, app=False):
        why = ffi.new('char const **')
        with s.lock: ok = C.tc_robot_request(s.robot, C.TC_APP if app else C.TC_ROS, getattr(C, 'TC_REQ_' + what.upper()), s.ms(), why)
        return bool(ok), ffi.string(why[0]).decode()

    def emote(s, name, app=False):
        b, why = name.encode(), ffi.new('char const **')
        with s.lock: ok = C.tc_robot_emote(s.robot, C.TC_APP if app else C.TC_ROS, b, len(b), s.ms(), why)
        return ok, ffi.string(why[0]).decode()

    def command(s, cmd, app=False):
        with s.lock: return C.tc_robot_command(s.robot, C.TC_APP if app else C.TC_ROS, cmd, s.ms())

    def params(s, vision, service, request):
        out, changed = ffi.new('uint8_t[]', 16384), ffi.new('bool *')
        with s.lock:
            n = C.tc_param_serve(s.vision_table if vision else s.main_table, service, request, len(request), out, 16384, changed)
            if changed[0] and not vision: s.robot.cfg = s.main.robot
        return bytes(out[0:n])

    def depth(s, packet):
        """what the vision firmware does with a packet: check it, find the obstacle, tell the main MCU. Returns rows, cols, pixels"""
        f, used, v = ffi.new('struct tc_a010_frame *'), ffi.new('size_t *'), s.vision; data = ffi.from_buffer(packet)
        with s.lock:
            if not C.tc_a010_feed(s.a010, data, len(packet), used, f): return None
            s.posture.known = s.posture_ms is not None and s.ms() - s.posture_ms < C.TC_POSTURE_MS; o = C.tc_obstacle_find(ffi.addressof(v.obstacle), f, v.depth_unit, s.posture)
            m, wire, got = ffi.new('struct tc_link_message *', dict(type=C.TC_LINK_OBSTACLE)), ffi.new('uint8_t[]', 64), ffi.new('struct tc_link_message *'); m.u.obstacle.seen, m.u.obstacle.clear, m.u.obstacle.mm = o.seen, o.clear, o.mm
            for b in wire[0:C.tc_link_encode(m, wire)]:
                if s.vision_alive and C.tc_link_decode(s.link, b, got): s.seen_ms = s.ms(); s.tele.obstacle_seen, s.tele.obstacle_clear, s.tele.obstacle = got.u.obstacle.seen, got.u.obstacle.clear, got.u.obstacle.mm * 1e-3
            return f.rows, f.cols, bytes(ffi.buffer(f.pixels, f.rows * f.cols))

    # for tests and scripts
    @property
    def mode(s): return ffi.string(C.tc_mode_name(s.robot.mode)).decode()
    def position(s): return s.d.qpos[:3].copy()
    def heading(s): R = s.d.body('base_link').xmat; return math.atan2(R[3], R[0])
    def tilt(s): return math.degrees(math.acos(min(1, s.d.body('base_link').xmat[8])))
    def clear(s): s.seen_ms, s.tele.obstacle_seen, s.tele.obstacle_clear = s.ms(), False, True         # pretend the vision MCU sees nothing in the way

    def stand_up(s):
        s.run(.6, s.clear); assert s.request('arm')[0]; assert s.request('stand')[0]; s.run(4, s.clear); assert s.mode == 'standing', s.mode

    def drive(s, seconds, forward=0., right=0., turn=0., see=True):
        def each(): s.command(ffi.new('struct tc_command *', C.tc_command_velocity(right, forward, turn))); see and s.clear()
        s.run(seconds, each)
