#!/usr/bin/env python3
"""A simulated Tarsus on the network. Teleop, Lair, RViz and your own nodes connect to it as to the real robot.

    ros2 launch tarsus_bringup tarsus.launch.py     a router, RViz and more; or start Lair, which can be the router
    python3 robot.py                            boxes to walk up to; --world flat, --world room, --slope 5, or rough ground:
                                                hills, rough, stones, steps, slope, ditches, rubble (--level, --seed)
    python3 robot.py --world parlour --view     places: pipeline, pipe, construction, parlour, warehouse, garden
    python3 robot.py --view                     with a window
    python3 robot.py --volts 6.9                as if the battery were nearly empty
    python3 robot.py --world warehouse --dark   at night. The pipe is always dark
    python3 robot.py --leak 0.5 1.5             gas comes out there, for the gas sensor. pipeline and pipe have a leak of their own

It appears as the ROS 2 nodes /tarsus and /tarsus_vision, and runs the firmware's own C code. Everything it reports is simulated.
"""
import argparse, math, os, pathlib, sys, threading, time, traceback
import sounds
from core import C, Eyes, HERE, SimRobot, ffi, worlds
sys.path.insert(0, str(HERE.parent / 'tarsus_lair'))
from rosz import Node, ZenohLink, find_router
from ideas import ANYWHERE, IDEAS

ROUGH = ('hills', 'rough', 'stones', 'steps', 'slope', 'ditches', 'rubble', 'pipes', 'tube', 'bank')      # made by ../tarsus_rl/terrain.py
TRIGGERS = ('arm', 'stand', 'sit', 'stop', 'clear_fault')
PARAMS = ('ListParameters', 'GetParameters', 'GetParameterTypes', 'DescribeParameters', 'SetParameters', 'SetParametersAtomically')
PARAM_NAMES = ('list_parameters', 'get_parameters', 'get_parameter_types', 'describe_parameters', 'set_parameters', 'set_parameters_atomically')


CATCH_UP = .1           # s


def stamp(): t = time.time_ns(); return ffi.new('struct tc_stamp *', (t // 10**9, t % 10**9))[0]


def message(f, *a, cap=1024):
    b = ffi.new('uint8_t[]', cap); n = f(b, cap, *a); assert n, 'message does not fit'; return bytes(ffi.buffer(b, n))


class Networked:
    def __init__(s, sim, router, domain=0):
        s.sim, s.stop, s.threads = sim, threading.Event(), []
        s.main, s.vision = Node(ZenohLink(router), 'tarsus', domain), Node(ZenohLink(router), 'tarsus_vision', domain); n = s.main
        s.joints, s.imu, s.feet = n.publish('joint_states', 'sensor_msgs/JointState'), n.publish('imu', 'sensor_msgs/Imu', first=True), n.publish('foot_loads', 'tarsus_msgs/FootLoads')
        s.battery, s.status = n.publish('battery', 'sensor_msgs/BatteryState'), n.publish('tarsus/status', 'tarsus_msgs/RobotStatus', first=True)
        n.subscribe('cmd_vel', 'geometry_msgs/Twist', lambda d: s._command(C.tc_msg_read_twist, d, False), 1)
        n.subscribe('tarsus/body_command', 'tarsus_msgs/BodyCommand', lambda d: s._command(C.tc_msg_read_body_command, d, False), 1)
        n.subscribe('tarsus/app/body_command', 'tarsus_msgs/BodyCommand', lambda d: s._command(C.tc_msg_read_body_command, d, True), 1)
        for t in TRIGGERS:
            n.serve(f'tarsus/{t}', 'std_srvs/Trigger', lambda _, t=t: s._trigger(t, False))
            if t != 'stop': n.serve(f'tarsus/app/{t}', 'std_srvs/Trigger', lambda _, t=t: s._trigger(t, True))
        for app in (False, True): n.serve('tarsus/app/emote' if app else 'tarsus/emote', 'tarsus_msgs/Emote', lambda d, app=app: s._emote(d, app))
        for i, (name, type_) in enumerate(zip(PARAM_NAMES, PARAMS)):
            for node, vision in ((s.main, False), (s.vision, True)): node.serve(f'{node.name}/{name}', f'rcl_interfaces/{type_}', lambda d, i=i, v=vision: sim.params(v, i, d))
        s.video, s.depth = s.vision.publish('camera/image/compressed', 'sensor_msgs/CompressedImage', first=False), s.vision.publish('depth/image_raw', 'sensor_msgs/Image')
        s.smell, s.lamp = s.vision.publish('gas', 'tarsus_msgs/Gas', first=True), s.vision.publish('camera/light', 'std_msgs/Float32'); s.unreal = s.vision.publish('simulated', 'std_msgs/Bool')          # only here: programs can say that it is not the real robot

    def _command(s, read, data, app):
        c = ffi.new('struct tc_command *')
        if read(data, len(data), c): s.sim.command(c, app)

    def _trigger(s, what, app):
        ok, why = s.sim.request(what, app); print(f'{"app" if app else "ROS"}: {what}: {why}', flush=True)
        return message(C.tc_msg_trigger_reply, ok, why.encode())

    def _emote(s, data, app):
        n = ffi.new('size_t *'); name = C.tc_msg_read_emote(data, len(data), n); ok, why = s.sim.emote(ffi.unpack(name, n[0]).decode('utf-8', 'replace') if name != ffi.NULL else '?', app)
        return message(C.tc_msg_trigger_reply, ok, why.encode())

    def start(s, video=True):
        """video and depth each in a thread of their own, as they are on cores of their own in the robot"""
        for f in (s._telemetry, s._depth, s._nose, *([s._video] if video else [])):
            t = threading.Thread(target=s._loop, args=(f,), daemon=True); t.start(); s.threads.append(t)

    def _loop(s, f):
        try:
            for wait in f():
                if s.stop.wait(max(0, wait)): return
        except Exception: traceback.print_exc(); s.stop.set()

    def _telemetry(s):
        due, last_status, last_battery, mode = time.monotonic(), 0, 0, None
        while True:
            now, t = time.monotonic(), stamp(); r, m, c = s.sim.robot, s.sim.tele, s.sim.main
            with s.sim.lock:
                out = [(s.joints, message(C.tc_msg_joint_state, t, r.q)), (s.feet, message(C.tc_msg_foot_loads, t, m.foot))]
                if m.imu_ok: out.append((s.imu, message(C.tc_msg_imu, t, m)))
                if now - last_status >= 1 / c.status_rate or r.mode != mode: last_status, mode = now, r.mode; out.append((s.status, message(C.tc_msg_status, t, r, m)))
                if now - last_battery >= 1: last_battery = now; out.append((s.battery, message(C.tc_msg_battery, t, m.battery)))
            for put, data in out: put(data)
            due = max(due + 1 / c.motion_rate, now); yield due - time.monotonic()

    def _nose(s):
        """gas and light twice a second, and the gas at once when its state changes"""
        n, state = 0, None
        while True:
            with s.sim.lock:
                out = [(s.smell, message(C.tc_msg_gas, stamp(), s.sim.gas, s.sim.vision.gas.alarm))] if n % 5 == 0 or s.sim.gas.state != state else []; state = s.sim.gas.state
                if n % 5 == 0: out.append((s.lamp, message(C.tc_msg_float, s.sim.light)))
                if n % 10 == 0: out.append((s.unreal, b'\0\1\0\0\1'))
            for put, data in out: put(data)
            n += 1; yield .1

    def _depth(s):
        eyes = Eyes(s.sim)
        while True:
            start = time.monotonic(); t = stamp(); f = s.sim.depth(eyes.packet())
            if f and s.sim.vision.depth_on: s.depth(message(C.tc_msg_depth_image_head, t, b'depth_optical_frame', f[0], f[1]) + f[2])
            yield start + 1 / s.sim.vision.depth_fps - time.monotonic()

    def _video(s):
        eyes = Eyes(s.sim)
        while True:
            start = time.monotonic()
            if s.sim.vision.camera_on: t = stamp(); j = eyes.jpeg(); s.video(message(C.tc_msg_compressed_image_head, t, b'camera_optical_frame', len(j)) + j)
            yield start + 1 / s.sim.vision.camera_fps - time.monotonic()

    def close(s):
        s.stop.set(); [t.join(3) for t in s.threads]; s.main.close(); s.vision.close()


def framed():
    """Ask for an X11 window, before anything starts GLFW: on Wayland it can come without a title bar and edges to resize it by"""
    if os.environ.get('WAYLAND_DISPLAY') and os.environ.get('DISPLAY'):
        import glfw
        if glfw.platform_supported(glfw.PLATFORM_X11): glfw.init_hint(glfw.PLATFORM, glfw.PLATFORM_X11)


def run(sim, net, seconds=None, view=False):
    """physics in step with the clock"""
    window = None
    if view:
        import mujoco.viewer
        window = mujoco.viewer.launch_passive(sim.m, sim.d, show_left_ui=False, show_right_ui=False); window.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING; window.cam.trackbodyid = sim.m.body('base_link').id; window.cam.lookat[:], window.cam.distance, window.cam.azimuth, window.cam.elevation = [0, .3, .04], *((1.5, 65, -25) if sim.kind == 'pipeline' else (1.2, 215, -28))
        window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT, 'Tab\nShift+Tab', 'left panel\njoint panel'))
    start = time.monotonic(); base = sim.step_n; lost = 0.; told = start
    while not net.stop.is_set() and (seconds is None or time.monotonic() - start < seconds) and (window is None or window.is_running()):
        with sim.lock:
            for _ in range(10): sim.step()
            if sim.m.nmocap: x, y, a = worlds.stroll(sim.step_n / 1000); sim.d.mocap_pos[0, :2] = x, y; sim.d.mocap_quat[0] = worlds.turned(math.degrees(a))
        behind = time.monotonic() - start - (sim.step_n - base) / 1000
        if behind > CATCH_UP: start += behind - CATCH_UP; lost += behind - CATCH_UP                # not faster than that: the robot counts its own time, and would believe that commands stopped coming
        if time.monotonic() - told > 10:
            if lost > .5: print(f'this computer is too slow: the last 10 s took it {100 * lost / (10 - min(lost, 9)):.0f} % longer. --no-video helps, and no --view', flush=True)
            told, lost = time.monotonic(), 0.
        if window and sim.step_n % 20 == 0:
            with sim.lock: window.sync()
        if behind < 0: time.sleep(-behind)
    if window: window.close()


def rough(kind, level, seed, **more):
    sys.path.insert(0, str(HERE.parent / 'tarsus_rl')); import numpy as np, terrain
    sim = SimRobot(change=terrain.add_field, **more); terrain.fill(sim.m, terrain.make(kind, level, np.random.default_rng(seed))); return sim


def truth(sim, stop):
    """in the ROS convention, from the start: x forward, y left"""
    while not stop.wait(.2): x, y, _ = sim.position(); print(f'truth {y:.3f} {-x:.3f} {sim.heading():.3f}', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--router', help='ip:port of the Zenoh router. Default: this computer, else search the network'); p.add_argument('--domain', type=int, default=0, help='ROS_DOMAIN_ID')
    p.add_argument('--world', default='obstacles', choices=('obstacles', 'flat', 'room', *worlds.NAMES, *ROUGH), help='places: ' + ', '.join(worlds.NAMES) + '. Rough ground: ' + ', '.join(ROUGH)); p.add_argument('--slope', type=float, default=0, help='degrees, uphill ahead')
    p.add_argument('--volts', type=float, help='hold the battery at this voltage'); p.add_argument('--no-video', action='store_true', help='for slow computers'); p.add_argument('--view', action='store_true')
    p.add_argument('--level', type=float, default=.8, help='how rough, 0 to 1.2'); p.add_argument('--seed', type=int, default=1, help='another one gives other rough ground')
    p.add_argument('--dark', nargs='?', type=float, const=.05, help='night. Or the share of the light that is left, 0 to 1'); p.add_argument('--leak', nargs='+', type=float, metavar=('X Y', 'Z'), help='gas comes out here: metres to the right and ahead of the start, and up (0.1)')
    p.add_argument('--cold', action='store_true', help='the gas sensor has just been switched on and needs a minute to warm up'); p.add_argument('--no-sound', action='store_true', help='without buzzer, servos and steps on the speakers')
    p.add_argument('--person', action='store_true', help='a figure walks slowly around the start, to be followed. Best with --world flat')
    p.add_argument('--truth', action='store_true', help='print where the robot really is, five times a second, to judge odometry and SLAM')
    a = p.parse_args()
    if a.view: framed()
    if a.leak and len(a.leak) not in (2, 3): p.error('--leak takes two or three numbers')
    leaks = [((*a.leak, .1)[:3], 1100., (0., 0.))] if a.leak else None; more = dict(dark=a.dark, leaks=leaks, cold=a.cold)
    sim = rough(a.world, a.level, a.seed, **more) if a.world in ROUGH else SimRobot(a.world, a.slope, seed=a.seed, change=worlds.person if a.person else None, **more); sim.volts_forced = a.volts; router = a.router; net, told = None, ''
    while net is None:
        try: net = Networked(sim, router or '127.0.0.1:7447', a.domain)
        except Exception as e:
            found = None if a.router else find_router()
            if found: router = found
            else:
                why = str(e).splitlines()[0][:60]; why == told or print(f'no Zenoh router yet, I keep looking. Start the app or ROS ({why})', flush=True); told = why; time.sleep(1)
    print('the simulated robot is on the network as /tarsus and /tarsus_vision', flush=True); net.start(not a.no_video)
    if a.world in IDEAS: print(f'\nThings to ask the assistant for in this place ({a.world}):', *IDEAS[a.world], sep='\n  ', flush=True)
    else: print('\nThings to ask the assistant for:', *IDEAS[ANYWHERE], sep='\n  ', flush=True)
    if a.truth: threading.Thread(target=truth, args=(sim, net.stop), daemon=True).start()
    speaker = None if a.no_sound else sounds.Speaker(sim)
    if speaker and speaker.works: print('\nYou hear its buzzer, servos and steps, all made up. --no-sound turns them off.', flush=True)
    try: run(sim, net, view=a.view)
    except KeyboardInterrupt: pass
    speaker and speaker.close(); net.close()


if __name__ == '__main__': main()
