"""A phone and a laptop, each with its own router, and one simulated robot. In a sourced workspace, like test_ros_robot.py"""
import os, signal, subprocess, time
import pytest
pytest.importorskip('rclpy')
from test_ros_robot import HERE, Driver, free_port, sys


def test_a_laptop_started_later_shares_the_robot_with_the_phone():
    """the phone's router has the robot. A laptop starts the launch file, with its own router, and drives through it"""
    phone, laptop, group = free_port(), free_port(), f'224.0.0.224:{free_port()}'; clean = {k: v for k, v in os.environ.items() if 'SIM_PYTHON' not in os.environ or k not in ('PYTHONPATH', 'LD_LIBRARY_PATH')}; python = os.environ.get('SIM_PYTHON', sys.executable); quiet = dict(stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL); d = None
    p = [subprocess.Popen([python, '-c', f'import rosz, time; rosz.GROUP = "{group}"; k = rosz.own_router(port={phone}); time.sleep(100)'], cwd=HERE.parent / 'tarsus_lair', env=clean, **quiet)]
    try:
        time.sleep(1.5); p.append(subprocess.Popen([python, str(HERE / 'robot.py'), '--router', f'127.0.0.1:{phone}', '--no-video'], env=clean, **quiet)); time.sleep(4)
        p.append(subprocess.Popen(['ros2', 'launch', 'tarsus_bringup', 'tarsus.launch.py', 'depth:=false', 'rviz:=false'], env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'listen/endpoints=["tcp/0.0.0.0:{laptop}"];scouting/multicast/address="{group}"'}, start_new_session=True, **quiet))
        d = Driver(laptop); d.spin(until=lambda: d.st, timeout=30); d.up(); d.spin(1.5, send=lambda: d.twist(.08)); assert d.st.vx > .05; d.spin(until=lambda: d.st.vx == 0, timeout=3)
    finally:
        if d: d.close()
        for q in p[:2]: q.terminate()
        if len(p) > 2: os.killpg(p[2].pid, signal.SIGINT)
        for q in p: q.wait(10)
