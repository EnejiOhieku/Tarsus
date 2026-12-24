import pathlib, socket, sys, time
LAIR = pathlib.Path(__file__).resolve().parents[1]
sys.path[:0] = [str(LAIR), str(LAIR.parent / 'tarsus_sim')]


import rosz


def free_port():
    with socket.socket() as s: s.bind(('127.0.0.1', 0)); return s.getsockname()[1]


def wait(what, seconds=15):
    end = time.time() + seconds
    while time.time() < end:
        if what(): return
        time.sleep(.02)
    raise AssertionError('timed out')


rosz.GROUP = f'224.0.0.224:{free_port()}'        # keep to ourselves: other tests on this computer have routers too
