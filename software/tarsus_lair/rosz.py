"""A ROS 2 node over Zenoh, without ROS installed. Speaks the key format of rmw_zenoh (ROS 2 Lyrical).

Used by Lair and by the simulated robot. Lair on a phone replaces ZenohLink with the class in android_zenoh.py.
"""
import json, os, struct, threading, time
from concurrent.futures import ThreadPoolExecutor
from ros_types import TYPES

PORT = 7447
ATTACHMENT = struct.Struct('<qqB16s')       # sequence, time in ns, 16, sender id: rmw_zenoh sends it with every message


def find_router(seconds=1.5):
    """address of a router on this network, or None"""
    import zenoh
    found = threading.Event(); at = []
    def hello(h):
        for l in map(str, h.locators):
            if l.startswith('tcp/') and '[' not in l: at.append(l[4:]); found.set()
    try: s = zenoh.scout(hello, what='router', config=zenoh.Config())
    except zenoh.ZError: return None
    found.wait(seconds); s.stop(); return at[0] if at else None


class ZenohLink:
    """Zenoh itself, from the eclipse-zenoh package. router='ip:port' joins one; router=None is one, on listen."""
    def __init__(s, router=None, listen=f'0.0.0.0:{PORT}'):
        import zenoh
        s.z = zenoh; c = zenoh.Config(); put = lambda k, v: c.insert_json5(k, json.dumps(v))
        put('mode', 'client' if router else 'router')
        if router: put('connect/endpoints', [f'tcp/{router}']); put('scouting/multicast/enabled', False)
        else: put('listen/endpoints', [f'tcp/{listen}']); put('timestamping/enabled', True)
        s.session = zenoh.open(c); s.id = str(s.session.zid()); s.kept = []

    def publisher(s, key):
        p = s.session.declare_publisher(key, congestion_control=s.z.CongestionControl.DROP); s.kept.append(p)
        return lambda data, tag: p.put(data, attachment=tag)

    def subscribe(s, key, got): s.kept.append(s.session.declare_subscriber(key, lambda x: got(bytes(x.payload))))
    def token(s, key): s.kept.append(s.session.liveliness().declare_token(key))

    def get(s, key, data, tag, timeout):
        for r in s.session.get(key, payload=data, attachment=tag, timeout=timeout, target=s.z.QueryTarget.ALL_COMPLETE, consolidation=s.z.ConsolidationMode.NONE):
            if r.ok is not None: return bytes(r.ok.payload)

    def serve(s, key, answer):
        def query(q):
            with q:
                if q.payload is None or q.attachment is None: return
                r = answer(bytes(q.payload)); a = bytes(q.attachment)
                if r: q.reply(q.key_expr, r, attachment=a[:8] + struct.pack('<q', time.time_ns()) + a[16:])
        s.kept.append(s.session.declare_queryable(key, query, complete=True))

    def close(s): s.session.close()


class Node:
    """topics and services by ROS name, e.g. node.publish('/cmd_vel', 'geometry_msgs/Twist')(bytes)"""
    def __init__(s, link, name, domain=0):
        s.link, s.name, s.domain, s.id, s.entity = link, name, domain, os.urandom(16), 0; s.lock = threading.Lock(); s.pool = ThreadPoolExecutor(4)
        s.link.token(f'@ros2_lv/{domain}/{link.id}/0/0/NN/%/%/{name}')

    def _key(s, name, kind, type_, depth):
        """announces an entity to the ROS graph and returns its data key"""
        dds, hash_ = TYPES[type_]; name = name.strip('/')
        with s.lock: s.entity += 1; e = s.entity
        mangled = '%' + name.replace('/', '%')
        s.link.token(f'@ros2_lv/{s.domain}/{s.link.id}/0/{e}/{kind}/%/%/{s.name}/{mangled}/{dds}/{hash_}/::,{depth}:,:,:,,')
        return f'{s.domain}/{name}/{dds}/{hash_}'

    def _tagger(s, extra=0):
        """a new attachment for each message"""
        n, lock, me = 0, threading.Lock(), s.id[:15] + bytes([extra % 256])
        def tag():
            nonlocal n
            with lock: n += 1; return ATTACHMENT.pack(n, time.time_ns(), 16, me)
        return tag

    def publish(s, topic, type_):
        put, tag = s.link.publisher(s._key(topic, 'MP', type_, 1)), s._tagger(s.entity); return lambda data: put(data, tag())

    def subscribe(s, topic, type_, got): s.link.subscribe(s._key(topic, 'MS', type_, 1), got)
    def serve(s, name, type_, answer): s.link.serve(s._key(name, 'SS', type_, 10), answer)

    def client(s, name, type_):
        """call(request bytes, timeout) returns a future: the reply bytes, or None if nobody answered"""
        key, tag = s._key(name, 'SC', type_, 10), s._tagger(s.entity)
        return lambda data, timeout=2.0: s.pool.submit(s.link.get, key, data, tag(), timeout)

    def close(s): s.pool.shutdown(wait=False, cancel_futures=True); s.link.close()
