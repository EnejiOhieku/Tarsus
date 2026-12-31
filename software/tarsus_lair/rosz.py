"""A ROS 2 node over Zenoh, without ROS installed. Speaks the key format of rmw_zenoh (ROS 2 Lyrical).

Used by Lair, on a computer and on a phone, and by the simulated robot.
"""
import json, os, struct, threading, time
from concurrent.futures import ThreadPoolExecutor
from ros_types import TYPES

PORT = 7447
GROUP = '224.0.0.224:7446'      # where Zenoh programs look for each other. Zenoh's default
ATTACHMENT = struct.Struct('<qqB16s')       # sequence, time in ns, 16, sender id: rmw_zenoh sends it with every message


BUFFER = 65536          # bytes kept by the socket. Small, because what waits in there can not be overtaken: with the system's own megabytes a slow Wi-Fi shows pictures seconds late


def _config(zenoh): c = zenoh.Config(); c.insert_json5('scouting/multicast/address', json.dumps(GROUP)); return c


def find_router(seconds=1.5):
    """address of a router on this network, or None"""
    import zenoh
    found = threading.Event(); at = []
    def hello(h):
        for l in map(str, h.locators):
            if l.startswith('tcp/') and '[' not in l: at.append(l[4:]); found.set()
    try: s = zenoh.scout(hello, what='router', config=_config(zenoh))
    except zenoh.ZError: return None
    found.wait(seconds); s.stop(); return at[0] if at else None


class ZenohLink:
    """Zenoh itself, from the eclipse-zenoh package. 

    router='ip:port' joins that router and is nothing itself. router=None is a router, on listen. Then
    partner='ip:port' also links to that router, and keeps trying; join=True links to every router on this network, now or later.
    Linked routers pass everything on, so it does not matter which one the robot, a laptop or a phone is connected to.
    """
    def __init__(s, router=None, listen=f'0.0.0.0:{PORT}', partner='', join=False):
        import zenoh
        s.z = zenoh; c = _config(zenoh); put = lambda k, v: c.insert_json5(k, json.dumps(v))
        put('mode', 'client' if router else 'router')
        small = f'#so_sndbuf={BUFFER};so_rcvbuf={2 * BUFFER}'
        if router: put('connect/endpoints', [f'tcp/{router}{small}']); put('scouting/multicast/enabled', False)
        else: put('listen/endpoints', [f'tcp/{listen}{small}']); put('timestamping/enabled', True); put('adminspace/enabled', True)
        if not router and partner: put('connect/endpoints', [f'tcp/{partner}'])
        if not router and join: put('scouting/multicast/autoconnect', {'router': ['router'], 'peer': ['router', 'peer'], 'client': ['router']})
        s.session = zenoh.open(c); s.is_router = not router; s.id = str(s.session.zid()); s.kept = []; s.closed = threading.Event()

    def publisher(s, key, first=None):
        """first=True goes before everything else and at once, for commands and what steering needs. False goes last, for pictures"""
        P = s.z.Priority; p = s.session.declare_publisher(key, congestion_control=s.z.CongestionControl.DROP, priority={True: P.INTERACTIVE_HIGH, None: P.DATA, False: P.DATA_LOW}[first], express=first is True); s.kept.append(p)
        return lambda data, tag: p.put(data, attachment=tag)

    def subscribe(s, key, got, keep=8):
        """got(bytes) runs in a thread of its own. If it is slower than the messages come, only the newest keep of them wait and
        older ones are forgotten. Zenoh's own way is a queue of 256 that everything else then waits for as well"""
        sub = s.session.declare_subscriber(key, s.z.handlers.RingChannel(keep)); s.kept.append(sub)
        def work():
            while not s.closed.is_set():
                try: x = sub.recv()
                except Exception: return                    # the link was closed
                try: got(bytes(x.payload))
                except Exception as e: print(f'{key}: {type(e).__name__}: {e}')
        threading.Thread(target=work, daemon=True).start()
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

    def linked(s):
        """addresses of the routers that this router, or the one we joined, is linked to"""
        me = s.id if s.is_router else next(iter(map(str, s.session.info.routers_zid())), None)
        for r in s.session.get(f'@/{me}/router', timeout=1.0) if me else ():
            if r.ok is not None: return sorted({l['dst'].split('/')[-1].rsplit(':', 1)[0] for x in json.loads(r.ok.payload.to_string())['sessions'] if x['whatami'] == 'router' for l in x['links'][:1]})
        return []

    def close(s): s.closed.set(); s.session.close()


def own_router(partner='', join=True, port=PORT):
    """a router on this device. If another program here already is one on this port, take a free port and link to that program"""
    try: return ZenohLink(listen=f'0.0.0.0:{port}', partner=partner, join=join)
    except Exception as e:
        if 'in use' not in str(e): raise
        return ZenohLink(listen='0.0.0.0:0', partner=partner or f'127.0.0.1:{port}', join=join)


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

    def publish(s, topic, type_, first=None):
        put, tag = s.link.publisher(s._key(topic, 'MP', type_, 1), first), s._tagger(s.entity); return lambda data: put(data, tag())

    def subscribe(s, topic, type_, got, keep=8): s.link.subscribe(s._key(topic, 'MS', type_, 1), got, keep)
    def serve(s, name, type_, answer): s.link.serve(s._key(name, 'SS', type_, 10), answer)

    def client(s, name, type_):
        """call(request bytes, timeout) returns a future: the reply bytes, or None if nobody answered"""
        key, tag = s._key(name, 'SC', type_, 10), s._tagger(s.entity)
        return lambda data, timeout=2.0: s.pool.submit(s.link.get, key, data, tag(), timeout)

    def close(s): s.pool.shutdown(wait=False, cancel_futures=True); s.link.close()
