"""The assistant's little language: what it can do, and above all what it can not"""
import threading, time
import pytest
from script import Failed, Halt, Mistake, Program

NAMES = dict(go=(2, ('x', 'y')), walk=(1, ('metres',)), distance=(0, ('angle',)), wait=(1, ('seconds',)), clock=(0, ()), print=None)
def run(code, stop=lambda: False, **f):
    out = []; p = Program(code, NAMES); bad = p.check(); assert not bad, bad
    r = p.run(dict(print=out.append, clock=lambda: 5., **f), stop); return r, out


def test_everyday_programs():
    r, out = run('''
        import math, time
        def far(a, least=1): return a > least
        found = []
        for i in range(5):
            if i == 3: continue
            found.append({'x': i, 'name': f'n{i:02d}'})
        found[0].x += 2.5
        n = 0
        while True:
            n += 1
            if n > 10: break
        first, (a, b) = 1, [2, 3]
        try: go(1, y=2)
        except Exception as e: print('no: ' + e)
        else: print('never')
        finally: print('always')
        print([k.name for k in sorted(found, key=lambda t: -t.x) if far(k['x'], least=0.5)], sum(k.x for k in found), 1 / 3, "ok" if n == 11 else "bad", a + b)
        print(min([t for t in found], key=lambda t: t.x).name, math.sqrt(9), "seen " + 3, 3 < None, None is not None)
        def count():
            global n
            n = 0
        count()
        time.sleep(1)
        return n, round(time.time())
    ''', go=lambda x, y: (_ for _ in ()).throw(Failed('blocked')), wait=lambda s: None)
    assert out == ['no: blocked', 'always', '[n04, n00, n02, n01] 9.5 0.333 ok 5', 'n01 3 seen 3 False False'] and r == (0, 5)


@pytest.mark.parametrize('code,why', [
    ('import os', 'import'), ('from os import system', 'import'), ('x = ().__class__', 'no .__class__'), ('x = "a".format', 'no .format'), ('x = "{0.__class__}".format(1)', 'format'), ('open("x")', 'nothing is called open'),
    ('eval("1")', 'nothing is called eval'), ('class A: pass', 'class'), ('getattr(1, "a")', 'nothing is called getattr'), ('go(1)', 'at least|not 1'), ('go(1, 2, 3)', 'not 3'), ('go(1, z=2)', 'has no z'), ('goo(1, 2)', 'Did you mean go'), ('for i in range(3) print(i)', 'line 1'),
    ('walk = 3', 'robot function'), ('def walk(m): pass', 'robot function'), ('go(*[1, 2])', r'\*'), ('', 'empty'), ('x = 9 ** 9 ** 9', 'too large'), ('x = "a" * 10 ** 9', 'too long'), ('x = [0]\nwhile True: x += x', 'too long'), ('x = "a"\nwhile True: x = x + x', 'too long'), ('range(10 ** 9)', 'too long'),
    ('def f(): return f()\nf()', 'too often'), ('x = None\nprint(x.y)', 'line 2.*None'), ('x = {"a": 1}\nx.b', 'It has: a'), ('1 / 0', 'line 1: divided by zero'), ('[1][4]', 'no such place'), ('break', 'inside a loop'), ('x = "%s" % 1\nx.encode()', 'encode'), ('print(y)\ny = 1', 'no value yet'), ('f"{1:{10 ** 9}}"', 'too long')])
def test_what_it_can_not_do(code, why):
    with pytest.raises(Mistake, match=why):
        p = Program(code, NAMES); bad = p.check()
        if bad: raise Mistake('; '.join(bad))
        p.run(dict.fromkeys(NAMES, lambda *a: None))


def test_angles_are_degrees_and_radians_are_understood():
    r, _ = run('import math\na = atan2(1, 1)\nreturn [sin(30), math.sin(math.radians(30)), sin(pi / 6), cos(2 * pi * 3 / 6), sin(30 * pi / 180), a, degrees(a), a * 180 / pi, (180 / pi) * a, math.degrees(math.pi / 4), degrees(-pi + 0)]'); assert r == pytest.approx([.5, .5, .5, -1, .5, 45, 45, 45, 45, 45, -180])
    assert run('return degrees(1)')[0] == pytest.approx(57.2958)


def test_it_ends():
    with pytest.raises(Halt, match='more than'): run('while True: pass')
    stop = threading.Event(); threading.Timer(.3, stop.set).start(); t = time.time()
    with pytest.raises(Halt, match='Stopped'): run('try:\n    while True: wait(0.01)\nexcept: print("caught")\nfinally: walk(1)', stop.is_set, wait=time.sleep, walk=lambda m: pytest.fail('walked after Stop'))
    assert time.time() - t < 1


def test_mistakes_say_where_and_what_it_knew():
    p = Program('```python\na = 1\nwalk(a)\nb = a.x\n```', NAMES)
    with pytest.raises(Mistake, match='line 3'): p.run(dict(walk=lambda m: None))
    assert p.values() == 'a = 1'
