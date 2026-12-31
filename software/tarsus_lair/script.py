"""A small language for robot programs. The assistant writes them when a job needs repeating, counting, comparing or deciding while
walking; a person can write them too. It looks like Python, but this file runs it word by word, so a program can only do what is
listed here and what the robot offers by name. No files, no internet, no import, no joint.

    for angle in range(0, 360, 90):
        face(angle)
        if distance_ahead() > 1:
            walk(0.5)

    p = Program(code, names=('face', 'walk', ...)); p.check() -> list of mistakes, before anything moves; p.run(functions)
"""
import ast, difflib, math, operator, time

STEPS, DEEP, LONG, WORDS = 400_000, 30, 20_000, 40_000           # most steps, calls inside calls, items in a list, letters in a text


class Rad(float):
    """an angle in radians. Every other number that is an angle is in degrees, so sin(30) is a half, and sin(radians(30)) and sin(pi / 6) are too"""
    def _with(f): return lambda s, o: Rad(f(float(s), float(o)))
    __add__ = __radd__ = _with(operator.add); __sub__, __rsub__ = _with(operator.sub), _with(lambda a, b: b - a); __mul__ = __rmul__ = _with(operator.mul); __neg__ = lambda s: Rad(-float(s)); __mod__ = _with(operator.mod)
    def __truediv__(s, o): return float(s) / float(o) if isinstance(o, Rad) else Rad(float(s) / o)
class Deg(float): """certainly in degrees, so that degrees() leaves it"""
def _turn(a): return float(a) if isinstance(a, Rad) else math.radians(a)
def degrees(a): return a if isinstance(a, Deg) else Deg(math.degrees(a))


MATH = {'sin': lambda a: math.sin(_turn(a)), 'cos': lambda a: math.cos(_turn(a)), 'tan': lambda a: math.tan(_turn(a)), 'atan2': lambda y, x: Deg(math.degrees(math.atan2(y, x))), 'hypot': math.hypot, 'sqrt': math.sqrt, 'degrees': degrees, 'radians': lambda a: Rad(_turn(a)), 'floor': math.floor, 'ceil': math.ceil}
PLAIN = {'abs': abs, 'round': round, 'len': len, 'int': int, 'float': float, 'bool': bool, 'str': None, 'min': min, 'max': max, 'sum': sum, 'sorted': None, 'any': any, 'all': all, 'list': None, 'dict': dict, 'set': None, 'range': None, 'enumerate': None, 'zip': None, 'reversed': None}
METHODS = {list: ('append', 'pop', 'insert', 'remove', 'index', 'count', 'extend', 'reverse', 'sort'), dict: ('get', 'keys', 'values', 'items', 'pop'), str: ('lower', 'upper', 'strip', 'split', 'join', 'startswith', 'endswith', 'replace', 'count', 'find', 'title')}
OPS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv, ast.FloorDiv: operator.floordiv, ast.Mod: operator.mod, ast.Pow: operator.pow}
TESTS = {ast.Eq: operator.eq, ast.NotEq: operator.ne, ast.Lt: operator.lt, ast.LtE: operator.le, ast.Gt: operator.gt, ast.GtE: operator.ge, ast.Is: lambda a, b: a is b if None in (a, b) else a == b, ast.IsNot: lambda a, b: a is not b if None in (a, b) else a != b, ast.In: lambda a, b: a in b, ast.NotIn: lambda a, b: a not in b}
WORDS_FOR = {ast.Import: 'import', ast.ImportFrom: 'import', ast.ClassDef: 'class', ast.With: 'with', ast.Nonlocal: 'nonlocal', ast.AsyncFunctionDef: 'async', ast.Await: 'await', ast.Yield: 'yield', ast.Delete: 'del', ast.Set: 'a set', ast.NamedExpr: ':='}
CONSTANTS = {'pi': Rad(math.pi), 'inf': math.inf}


class Mistake(Exception): """the program is wrong"""
class Failed(Exception): """the robot could not do it. try/except in a program catches this and nothing else"""
class Halt(Exception): """the person, or a limit, ended it"""
class _Break(Exception): pass
class _Next(Exception): pass
class _Return(Exception):
    def __init__(s, value): s.value = value


class _Function:
    def __init__(s, name, args, body, outer): s.name, s.args, s.body, s.outer = name, args, body, outer


class _Habits(ast.NodeTransformer):
    """what people and language models write out of habit, and what is meant by it"""
    def __init__(s, same): s.same = same
    def visit_Name(s, n): n.id = s.same.get(n.id, n.id); return n
    def visit_BinOp(s, n):
        """a * 180 / pi and the like"""
        s.generic_visit(n); is_ = lambda x, k: isinstance(x, ast.Name) and x.id == 'pi' if k == 'pi' else isinstance(x, ast.Constant) and x.value == k; l, r = n.left, n.right
        for name, a, b in (('degrees', 180, 'pi'), ('radians', 'pi', 180)):
            if isinstance(n.op, ast.Div) and is_(r, b) and isinstance(l, ast.BinOp) and isinstance(l.op, ast.Mult) and (is_(l.left, a) or is_(l.right, a)): e = l.right if is_(l.left, a) else l.left
            elif isinstance(n.op, ast.Mult) and any(isinstance(x, ast.BinOp) and isinstance(x.op, ast.Div) and is_(x.left, a) and is_(x.right, b) for x in (l, r)): e = r if isinstance(l, ast.BinOp) and isinstance(l.op, ast.Div) and is_(l.left, a) and is_(l.right, b) else l
            else: continue
            return ast.copy_location(ast.Call(ast.copy_location(ast.Name(name, ast.Load()), n), [e], []), n)
        return n
    def visit_Import(s, n): return ast.copy_location(ast.Pass(), n) if all(a.name in ('math', 'time', 'robot') and not a.asname for a in n.names) else n
    def visit_ImportFrom(s, n): return ast.copy_location(ast.Pass(), n) if n.module in ('math', 'time', 'robot') else n
    def visit_Attribute(s, n):
        s.generic_visit(n)
        if isinstance(n.value, ast.Name) and n.value.id in ('math', 'time', 'robot'): return ast.copy_location(ast.Name({'sleep': 'wait', 'time': 'clock'}.get(n.attr, n.attr) if n.value.id == 'time' else n.attr, n.ctx), n)
        return n
    def visit_ExceptHandler(s, n): s.generic_visit(n); n.type = None; return n
    def visit_Raise(s, n):
        s.generic_visit(n); e = n.exc; n.exc = ast.copy_location(e.args[0] if isinstance(e, ast.Call) and e.args else ast.Constant('stopped by the program'), n); n.cause = None; return n


class Program:
    def __init__(s, code, names=(), same={}):
        """same: other words for them. names: the robot's functions, each name with the least and the most arguments it takes, and the names of these"""
        s.code = _bare(code); s.same = same; s.names = names if isinstance(names, dict) else dict.fromkeys(names); s.line = 0; s.steps = 0; s.names_now = {}; s.stop = lambda: False; s.tree = None

    # before it runs
    def check(s):
        """what is wrong with it, as lines a person or a language model can act on. Empty: it can run"""
        if len(s.code) > WORDS: return ['The program is too long']
        try: s.tree = _Habits(s.same).visit(ast.parse(s.code))
        except SyntaxError as e: return [f'line {e.lineno}: {e.msg}: {(e.text or "").strip()}']
        except (ValueError, RecursionError, MemoryError) as e: return [str(e) or 'The program cannot be read']
        if not s.tree.body: return ['The program is empty']
        own = {n.name: n for n in ast.walk(s.tree) if isinstance(n, ast.FunctionDef)}; known = {*s.names, *own, *PLAIN, *MATH, *CONSTANTS, 'print', 'True', 'False'} | {n.id for n in ast.walk(s.tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)} | {a.arg for n in ast.walk(s.tree) if isinstance(n, (ast.FunctionDef, ast.Lambda)) for a in n.args.args} | {n.name for n in ast.walk(s.tree) if isinstance(n, ast.ExceptHandler) and n.name}
        bad = []; say = lambda n, t: bad.append(f'line {getattr(n, "lineno", 0)}: {t}')
        for n in ast.walk(s.tree):
            if type(n) in WORDS_FOR: say(n, f'{WORDS_FOR[type(n)]} is not part of this language')
            elif isinstance(n, (ast.stmt, ast.expr)) and not hasattr(s, '_' + type(n).__name__): say(n, f'{type(n).__name__} is not part of this language')
            elif isinstance(n, ast.Name) and n.id not in known: say(n, f'nothing is called {n.id}{_meant(n.id, known)}')
            elif isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store) and n.id in s.names: say(n, f'{n.id} is the name of a robot function, so a variable needs another name')
            elif isinstance(n, ast.FunctionDef) and (n.decorator_list or n.args.vararg or n.args.kwarg or n.args.kwonlyargs): say(n, 'a function takes plain names only')
            elif isinstance(n, ast.FunctionDef) and n.name in s.names: say(n, f'{n.name} is a robot function already')
            elif isinstance(n, ast.Call):
                f = n.func
                if any(k.arg is None for k in n.keywords) or any(isinstance(a, ast.Starred) for a in n.args): say(n, '* and ** are not part of this language')
                elif isinstance(f, ast.Attribute):
                    if f.attr not in {m for v in METHODS.values() for m in v}: say(n, f'.{f.attr}() is not part of this language')
                elif not isinstance(f, ast.Name): say(n, 'only a name can be called')
                elif f.id in s.names and s.names[f.id]:
                    least, takes = s.names[f.id]; given = len(n.args) + len(n.keywords); most = len(takes); odd = [k.arg for k in n.keywords if k.arg not in takes]
                    if odd: say(n, f'{f.id} has no {odd[0]}. It takes: {", ".join(takes) or "nothing"}')
                    elif not least <= given <= most: say(n, f'{f.id} takes {", ".join(takes) or "nothing"}{"" if least == most else f", at least {least}"}, not {given} values')
        return list(dict.fromkeys(bad))[:8]

    # running
    def run(s, functions, stop=lambda: False, told=lambda line: None, steps=STEPS):
        """functions: name -> what it does. Returns what the program returned at its top level or None. Mistake, Failed or Halt end it"""
        if s.tree is None and (bad := s.check()): raise Mistake('; '.join(bad))
        s.robot, s.stop, s.told, s.most = functions, stop, told, steps; s.steps = s.depth = 0; s.names_now = s.top = scope = dict(CONSTANTS); s.outside = {}
        try: s._body(s.tree.body, scope)
        except _Return as r: return r.value
        except (_Break, _Next): raise Mistake(f'line {s.line}: break and continue belong inside a loop')
        except (Mistake, Failed, Halt): raise
        except RecursionError: raise Mistake(f'line {s.line}: too deep')
        except Exception as e: raise Mistake(f'line {s.line}: {_plain(e)}')

    def _tick(s, node):
        s.steps += 1; s.line = getattr(node, 'lineno', s.line)
        if s.steps > s.most: raise Halt(f'line {s.line}: it went on for more than {s.most} steps')
        if s.steps % 32 == 0 and s.stop(): raise Halt('Stopped')
    def _body(s, body, v):
        for n in body: s._tick(n); s.told(s.line); getattr(s, '_' + type(n).__name__)(n, v)
    def _of(s, n, v): s._tick(n); return getattr(s, '_' + type(n).__name__)(n, v)

    # statements
    def _Expr(s, n, v): s._of(n.value, v)
    def _Pass(s, n, v): pass
    def _Break(s, n, v): raise _Break
    def _Continue(s, n, v): raise _Next
    def _Return(s, n, v): raise _Return(s._of(n.value, v) if n.value else None)
    def _FunctionDef(s, n, v): v[n.name] = _Function(n.name, n.args, n.body, v)
    def _Global(s, n, v): s.outside.setdefault(id(v), set()).update(n.names)
    def _Raise(s, n, v): raise Failed(_text(s._of(n.exc, v)))
    def _Assign(s, n, v):
        x = s._of(n.value, v)
        for t in n.targets: s._put(t, x, v)
    def _AnnAssign(s, n, v): n.value and s._put(n.target, s._of(n.value, v), v)
    def _AugAssign(s, n, v): s._put(n.target, s._math(type(n.op), s._of(_read(n.target), v), s._of(n.value, v)), v)
    def _put(s, t, x, v):
        if isinstance(t, ast.Name): (s.top if t.id in s.outside.get(id(v), ()) else v)[t.id] = x
        elif isinstance(t, (ast.Tuple, ast.List)):
            x = list(x)
            if len(x) != len(t.elts): raise Mistake(f'line {s.line}: {len(x)} values for {len(t.elts)} names')
            for a, b in zip(t.elts, x): s._put(a, b, v)
        elif isinstance(t, ast.Subscript):
            to = s._of(t.value, v); k = s._of(t.slice, v)
            if not isinstance(to, (list, dict)): raise Mistake(f'line {s.line}: only a list or a dict can be changed like this')
            to[k] = x; s._fits(to)
        elif isinstance(t, ast.Attribute) and isinstance(to := s._of(t.value, v), dict): to[t.attr] = x
        else: raise Mistake(f'line {s.line}: this cannot be given a value')
    def _If(s, n, v): s._body(n.body if s._of(n.test, v) else n.orelse, v)
    def _While(s, n, v):
        while s._of(n.test, v):
            try: s._body(n.body, v)
            except _Break: return
            except _Next: pass
        s._body(n.orelse, v)
    def _For(s, n, v):
        for x in list(s._of(n.iter, v)):
            s._put(n.target, x, v)
            try: s._body(n.body, v)
            except _Break: return
            except _Next: pass
        s._body(n.orelse, v)
    def _Try(s, n, v):
        try:
            try: s._body(n.body, v)
            except Failed as e:
                if not n.handlers: raise
                if n.handlers[0].name: v[n.handlers[0].name] = str(e)
                s._body(n.handlers[0].body, v)
            else: s._body(n.orelse, v)
        finally:
            if n.finalbody and not s.stop(): s._body(n.finalbody, v)
    def _Assert(s, n, v):
        if not s._of(n.test, v): raise Failed(str(s._of(n.msg, v)) if n.msg else f'line {s.line}: what was expected is not so')

    # expressions
    def _Constant(s, n, v):
        if isinstance(n.value, (bytes, complex)) or n.value is Ellipsis: raise Mistake(f'line {s.line}: numbers, text, True, False and None only')
        return n.value
    def _Name(s, n, v):
        if n.id in v: return v[n.id]
        if n.id in s.top: return s.top[n.id]
        raise Mistake(f'line {s.line}: {n.id} has no value yet')
    def _List(s, n, v): return [s._of(x, v) for x in n.elts]
    def _Tuple(s, n, v): return tuple(s._of(x, v) for x in n.elts)
    def _Dict(s, n, v): return {s._of(k, v): s._of(x, v) for k, x in zip(n.keys, n.values)}
    def _BinOp(s, n, v): return s._math(type(n.op), s._of(n.left, v), s._of(n.right, v))
    def _math(s, op, a, b):
        if op not in OPS: raise Mistake(f'line {s.line}: this sign is not part of the language')
        if op is ast.Pow and (abs(b) > 64 or abs(a) > 1e6): raise Mistake(f'line {s.line}: that number would be too large')
        if op is ast.Mult and (isinstance(a, (str, list, tuple)) and isinstance(b, int) and len(a) * b > LONG or isinstance(b, (str, list, tuple)) and isinstance(a, int) and len(b) * a > LONG): raise Mistake(f'line {s.line}: that would be too long')
        if op is ast.Add and isinstance(a, str) != isinstance(b, str): a, b = _text(a), _text(b)             # "found " + 3: everybody means the same by it
        return s._fits(OPS[op](a, b))
    def _fits(s, x):
        if isinstance(x, (str, list, dict, tuple)) and len(x) > LONG or isinstance(x, int) and abs(x) > 1 << 200: raise Mistake(f'line {s.line}: that grew too long')
        return x
    def _UnaryOp(s, n, v): x = s._of(n.operand, v); return not x if isinstance(n.op, ast.Not) else -x if isinstance(n.op, ast.USub) else +x
    def _BoolOp(s, n, v):
        for k in n.values:
            x = s._of(k, v)
            if bool(x) != isinstance(n.op, ast.And): return x
        return x
    def _Compare(s, n, v):
        a = s._of(n.left, v)
        for op, k in zip(n.ops, n.comparators):
            b = s._of(k, v)
            if type(op) in (ast.Lt, ast.LtE, ast.Gt, ast.GtE) and None in (a, b): return False            # None is "nothing there": neither nearer nor farther
            if not TESTS[type(op)](a, b): return False
            a = b
        return True
    def _IfExp(s, n, v): return s._of(n.body if s._of(n.test, v) else n.orelse, v)
    def _JoinedStr(s, n, v): return s._fits(''.join(x.value if isinstance(x, ast.Constant) else s._FormattedValue(x, v) for x in n.values))
    def _FormattedValue(s, n, v):
        x = s._of(n.value, v); how = s._JoinedStr(n.format_spec, v) if n.format_spec else ''
        if len(how) > 8: raise Mistake(f'line {s.line}: this format is too long')
        return format(x, how) if how and x is not None else _text(x)
    def _Slice(s, n, v): return slice(*(None if k is None else s._of(k, v) for k in (n.lower, n.upper, n.step)))
    def _Subscript(s, n, v):
        x, k = s._of(n.value, v), s._of(n.slice, v)
        if x is None: raise Mistake(f'line {s.line}: there is nothing to take a part of, the value is None. Test for None first')
        if isinstance(x, dict) and k not in x: raise Mistake(f'line {s.line}: it has no {k!r}. It has: {", ".join(map(str, x))}')
        return x[k]
    def _Attribute(s, n, v):
        x = s._of(n.value, v)
        if x is None: raise Mistake(f'line {s.line}: .{n.attr} of nothing, the value is None. Test for None first')
        if isinstance(x, dict) and n.attr in x: return x[n.attr]
        raise Mistake(f'line {s.line}: it has no .{n.attr}' + (f'. It has: {", ".join(map(str, x))}' if isinstance(x, dict) else ''))
    def _comprehend(s, n, v, make):
        out, inner = [], dict(v)
        def go(k):
            if k == len(n.generators): out.append(make(inner)); s._fits(out); return
            g = n.generators[k]
            for x in list(s._of(g.iter, inner)):
                s._put(g.target, x, inner)
                if all(s._of(c, inner) for c in g.ifs): go(k + 1)
        go(0); return out
    def _ListComp(s, n, v): return s._comprehend(n, v, lambda i: s._of(n.elt, i))
    _GeneratorExp = _ListComp
    def _Lambda(s, n, v): return _Function('this function', n.args, [ast.copy_location(ast.Return(n.body), n)], v)
    def _DictComp(s, n, v): return dict(s._comprehend(n, v, lambda i: (s._of(n.key, i), s._of(n.value, i))))

    def _Call(s, n, v):
        a, k = [s._of(x, v) for x in n.args], {x.arg: s._of(x.value, v) for x in n.keywords}; f = n.func; line = s.line
        if isinstance(f, ast.Attribute):
            x = s._of(f.value, v); may = next((m for t, m in METHODS.items() if isinstance(x, t)), ())
            if f.attr not in may: raise Mistake(f'line {line}: {"None" if x is None else type(x).__name__} has no .{f.attr}()')
            r = getattr(x, f.attr)(*a, **k); s._fits(x); return list(r) if f.attr in ('keys', 'values', 'items') else s._fits(r)
        name = f.id; own = v.get(name, s.top.get(name))
        if isinstance(own, _Function): return s._own(own, a, k)
        if name == 'print': return s.robot['print'](' '.join(map(_text, a))) if 'print' in s.robot else None
        if name in s.robot:
            r = s.robot[name](*a, **k); s.line = line
            if s.stop(): raise Halt('Stopped')
            return r
        if name in MATH: return MATH[name](*a, **k)
        if name == 'str': return _text(*a)
        if name == 'range':
            r = range(*(int(x) for x in a))
            if len(r) > LONG: raise Mistake(f'line {line}: that range is too long')
            return list(r)
        if name in ('sorted', 'min', 'max'):
            by = k.pop('key', None); f = {'sorted': sorted, 'min': min, 'max': max}[name]; a = [[x for x in a[0] if x is not None]] if len(a) == 1 and name != 'sorted' else a
            return f(*a, **k, **({'key': lambda x: s._own(by, [x], {})} if by else {}))
        if name == 'set': return list(dict.fromkeys(a[0])) if a else []
        if name in ('list', 'enumerate', 'zip', 'reversed'): return s._fits(list({'list': list, 'enumerate': enumerate, 'zip': zip, 'reversed': reversed}[name](*a, **k)))
        if name in PLAIN: return PLAIN[name](*a, **k)
        raise Mistake(f'line {line}: {name} cannot be called')

    def _own(s, f, a, k):
        if not isinstance(f, _Function): raise Mistake(f'line {s.line}: this is not a function')
        names = [x.arg for x in f.args.args]; rest = dict(zip(names[len(names) - len(f.args.defaults):], f.args.defaults)); v = {**({} if f.outer is s.top else f.outer), **dict(zip(names, a))}
        if len(a) > len(names) or (odd := set(k) - set(names)): raise Mistake(f'line {s.line}: {f.name} takes {", ".join(names) or "nothing"}')
        v.update(k)
        for x in names:
            if x not in v or x not in names[:len(a)] and x not in k:
                if x not in rest: raise Mistake(f'line {s.line}: {f.name} needs {x}')
                v[x] = s._of(rest[x], s.top)
        s.depth += 1
        if s.depth > DEEP: raise Mistake(f'line {s.line}: {f.name} calls itself too often')
        try: s._body(f.body, v)
        except _Return as r: return r.value
        finally: s.depth -= 1; s.outside.pop(id(v), None)

    def values(s):
        """what its names hold now, short, to see how far it got"""
        return ', '.join(f'{k} = {_text(x)[:60]}' for k, x in s.names_now.items() if k not in CONSTANTS and not isinstance(x, _Function))[:600]


def _read(t):
    """the same place, to be read"""
    t = ast.parse(ast.unparse(t), mode='eval').body; return t
def _text(x): return 'none' if x is None else f'{x:.3g}' if isinstance(x, float) and abs(x) < 1e6 else str(x) if not isinstance(x, (list, tuple, dict)) else '[' + ', '.join(map(_text, x)) + ']' if not isinstance(x, dict) else '{' + ', '.join(f'{k}: {_text(y)}' for k, y in x.items()) + '}'
def _plain(e): return {ZeroDivisionError: 'divided by zero', IndexError: 'the list has no such place'}.get(type(e)) or (f'there is no {e}' if isinstance(e, KeyError) else str(e) or type(e).__name__)
def _meant(name, known): c = difflib.get_close_matches(name, sorted(known), 1, .6); return f'. Did you mean {c[0]}?' if c else ''
def _bare(code):
    """without the ``` that language models like to put around code, and without a common margin"""
    import re, textwrap
    m = re.search(r'```[a-zA-Z]*\n(.*?)```', code, re.S); return textwrap.dedent(m[1] if m else code).replace('\t', '    ').strip('\n') + '\n'
