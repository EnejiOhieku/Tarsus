"""Builds the C core for this computer and loads it, so tests and the simulator run the firmware's own code.

from tarsus_core import C, ffi
Needs gcc (or $CC) and the cffi package. Rebuilds itself when a source file changes.
"""
import hashlib, os, pathlib, re, subprocess, tempfile
import cffi

HERE = pathlib.Path(__file__).resolve().parent
HEADERS = sorted((HERE / 'include/tarsus').glob('*.h'))
SOURCES = sorted((HERE / 'src').glob('*.c'))
CC = os.environ.get('CC', 'gcc')


def _declarations():
    """the headers as cffi wants them: no includes, macros expanded, no C++ guards"""
    with tempfile.TemporaryDirectory() as d:
        for name in ('stdint.h', 'stdbool.h', 'stddef.h', 'math.h', 'string.h'): (pathlib.Path(d) / name).touch()
        text = ''.join(f'#include "tarsus/{h.name}"\n' for h in HEADERS)
        out = subprocess.run([CC, '-E', '-P', '-nostdinc', f'-I{d}', f'-I{HERE / "include"}', '-'], input=text, capture_output=True, text=True, check=True).stdout
    return re.sub(r'__attribute__\s*\(\(.*?\)\)|_Static_assert\s*\(.*?\);', '', out)


def build(sanitize=False):
    flags = ['-std=c11', '-O2', '-g', '-Wall', '-Wextra', '-Werror', '-Wdouble-promotion', '-fPIC', '-shared', *(['-fsanitize=address,undefined', '-fno-sanitize-recover=all'] if sanitize else [])]
    key = hashlib.sha256(b''.join(p.read_bytes() for p in (*HEADERS, *SOURCES)) + ' '.join([CC, *flags]).encode()).hexdigest()[:16]
    lib = pathlib.Path(tempfile.gettempdir()) / f'tarsus_core_{os.getuid() if hasattr(os, "getuid") else 0}' / f'{key}.so'
    if not lib.exists():
        lib.parent.mkdir(exist_ok=True, mode=0o700); part = lib.with_suffix(f'.{os.getpid()}')
        subprocess.run([CC, *flags, f'-I{HERE / "include"}', '-o', str(part), *map(str, SOURCES), '-lm'], check=True); part.replace(lib)
    return lib


ffi = cffi.FFI(); ffi.cdef(_declarations()); C = ffi.dlopen(str(build(bool(os.environ.get('TARSUS_SANITIZE')))))
