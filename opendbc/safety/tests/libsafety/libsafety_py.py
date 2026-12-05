import contextlib
import os
import re
import subprocess
import tempfile
from functools import cache
from pathlib import Path
from typing import Any

from cffi import FFI

from opendbc.safety import LEN_TO_DLC

libsafety_dir = os.path.dirname(os.path.abspath(__file__))


@cache
def single_precision_flags() -> list[str]:
  # Clang accepts this GCC flag only as an ignored optimization warning.
  flag = '-fsingle-precision-constant'
  result = subprocess.run(['cc', '-Werror', flag, '-x', 'c', '-c', '-', '-o', os.devnull],
                          input=b'', stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
  return [flag] if result.returncode == 0 else []


def _build_libsafety(release: bool = False) -> str:
  """Compile libsafety.so to a temp file and return its path."""
  root = str(Path(libsafety_dir).parents[3])
  safety_c = os.path.join(libsafety_dir, "safety.c")

  cflags = [
    '-Wall', '-Wextra', '-Werror', '-nostdlib', '-fno-builtin',
    '-std=gnu11', '-Wfatal-errors', '-Wno-pointer-to-int-cast',
    '-g', '-O0', '-fno-omit-frame-pointer', *single_precision_flags(),
  ]
  # Coverage must exclude the branches inserted by UBSan.
  # SAFETY_NO_SANITIZERS=1 builds without either runtime, for hosts whose
  # toolchain ships no ubsan/profile runtime (e.g. AGNOS on the comma three).
  if os.environ.get("SAFETY_NO_SANITIZERS") == "1":
    ldflags = []
  elif os.environ.get("SAFETY_COVERAGE") == "1":
    ldflags = ['-fprofile-arcs', '-ftest-coverage'] if not release else []
  else:
    ldflags = ['-fsanitize=undefined', '-fno-sanitize-recover=undefined']
    # comma devices have no UBSan runtime, trap instead
    if os.environ.get("SAFETY_UBSAN_TRAP") == "1":
      ldflags.append('-fsanitize-trap=undefined')
  cflags += ldflags
  if not release:
    cflags += ['-DALLOW_DEBUG']

  fd, safety_os = tempfile.mkstemp(suffix='.os', dir=libsafety_dir)
  os.close(fd)
  fd, libsafety_so = tempfile.mkstemp(suffix='.so')
  os.close(fd)

  try:
    subprocess.check_call(['cc', '-fPIC', *cflags, '-I', root, '-c', safety_c, '-o', safety_os])
    subprocess.check_call(['cc', '-shared', safety_os, '-o', libsafety_so, *ldflags])
  finally:
    # The object file is only an intermediate, and mkstemp put it inside the
    # repo (dir=libsafety_dir). Leaving it behind grows a 416 KB file per build
    # -- .gitignore's *.os hides it, so the checkout just keeps growing.
    with contextlib.suppress(OSError):
      os.unlink(safety_os)
  return libsafety_so


def cdef_from_files(*paths: Path) -> str:
  source = "\n".join(path.read_text() for path in paths)
  source = re.sub(r"//[^\n]*|/\*.*?\*/", "", source, flags=re.DOTALL)
  # a packed enum is one byte, so the struct layouts match the C build
  source = re.sub(r"typedef enum __attribute__\(\(packed\)\) (\{[^}]*\}) (\w+);",
                  lambda m: f"enum {m.group(1)};\ntypedef {'int8_t' if '-' in m.group(1) else 'uint8_t'} {m.group(2)};", source)
  source = re.sub(r"__attribute__\(\(.*\)\)", "", source)

  # Keep integer constants, type declarations, and function signatures, including definitions.
  # Leading whitespace is allowed so defines inside #ifdef blocks (can.h's STM32F4/CANFD split)
  # are captured; the last definition wins, which for can.h is the non-F4 (CANFD) branch —
  # matching how safety.c is compiled for the test harness.
  constants = re.findall(r"^[ \t]*#define \w+ \d+[UuLl]*[ \t]*$", source, re.MULTILINE)
  types = re.findall(r"^(?:typedef|struct|enum)\b(?:[^;{]|\{[^}]*\})+;", source, re.MULTILINE)
  functions = re.findall(r"^((?!typedef\b|static\b)\w[\w *]*\b\w+\([^;{}]*\))\s*[;{]", source, re.MULTILINE)
  return "\n".join([*constants, *types, *(f"{signature};" for signature in dict.fromkeys(functions))])


ffi = FFI()
safety_dir = Path(libsafety_dir).parents[1]
ffi.cdef(cdef_from_files(safety_dir / "can.h"), packed=True)
# one cdef, so a function both declared in a header and defined in safety.c is only declared once
ffi.cdef(cdef_from_files(safety_dir / "sunnypilot" / "mads_declarations.h", safety_dir / "declarations.h", safety_dir / "ignition.h",
                         Path(libsafety_dir) / "safety.c"))

# Functions not captured by cdef_from_file (macros, non-standard formatting, or generated)
ffi.cdef("""
int get_alternative_experience(void);
int get_desired_angle_last(void);
void set_honda_bosch_long(bool c);
int get_honda_hw(void);
void set_ignition_can(bool c);
int get_temp_debug(void);
void mutation_set_active_mutant(int id);
int mutation_get_active_mutant(void);
""")

ffi.cdef("extern SafetyCopy safety_a; extern SafetyCopy safety_b; extern bool safety_redundancy_fault; extern uint32_t ignition_can_cnt;")

# cffi builds these from the C sources at load time, so there is nothing to check statically
LibSafety = Any
CANPacket = Any

libsafety: LibSafety

def load(path):
  global libsafety
  libsafety = ffi.dlopen(str(path))

def __getattr__(name):
  if name == "libsafety":
    path = _build_libsafety()
    load(path)
    # dlopen keeps the mapping alive after unlink, so the library stays usable
    # while $TMPDIR stops collecting a ~1.1 MB .so per build. Only unlink after a
    # successful load: a failed one leaves the file for diagnosis.
    with contextlib.suppress(OSError):
      os.unlink(path)
    return libsafety
  raise AttributeError(name)

def make_CANPacket(addr: int, bus: int, dat, fill: int = 0):
  ret = ffi.new('CANPacket_t *')
  ret[0].extended = 1 if addr >= 0x800 else 0
  ret[0].addr = addr
  ret[0].data_len_code = LEN_TO_DLC[len(dat)]
  ret[0].bus = bus
  # fill is the buffer past the msg's length, which the safety must never read
  ret[0].data = bytes(dat) + bytes([fill]) * (len(ret[0].data) - len(dat))
  return ret
