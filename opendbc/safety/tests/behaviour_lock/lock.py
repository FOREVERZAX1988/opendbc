#!/usr/bin/env python3
"""Behaviour lock for the Mazda safety mode.

Records every call the Mazda safety tests, the default-mode tests and a seeded fuzz over every Mazda param make
into libsafety (see tracer.py), and compares it with mazda.lock, one digest per test. A refactor must leave every
digest unchanged; a change in behaviour shows up as the tests whose digests moved.

  lock.py check                    record and compare with mazda.lock (exit 1 on any change)
  lock.py update                   record and rewrite mazda.lock
  lock.py record TRACE             record the full trace to TRACE
  lock.py diff OLD NEW [--ignore FIELD ...]
                                   first differing line of each test between two full traces; fields whose path
                                   ends in FIELD are dropped first (e.g. a field a change removed)

To see what a change did, record a trace on the tree before and after it and diff them. A test starts from the
state the test before it left, so removing or renaming a test can change the next test's first call.
"""
import argparse
import hashlib
import os
import re
import subprocess
import sys
import tempfile
from collections import OrderedDict
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
LOCK_FILE = HERE / "mazda.lock"
TESTS = ["opendbc/safety/tests/test_mazda.py", "opendbc/safety/tests/test_mazda_angle.py",
         "opendbc/safety/tests/test_defaults.py", "opendbc/safety/tests/behaviour_lock/fuzz_mazda.py"]


def record(trace, strict=True):
  env = dict(os.environ, BEHAVIOUR_LOCK_TRACE=str(Path(trace).resolve()), PYTHONHASHSEED="0")
  cmd = [sys.executable, "-m", "pytest", "-q", "-p", "no:xdist", "-p", "no:randomly", "-p", "no:cacheprovider",
         "-p", "opendbc.safety.tests.behaviour_lock.tracer", "--rootdir", str(ROOT), *TESTS]
  r = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
  if r.returncode != 0:
    tail = "\n".join(r.stdout.splitlines()[-30:]) + r.stderr[-2000:]
    if strict:
      sys.exit(tail + "\nthe tests failed: the lock is only checked on a passing suite")
    print(tail + "\nthe tests failed: trace recorded anyway", file=sys.stderr)


def per_test(trace, ignore=()):
  pat = re.compile(r"(?:[\w.\[\]]*\.)?(?:" + "|".join(map(re.escape, ignore)) + r")=[^,} |]*,?") if ignore else None
  tests = OrderedDict()
  with open(trace) as f:
    for line in f:
      test = line.split("|", 1)[0]
      if pat is not None:
        line = pat.sub("", line).replace(",}", "}").replace(", |", " |")
      tests.setdefault(test, []).append(line)
  return tests


def digests(trace):
  out = OrderedDict()
  with open(trace, "rb") as f:
    for line in f:
      test = line.split(b"|", 1)[0].decode()
      out.setdefault(test, hashlib.sha256()).update(line)
  return OrderedDict((t, h.hexdigest()[:16]) for t, h in out.items())


def read_lock():
  out = OrderedDict()
  for line in LOCK_FILE.read_text().splitlines():
    if line and not line.startswith("#"):
      digest, test = line.split(" ", 1)
      out[test] = digest
  return out


def main():
  p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  sub = p.add_subparsers(dest="cmd", required=True)
  sub.add_parser("check")
  sub.add_parser("update")
  sub.add_parser("record").add_argument("trace")
  d = sub.add_parser("diff")
  d.add_argument("old")
  d.add_argument("new")
  d.add_argument("--ignore", nargs="+", default=[])
  args = p.parse_args()

  if args.cmd == "record":
    record(args.trace, strict=False)
    return 0

  if args.cmd == "diff":
    old, new = per_test(args.old, args.ignore), per_test(args.new, args.ignore)
    same = 0
    for t in [*old, *(t for t in new if t not in old)]:
      a, b = old.get(t), new.get(t)
      if a == b:
        same += 1
      elif a is None or b is None:
        print(f"{'only in NEW' if a is None else 'only in OLD'}: {t}")
      else:
        i = next((i for i, (x, y) in enumerate(zip(a, b, strict=False)) if x != y), min(len(a), len(b)))
        print(f"changed: {t} (call {i + 1} of {len(a)}/{len(b)})")
        print("  OLD " + (a[i].rstrip()[:400] if i < len(a) else "<end>"))
        print("  NEW " + (b[i].rstrip()[:400] if i < len(b) else "<end>"))
    print(f"{same} tests identical")
    return 0

  with tempfile.TemporaryDirectory() as tmp:
    trace = Path(tmp) / "trace"
    record(trace)
    now = digests(trace)
    calls = sum(1 for _ in open(trace))

  if args.cmd == "update":
    LOCK_FILE.write_text("# behaviour lock digests (lock.py): one per test, sha256 of its trace\n" +
                         f"# {len(now)} tests, {calls} calls\n" + "".join(f"{d} {t}\n" for t, d in now.items()))
    print(f"wrote {LOCK_FILE.relative_to(ROOT)}: {len(now)} tests, {calls} calls")
    return 0

  locked = read_lock()
  changed = [t for t in now if t in locked and locked[t] != now[t]]
  added = [t for t in now if t not in locked]
  removed = [t for t in locked if t not in now]
  for label, tests in (("changed", changed), ("new", added), ("gone", removed)):
    for t in tests:
      print(f"{label}: {t}")
  print(f"{len(now) - len(changed) - len(added)} of {len(now)} tests identical ({calls} calls)")
  return 1 if changed or added or removed else 0


if __name__ == "__main__":
  sys.exit(main())
