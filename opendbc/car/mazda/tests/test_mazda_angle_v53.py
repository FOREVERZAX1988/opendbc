"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The stand-down flags on pages TRIM and MOTOR (decode_slow) and the stand-downs they name (AngleFeedback.stand_down_cause), which V6 has
from v5.3 (spec revision 3.3). AUTH_LOST and AUTH_HELD came with v5.3's item I, which V6 does not have: they are for the log only.
"""
import random

import pytest

from opendbc.car.mazda import angle
from opendbc.car.mazda.angle import AngleFeedback, Cause, Page, Reason
from opendbc.car.mazda.tests.test_mazda_angle import Run, _feed, _ready_fb, fast, slow, speed_payload, trim_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import AngleEpsCar, phase, run


def _s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_slow_v52(dat):
  """angle.decode_slow as v5.2 shipped it (opendbc 01d9154307), frozen: a page of an unknown or older build decodes to exactly this."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "at_limit": (dat[0] >> 4) == 5 and bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  if page == 0:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == 1:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), seeds=dat[5] & 0x7F, driver=int.from_bytes(dat[6:7], "big", signed=True))
  elif page == 2:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == 3:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1), hands=(dat[6] >> 1) & 0x3,
             drv_oppose=bool(dat[6] & 0x8), assist=bool(dat[6] & 0x40))
  elif page == 4:
    d.update(trim_deg=int.from_bytes(dat[4:6], "big", signed=True) / 4096, trim_learn=bool(dat[6] & 0x1))
  elif page == 5:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
  return d


def _frames():
  """Every page with every byte 6, and random frames of every page and layout."""
  out = [slow(3, Page(p), payload=[0x5A, 0xA5, b6]) for p in range(6) for b6 in range(256)]
  rng = random.Random(53)
  out += [bytes(rng.randrange(256) for _ in range(8)) for _ in range(4000)]
  return out


# the spec's frame_slow (spec30 angle_ref_mazda.py, revision 3.3 T): v53f bits AUTH_LOST 1, MODE 2, SERVICE 4, SET_BAD 8,
# FINE_BAD 16, LIMP 32
def trim_b6(v53f=0, set_id=0, learn=False):
  return int(learn) | set_id << 1 | (v53f & 7) << 5


def motor_b6(v53f=0, hands=0, assist=False):
  return hands << 1 | int(assist) << 6 | (v53f & (angle.V53_SET_BAD | angle.V53_FINE_BAD)) << 1 | (v53f & angle.V53_LIMP) << 2


def trim_page(c, v53f=0, set_id=5):
  return slow(c, Page.TRIM, payload=[0, 0, trim_b6(v53f, set_id)])


def motor_page(c, v53f=0):
  return slow(c, Page.MOTOR, payload=[0, 0, motor_b6(v53f, hands=3)])


def speed_page(c, held=False, kph=0.):
  """A SPEED page, with bit 20 AUTH_HELD (revision 3.3 I: the EPS raised AUTH_LOST while armed or steering)."""
  return slow(c, Page.SPEED, payload=speed_payload(kph, held=held))


def inhibit(fb, c, page):
  """One tick of a stand-down: the 0x219 disarmed with STOCK_INHIBIT, and a flag page."""
  _feed(fb, [(angle.FB_SLOW_ADDR, page), (angle.FB_FAST_ADDR, fast(c, Reason.STOCK_INHIBIT, armed=False))])


class TestDecode:
  def test_no_flag_before_v6_names_itself(self):
    # any page before an IDENT page names the build, or from an older one: v5.2's decode, key for key
    for dat in _frames():
      want = decode_slow_v52(dat)
      for build in (None, 0x15):
        assert angle.decode_slow(dat, build) == want, (dat.hex(), build)
      assert angle.decode_slow(dat) == want

  def test_v6_adds_only_its_flags(self):
    # SPEED gains auth_held (bit 20) and law_suspect (bit 21), and a TRIM page with SET 11-15 is a measurement page, which has
    # no trim_deg or assist_set. Page LIMIT's fields: test_mazda_angle_v6.py
    extra = {Page.MOTOR: {"set_bad", "fine_bad", "limp"}, Page.TRIM: {"assist_set", "auth_lost", "motor_mode", "service"},
             Page.SPEED: {"auth_held", "law_suspect"}}
    # 15: was set() (reserved, flags only); rc4 build g made it MEAS_PASS, the pass timer
    meas = {11: {"lag16", "abs_ok_b"}, 12: {"coarse_offset"}, 13: {"coarse_conf"}, 14: {"lag16", "fine_bad_raw"},
            15: {"pass_timer"}}
    for dat in _frames():
      if dat[1] >> 5 == Page.LIMIT:
        continue
      d, v52 = angle.decode_slow(dat, angle.V6_BUILD), decode_slow_v52(dat)
      sel = (dat[6] >> 1) & 0xF
      if dat[1] >> 5 == Page.TRIM and sel > angle.TRIM_SET_MAX:
        del v52["trim_deg"]
        assert "trim_deg" not in d and "assist_set" not in d, dat.hex()
        assert {k: d[k] for k in v52} == v52 and set(d) - set(v52) == {"auth_lost", "motor_mode", "service", "meas"} | meas[sel]
        assert d["meas"] == sel, dat.hex()
        continue
      assert {k: d[k] for k in v52} == v52 and set(d) - set(v52) == extra.get(dat[1] >> 5, set()), dat.hex()

  def test_flag_bits_are_the_specs(self):
    # every v53f the EPS can hold and every set it can decode, back from the wire exactly
    for v53f in range(64):
      for set_id in range(11):
        t = angle.decode_slow(trim_page(3, v53f, set_id), angle.V6_BUILD)
        m = angle.decode_slow(motor_page(3, v53f), angle.V6_BUILD)
        got = ((angle.V53_AUTH_LOST if t["auth_lost"] else 0) | (angle.V53_MODE if t["motor_mode"] else 0) |
               (angle.V53_SERVICE if t["service"] else 0) | (angle.V53_SET_BAD if m["set_bad"] else 0) |
               (angle.V53_FINE_BAD if m["fine_bad"] else 0) | (angle.V53_LIMP if m["limp"] else 0))
        assert got == v53f and t["assist_set"] == set_id and not t["trim_learn"]
        # v5.2's fields on the same byte keep their meaning
        assert m["hands"] == 3 and not m["assist"] and not m["shaper_clamp"] and not m["drv_oppose"]

  def test_flags_before_the_ident_page_are_not_read(self):
    # a run joined late: whose bits they are is not known yet
    fb = AngleFeedback()
    for i, p in enumerate((motor_page(3, 63), trim_page(4, 63, 15))):
      _feed(fb, [(angle.FB_SLOW_ADDR, p), (angle.FB_FAST_ADDR, fast(3 + i))])
    assert fb.v53_flags == 0 and fb.stand_down_cause is None and fb.assist_set is None
    assert not fb.permanent_fault and not fb.ready


class TestStandDown:
  @pytest.mark.parametrize("flag", [angle.V53_SERVICE, angle.V53_SERVICE | angle.V53_AUTH_LOST, angle.V53_SERVICE | angle.V53_LIMP])
  def test_temporary(self, flag):
    # the EPS hands back (ARMED 0, STOCK_INHIBIT) and names why: not the stock gate's wait but a fault at once, until it
    # clears and the EPS arms on a STANDBY again
    fb, cause = _ready_fb(), Cause.SERVICE
    inhibit(fb, 3, trim_page(3, flag & 7))
    inhibit(fb, 4, motor_page(4, flag))
    assert not fb.ready and not fb.eps_ready and not fb.permanent_fault
    assert fb.stand_down_cause == fb.monitor_cause == fb.cause == cause and fb.monitor_blocked
    assert not fb.stock_inhibit
    # cleared: the next pages without it and an armed 0x219
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(5)), (angle.FB_FAST_ADDR, fast(5))])
    _feed(fb, [(angle.FB_SLOW_ADDR, speed_page(6)), (angle.FB_SLOW_ADDR, motor_page(6)), (angle.FB_FAST_ADDR, fast(6))])
    assert fb.ready and fb.cause == Cause.NONE and fb.monitor_cause is None and not fb.permanent_fault

  def test_plain_stock_inhibit_is_still_the_stock_gate(self):
    # STOCK_INHIBIT with no flag (a stop, a driver override, the camera's fields; the flag page not yet arrived): the stock
    # gate, no fault of its own
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3)), (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.stock_inhibit and fb.monitor_cause is None and fb.stand_down_cause is None and not fb.ready
    # the page with the flag comes up to 96 ms later: from then it is the stand-down
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, angle.V53_SERVICE)), (angle.FB_FAST_ADDR, fast(4, Reason.STOCK_INHIBIT, armed=False))])
    assert not fb.stock_inhibit and fb.monitor_cause == Cause.SERVICE

  def test_a_flag_refuses_drive_even_on_an_armed_frame(self):
    # never happens (each flag disarms the EPS): if it did, no DRIVE on this side either
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3, angle.V53_SERVICE)), (angle.FB_FAST_ADDR, fast(3))])
    assert not fb.ready and fb.cause == Cause.SERVICE
    for flag, page, cause in ((angle.V53_MODE, trim_page, Cause.MOTOR_MODE), (angle.V53_SET_BAD, motor_page, Cause.SET_INVALID)):
      fb = _ready_fb()
      _feed(fb, [(angle.FB_SLOW_ADDR, page(3, flag)), (angle.FB_FAST_ADDR, fast(3))])
      assert not fb.ready and fb.cause == cause, flag

  def test_auth_lost_on_an_armed_frame_is_a_log(self, monkeypatch):
    # DRIVE proceeds; the flag is one log line
    logs = []
    monkeypatch.setattr(angle.carlog, "warning", lambda x: logs.append(x))
    r = Run()
    r.fb._test_held = True
    _feed(r.fb, [(angle.FB_SLOW_ADDR, speed_page(r.ctr, held=True, kph=72.)), (angle.FB_SLOW_ADDR, trim_page(r.ctr, angle.V53_AUTH_LOST))],
          dt=0., speed=72.)
    modes = [r.step()[0] for _ in range(angle.STANDBY_HOLD_FRAMES + 1)]
    assert modes[-1] == angle.MODE_DRIVE and r.fb.v53_flags & angle.V53_AUTH_LOST
    assert r.fb.stand_down_cause is None and r.fb.monitor_cause is None and r.fb.cause == Cause.NONE
    assert [x["flags"] for x in logs if x.get("event") == "mazdaAngleEpsFlags"] == [angle.V53_AUTH_LOST]

  def test_fine_bad_and_limp_alone_are_logs(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, motor_page(3, angle.V53_FINE_BAD | angle.V53_LIMP)), (angle.FB_FAST_ADDR, fast(3))])
    assert fb.v53_flags == angle.V53_FINE_BAD | angle.V53_LIMP and fb.stand_down_cause is None and fb.ready

  def test_flags_age_out_with_the_telemetry(self):
    fb = _ready_fb()
    inhibit(fb, 3, trim_page(3, angle.V53_SERVICE))
    assert fb.monitor_cause == Cause.SERVICE
    _feed(fb, [], dt=angle.V53_FLAG_AGE_S + 0.01)
    assert fb.v53_flags == 0 and fb.stand_down_cause is None and fb.monitor_cause is None and fb.cause == Cause.NO_TELEMETRY

  @pytest.mark.parametrize("flag,cause,page", [(angle.V53_MODE, Cause.MOTOR_MODE, trim_page),
                                               (angle.V53_SET_BAD, Cause.SET_INVALID, motor_page)])
  def test_held_flags_are_permanent_once_confirmed(self, flag, cause, page):
    fb = _ready_fb()
    c = 3
    # fewer than V53_STICKY_PAGES in a row: a temporary stand-down, and a page without it starts the count over
    for n in (angle.V53_STICKY_PAGES - 1, angle.V53_STICKY_PAGES - 1):
      for _ in range(n):
        inhibit(fb, c, page(c, flag))
        c = angle.next_counter(c)
        assert fb.cause == fb.monitor_cause == cause and not fb.permanent_fault
      inhibit(fb, c, page(c))
      c = angle.next_counter(c)
    for _ in range(angle.V53_STICKY_PAGES):
      assert not fb.permanent_fault
      inhibit(fb, c, page(c, flag))
      c = angle.next_counter(c)
    assert fb.permanent_fault and fb.cause == cause and fb.steer_actuator_delay is None
    # for the drive: clean pages, a new run, silence
    _feed(fb, [(angle.FB_SLOW_ADDR, page(c)), (angle.FB_FAST_ADDR, fast(c))])
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(0)), (angle.FB_FAST_ADDR, fast(0))])
    _feed(fb, [], dt=1.)
    assert fb.permanent_fault and not fb.ready and fb.cause == cause

  def test_order(self):
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, motor_page(3, angle.V53_SET_BAD)), (angle.FB_FAST_ADDR, fast(3, Reason.STOCK_INHIBIT, armed=False))])
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, angle.V53_AUTH_LOST | angle.V53_SERVICE)),
               (angle.FB_FAST_ADDR, fast(4, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.cause == Cause.SET_INVALID
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(5, angle.V53_AUTH_LOST | angle.V53_SERVICE | angle.V53_MODE)),
               (angle.FB_FAST_ADDR, fast(5, Reason.STOCK_INHIBIT, armed=False))])
    assert fb.cause == Cause.MOTOR_MODE

  def test_logged_on_change(self, monkeypatch):
    logs = []
    for level in ("info", "warning", "error"):
      monkeypatch.setattr(angle.carlog, level, lambda x, level=level: logs.append((level, x)))
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(3, 0, set_id=5)), (angle.FB_FAST_ADDR, fast(3))])
    _feed(fb, [(angle.FB_SLOW_ADDR, trim_page(4, 0, set_id=5)), (angle.FB_FAST_ADDR, fast(4))])
    inhibit(fb, 5, trim_page(5, angle.V53_AUTH_LOST, set_id=5))
    ev = [(lv, x["flags"], x["set"]) for lv, x in logs if x.get("event") == "mazdaAngleEpsFlags"]
    assert ev == [("info", 0, 5), ("warning", angle.V53_AUTH_LOST, 5)]
    assert fb.assist_set == 5
    c = 6
    for _ in range(angle.V53_STICKY_PAGES):
      inhibit(fb, c, motor_page(c, angle.V53_SET_BAD))
      c = angle.next_counter(c)
    assert [x["set"] for lv, x in logs if x.get("event") == "mazdaAngleEpsSetInvalid" and lv == "error"] == [5]

  def test_trim_page_still_read(self):
    # the TRIM value beside the flags
    fb = _ready_fb()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.TRIM, payload=trim_payload(-2048, learn=True)[:2] + [trim_b6(0, 8, True)])),
               (angle.FB_FAST_ADDR, fast(3))])
    assert fb.trim_deg == -0.5 and fb.trim_learn and fb.assist_set == 8 and fb.ready


class TestSender:
  def test_drive_ends_on_a_stand_down(self):
    r = Run()
    for _ in range(angle.STANDBY_HOLD_FRAMES + 1):
      r.step()
    assert r.s.drive
    for _ in range(3):
      assert r.step(reason=Reason.STEERING, desired=1.)[0] == angle.MODE_DRIVE
    # the EPS hands back: its closing 0x219 (ARMED 0, STOCK_INHIBIT) and the TRIM page that says why
    _feed(r.fb, [(angle.FB_SLOW_ADDR, trim_page(r.ctr, angle.V53_SERVICE))], speed=72.)
    assert r.step(reason=Reason.STOCK_INHIBIT, armed=False, desired=1.)[0] == angle.MODE_STANDBY
    assert r.s.cause == Cause.SERVICE and r.fb.monitor_cause == Cause.SERVICE
    # STANDBY at the wheel while it lasts, whatever the plan
    for _ in range(20):
      mode, target = r.step(reason=Reason.STOCK_INHIBIT, armed=False, desired=5., wheel=0.3)
      assert (mode, target) == (angle.MODE_STANDBY, 3)


def test_allowed_sets():
  # every assist set (owner, 2026-12-20): SET_BAD only for an invalid set word
  assert angle.V53_SET_MASK == 0x7FE and angle.V53_ALLOWED_SETS == tuple(range(1, 11))


def test_causes_have_schema_names():
  # opendbc's causes reach carStateSP by name (card_ext angle_eps_cause_name): these four in camelCase. AUTH_LOST is
  # raised by nothing, its number stays for old logs
  assert {c.name for c in (Cause.AUTH_LOST, Cause.MOTOR_MODE, Cause.SERVICE, Cause.SET_INVALID)} == \
    {"AUTH_LOST", "MOTOR_MODE", "SERVICE", "SET_INVALID"}
  assert len({int(c) for c in Cause}) == len(Cause)


def test_feedback_fresh_object_has_no_flags():
  fb = AngleFeedback()
  assert fb.v53_flags == 0 and fb.assist_set is None and fb.stand_down_cause is None
  assert not fb.motor_mode_held and not fb.set_invalid


class V53EpsCar(AngleEpsCar):
  """The stack's EPS stand-in with the stand-down flags: v53f (the spec's bits) on pages TRIM and MOTOR, and any of MODE, SERVICE
  or SET_BAD disarms it with STOCK_INHIBIT on every frame it takes, as the cave's inhibit beside stock_inhibit does; AUTH_LOST
  does not (V6 has no item I).
  report False: the flags stay off the wire, the hand-back alone. SET_BAD
  also follows the car's raw assist set word (set_id) as the cave's G item does: a set outside 1..10 is invalid, and TRIM then
  reports set 0. held (SPEED page bit 20 AUTH_HELD) is set when AUTH_LOST rises while
  the stand-in is armed or steering, and clears with it."""

  def __init__(self):
    super().__init__()
    self.v53f = 0
    self.set_id = 5
    self.report = True
    self.held = False
    self.auth_was = False

  @property
  def flags(self):
    return self.v53f | (0 if self.set_valid else angle.V53_SET_BAD)

  @property
  def set_valid(self):
    return 1 <= self.set_id <= 10 and bool(angle.V53_SET_MASK >> self.set_id & 1)

  def page_payload(self, page):
    f = self.flags if self.report else 0
    if page == Page.TRIM:
      return [0, 0, trim_b6(f, self.set_id if self.report and self.set_valid else 0)]
    if page == Page.MOTOR:
      return [0, 0, motor_b6(f)]
    return [0, 0, 0]

  def _send(self, msgs, tick, closing):
    super()._send(msgs, tick, closing)
    addr, b, bus = msgs[-1]
    if addr == angle.FB_SLOW_ADDR and b[1] >> 5 == Page.SPEED and self.held and self.report:
      b = bytearray(b)
      b[4] |= 0x10
      b[7] = angle.fb_checksum(angle.FB_SLOW_ADDR, b)
      msgs[-1] = (addr, bytes(b), bus)

  def react(self, sends, allowed):
    auth = bool(self.flags & angle.V53_AUTH_LOST)
    if auth and not self.auth_was:
      self.held = self.armed or self.drive
    elif not auth:
      self.held = False
    self.auth_was = auth
    super().react(sends, allowed)
    if self.flags & angle.V53_STAND_DOWN and not self.stock and self.gate_open and not self.silent:
      self.armed, self.drive, self.reason = False, False, Reason.STOCK_INHIBIT


class TestStack:
  V = 20.

  def _run(self, flag, start, end, report=True, n=700):
    sim = V53EpsCar()
    sim.report = report

    def setup(s, i):
      s.v53f = flag if start <= i < end else 0
    recs = run([("steer", 200, True, lambda i: 3., None), ("event", n, True, lambda i: 3., setup)], v=self.V, sim=sim,
               controlsd=True)
    return phase(recs, "event")

  def test_temporary_stand_down(self):
    recs = self._run(angle.V53_SERVICE, 10, 310)
    assert all(r["mode"] == angle.MODE_DRIVE for r in recs[:10]) and all(r["ok"] for r in recs)
    drop = next(r["i"] for r in recs if r["mode"] == angle.MODE_STANDBY)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    # DRIVE ends on the closing 0x219; steerFaultTemporary once the TRIM page names why (every 96 ms), not after the stock
    # gate's 3.5 s and only at road speed
    assert drop <= 12 and trip <= 10 + 13, (drop, trip)
    assert recs[trip]["fault_cause"] == Cause.SERVICE and not any(r["fault_perm"] for r in recs)
    assert all(r["fault_temp"] and r["mode"] == angle.MODE_STANDBY for r in recs[trip:310])
    # cleared: the fault goes and DRIVE comes back after STANDBY
    clear = next(r["i"] for r in recs[310:] if not r["fault_temp"])
    back = next(r["i"] for r in recs[clear:] if r["mode"] == angle.MODE_DRIVE)
    assert clear <= 310 + 30 and back - clear <= 30, (clear, back)
    assert recs[-1]["mode"] == angle.MODE_DRIVE and not recs[-1]["fault_temp"]

  def test_without_the_flags_it_is_the_stock_gates_wait(self):
    # the same hand-back with the flags off the wire: DRIVE ends as fast, but nothing
    # is shown for the stock gate's ANGLE_STOCK_GATE_T (3.5 s) and the 1 s after it
    recs = self._run(angle.V53_SERVICE, 10, 600, report=False)
    assert next(r["i"] for r in recs if r["mode"] == angle.MODE_STANDBY) <= 12
    trip = next(r["i"] for r in recs if r["fault_temp"])
    assert trip >= 10 + 450, trip

  @pytest.mark.parametrize("flag,cause", [(angle.V53_MODE, Cause.MOTOR_MODE), (angle.V53_SET_BAD, Cause.SET_INVALID)])
  def test_held_stand_down_is_permanent(self, flag, cause):
    recs = self._run(flag, 10, 10_000)
    trip = next(r["i"] for r in recs if r["fault_temp"])
    perm = next(r["i"] for r in recs if r["fault_perm"])
    # at once a temporary fault, then for the drive once V53_STICKY_PAGES of its pages said so (TRIM 96 ms, MOTOR 48 ms)
    period = 10 if flag == angle.V53_MODE else 5
    assert trip <= 10 + 13 and perm <= 10 + angle.V53_STICKY_PAGES * period + 3, (trip, perm)
    assert all(not r["fault_perm"] for r in recs[:10 + (angle.V53_STICKY_PAGES - 1) * period - 13])
    assert all(r["fault_perm"] and r["mode"] == angle.MODE_STANDBY for r in recs[perm:])
    assert recs[-1]["fault_cause"] == cause   # the feedback's cause (the sender's is none with lateral off)

  @pytest.mark.parametrize("set_id", range(16))
  def test_every_valid_set_steers(self, set_id):
    # every set 1..10 steers; an invalid set word (0, or above 10): the EPS never arms, and the first engage shows it for
    # the drive
    sim = V53EpsCar()
    sim.set_id = set_id
    recs = run([("x", 300, True, lambda i: 3., None)], v=self.V, sim=sim, controlsd=True)
    if 1 <= set_id <= 10:
      assert recs[-1]["mode"] == angle.MODE_DRIVE and not any(r["fault_temp"] or r["fault_perm"] for r in recs)
    else:
      assert all(r["mode"] == angle.MODE_STANDBY for r in recs)
      assert recs[-1]["fault_perm"] and recs[-1]["fault_cause"] == Cause.SET_INVALID
