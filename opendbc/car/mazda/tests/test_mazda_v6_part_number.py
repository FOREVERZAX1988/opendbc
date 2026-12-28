"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

V6's own part number (values.V6_EPS_FW): it goes with build 0x16 and with no other.
"""
import pytest

from opendbc.car.mazda import angle
from opendbc.car.mazda.tests.test_mazda_angle_stack import V6_FW, ThinEpsCar, _sine, phase, run
from opendbc.car.mazda.values import V6_EPS_FW

OLD = ((0x13, 0xFA90), (0x14, 0xFA90), (0x15, 0x6ADB))            # V5.1, V5.2, V5.3
PHASES = [("idle", 100, False, lambda i: 0., None), ("engaged", 300, True, _sine(3., 300), None)]


def eps(build=angle.V6_BUILD, cal_id=angle.CAL_ID):
  sim = ThinEpsCar()
  sim.build, sim.cal_id = build, cal_id
  return sim


@pytest.mark.parametrize("build,cal_id", [*angle.FIRMWARES, *OLD])
def test_the_part_number_and_the_build_go_together(build, cal_id):
  """Under V6's part number both V6 images steer by angle; a build from before it (an update that did not take) never does, and in angle
  mode neither ever gets a torque request."""
  assert V6_FW == V6_EPS_FW
  recs = run(PHASES, sim=eps(build, cal_id))
  mine = build == angle.V6_BUILD
  engaged = phase(recs, "engaged")
  assert all(r["mode"] == angle.MODE_DRIVE for r in engaged[100:]) if mine else not any(r["mode"] == angle.MODE_DRIVE for r in recs)
  assert any(r["fault_perm"] for r in engaged[100:]) is not mine
  assert mine or recs[-1]["cause"] == angle.Cause.BUILD_OLD
  assert all(r["torque_can"] == 0 and r["frame"]["marker"] == angle.MARKER for r in recs)           # never a torque request, either way
