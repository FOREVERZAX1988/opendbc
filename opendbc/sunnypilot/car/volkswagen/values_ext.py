"""
Fork (sunnypilot/Macan) and upstream (zoompilot) contributions.
Both files were independently created; this merged module keeps both classes.
"""

from enum import IntFlag


class VolkswagenFlagsSP(IntFlag):
  STOP_AND_GO = 1  # Macan 起步跟停：原厂停车保持态时由视觉模型决定起步，OP 代发 RESUME 按键帧解除


class VolkswagenSafetyFlagsSP:
  # MEB on stock ACC: no ACC_18/ACC_19/TA_01, GRA_ACC_01 for cancel and, while engaged, the set
  # speed buttons. Set means the stricter mode, so a panda that lacks it never allows less.
  MEB_STOCK_ACC = 1
