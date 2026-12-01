# -*- coding: utf-8 -*-
"""walk_core — ROS 非依存の歩行計画ライブラリ。

docs/ros2_walk_implementation.pdf の設計に従う。時計も乱数も持たず、
update(sx, sy, dt) の入力列 (sx, sy は歩幅 [m/歩]) だけで決定的に動く。
"""

from .engine import (ESTOP, IDLE, LEFT, RIGHT, START, STEP, StepRecord, STOP,
                     WalkEngine, WalkOutputs)
from .params import GaitParams

__all__ = [
    'GaitParams', 'WalkEngine', 'WalkOutputs', 'StepRecord',
    'IDLE', 'START', 'STEP', 'STOP', 'ESTOP', 'LEFT', 'RIGHT',
]
