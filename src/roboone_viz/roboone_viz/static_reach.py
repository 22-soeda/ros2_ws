# -*- coding: utf-8 -*-
"""静歩行の設定ごとに、足先が実機の脚で届くかを走査する。

static_gait.yaml の swing_height の表はこれで作った。前後・左右・斜め・切り返しの
指令を static_walk に流し、各時刻の足先 (骨盤から見た位置) を leg_service の
IK + 機構層 (reach.py) に通して、届かない時刻を数える。

    python3 src/roboone_viz/roboone_viz/static_reach.py \
        --swing-height 0.035,0.03,0.025,0.02 --com-offset 0.01,0.005,0,-0.005,-0.01

先に colcon build --packages-select roboone_kinematics (leg_service を使う)。
★足裏は水平で見ている (reach.py の注記。home_pose の rpy・body_pitch が 0 の前提)。
"""

import argparse
import itertools
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'roboone_walk_ref'))

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from roboone_viz.reach import LegReach
else:
    from .reach import LegReach

from roboone_walk_ref.static_walk import (check_static_gait, StaticGaitParams,  # noqa: E402
                                          StaticWalkEngine)

DT = 0.005
# 指令の時間は「全速前進の 1 歩」に比例させる。この値 (zmp_tol 10mm・t_swing 0.6s の 1 歩)
# のとき 0.5s / 8s / 9.5s / 16s / 26s になる。歩きを遅くしても同じ歩の並びを見るため
T_CYCLE_REF = 2.13


def time_scale(sp):
    """指令の時間に掛ける倍率 (= 全速前進の 1 歩 / 2.13s)。"""
    return check_static_gait(sp)['t_cycle_fwd'] / T_CYCLE_REF


def _on(sx, sy, k):
    return lambda t: (sx, sy) if 0.5 * k <= t < 9.5 * k else (0.0, 0.0)


def _two(a, b, k):
    return lambda t: (a if 0.5 * k <= t < 8.0 * k else
                      b if 8.0 * k <= t < 16.0 * k else (0.0, 0.0))


def profiles(sx, sy, k=1.0):
    """前後・左右・斜め 4 方向と、前後・左右の切り返し、前進 -> 斜め の 11 通り。

    sx, sy は歩幅の上限 (step_max) [m/歩]。k は time_scale()。motion ノードの起動時の門
    (motion_config.cpp の checkStaticWalkEnvelope) が同じ組を回す。変えたら両方を揃える。
    """
    dx, dy = 0.8 * sx, 0.625 * sy     # 斜めは楕円制限の内側
    return {
        'fwd': _on(sx, 0.0, k), 'back': _on(-sx, 0.0, k),
        'left': _on(0.0, sy, k), 'right': _on(0.0, -sy, k),
        'diag_fl': _on(dx, dy, k), 'diag_fr': _on(dx, -dy, k),
        'diag_bl': _on(-dx, dy, k), 'diag_f2': _on(0.7 * sx, 0.75 * sy, k),
        'rev_x': _two((sx, 0.0), (-sx, 0.0), k),
        'rev_y': _two((0.0, sy), (0.0, -sy), k),
        'fwd_diag': _two((sx, 0.0), (0.7 * sx, -0.75 * sy), k),
    }


def scan(reach, sp):
    """{シナリオ名: (届かない時刻の数, 最初の 1 点)}。全部届けば空。

    26s x k 回し、2k 周期に 1 回見る (歩の速さによらず 1 歩あたりの点の数が同じ)。
    """
    k = time_scale(sp)
    t_end = 26.0 * k
    every = max(1, int(2.0 * k + 0.5))   # C++ の lround と同じ丸め
    cache = {}

    def ok(side, x, y, z):
        k = (side, round(x, 1), round(y, 1), round(z, 1))
        if k not in cache:
            cache[k] = reach.ok(*k)
        return cache[k]

    bad = {}
    for name, fn in profiles(*sp.step_max, k).items():
        e = StaticWalkEngine(sp)
        n, first = 0, None
        for i in range(int(t_end / DT)):
            o = e.update(*fn(i * DT), DT)
            if i % every:
                continue
            for side, f in (('L', o.left_foot), ('R', o.right_foot)):
                rel = [(f[k] - o.pelvis[k]) * 1000.0 for k in range(3)]
                if not ok(side, *rel):
                    n += 1
                    if first is None:
                        first = (round(o.t, 2), o.state, side,
                                 round(rel[0]), round(rel[1]), round(f[2] * 1000.0))
        if n:
            bad[name] = (n, first)
    return bad


def main(argv=None):
    ap = argparse.ArgumentParser(description='静歩行の設定ごとに足先が届くかを走査する')
    ap.add_argument('--static-gait', default=None, help='元にする static_gait.yaml')
    ap.add_argument('--swing-height', default=None, help='足上げ [m] (カンマ区切り)')
    ap.add_argument('--com-offset', default=None, help='重心の横ずらし [m] (+ で外側。カンマ区切り)')
    ap.add_argument('--sy-max', default=None, help='横の歩幅の上限 [m/歩] (カンマ区切り)')
    ap.add_argument('-v', '--verbose', action='store_true', help='届かない最初の 1 点を出す')
    args = ap.parse_args(argv)

    base_path = args.static_gait or (
        Path(__file__).resolve().parents[2] / 'roboone_walk_ref' / 'config' / 'static_gait.yaml')
    base = StaticGaitParams.from_yaml(str(base_path))

    def axis(s, default):
        return [float(v) for v in s.split(',')] if s else [default]

    reach = LegReach.find()
    if reach is None:
        print('leg_service が見つからない (colcon build --packages-select roboone_kinematics)')
        return 1
    try:
        for h, off, sy in itertools.product(
                axis(args.swing_height, base.swing_height),
                axis(args.com_offset, base.com_offset_y),
                axis(args.sy_max, base.step_max[1])):
            sp = StaticGaitParams(**dict(base.to_dict(), swing_height=h, com_offset_y=off,
                                         step_max=(base.step_max[0], sy)))
            bad = scan(reach, sp)
            total = sum(v[0] for v in bad.values())
            head = f'h={h * 1000:4.0f}mm  offset={off * 1000:+4.0f}mm  sy_max={sy * 1000:.0f}mm'
            print(f'{head}  届かない時刻 {total:5d}  ' +
                  ('全時刻届く' if not bad else ' '.join(sorted(bad))), flush=True)
            if args.verbose:
                for name, (n, first) in sorted(bad.items()):
                    print(f'    {name:9s} {n:4d}  最初: t={first[0]} {first[1]} {first[2]}脚 '
                          f'骨盤から ({first[3]}, {first[4]}) mm 足上げ {first[5]} mm')
    finally:
        reach.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
