# -*- coding: utf-8 -*-
"""walk_core の単体テスト。

docs/ros2_walk_implementation.pdf §9 の「ROS なしの単体テスト」に対応する:
  * 生成した p(t) と xC(t) が ẍC = ω²(xC − p) を満たす (数値微分で残差を見る)
  * 各周期で ZMP 参照が支持足 (静止時は支持多角形) の上にある
  * START → STEP → STOP の一連で ξ が発散せず中点に収束する
  * 同じ入力列で同じ出力列が出る (決定性)
IK の往復テストは roboone_kinematics 側にある。

指令は歩幅 [m/歩] (2026-09-26 から)。数値は既定の T = 0.60 s で旧速度指令を換算したもの
(例: 旧 0.10 m/s = 歩幅 0.06 m)。
"""

import math

import pytest

from roboone_walk_ref.walk_core import (GaitParams, IDLE, LEFT, START, STEP, WalkEngine)

DT = 0.005


def run(cmd_fn, t_end, engine=None):
    """cmd_fn(t) -> (sx, sy) [m/歩] を t_end 秒流して出力列を返す。"""
    e = engine or WalkEngine()
    outs = []
    for i in range(int(round(t_end / DT))):
        outs.append(e.update(*cmd_fn(i * DT), DT))
    return e, outs


def stop_after(t_stop, sx, sy):
    return lambda t: (sx, sy) if t < t_stop else (0.0, 0.0)


# ---------------------------------------------------------------- 力学の整合
def test_com_follows_lipm():
    """重心が ẍC = ω²(xC − p) を満たすこと (歩の内部、ZMP 一定の区間で確認)。"""
    p = GaitParams()
    w2 = p.omega ** 2
    _, outs = run(stop_after(3.0, 0.06, 0.0), 5.0)
    checked = 0
    for k in range(1, len(outs) - 1):
        a, b, c = outs[k - 1], outs[k], outs[k + 1]
        # ZMP が動いた周期 (歩の境界) は除く
        if not (a.state == b.state == c.state == STEP):
            continue
        if a.zmp != b.zmp or b.zmp != c.zmp:
            continue
        for ax in (0, 1):
            acc = (c.com[ax] - 2 * b.com[ax] + a.com[ax]) / DT / DT
            ref = w2 * (b.com[ax] - b.zmp[ax])
            # オイラー積分 (文書どおり) なので O(ω·dt) ≈ 4% の残差は許す
            assert acc == pytest.approx(ref, abs=max(0.10 * abs(ref), 0.02))
        checked += 1
    assert checked > 300


def test_xi_closed_form():
    """ξ が ξ̇ = ω(ξ − p) の閉形式に乗っていること。"""
    p = GaitParams()
    _, outs = run(stop_after(3.0, 0.06, 0.018), 5.0)
    for k in range(len(outs) - 1):
        a, b = outs[k], outs[k + 1]
        if not (a.state == b.state == STEP) or a.zmp != b.zmp:
            continue
        e = math.exp(p.omega * DT)
        for ax in (0, 1):
            pred = a.zmp[ax] + (a.xi[ax] - a.zmp[ax]) * e
            # 歩の最終周期は境界処理で t_local が T に丸められるので緩めに見る
            assert b.xi[ax] == pytest.approx(pred, abs=5e-3)


def test_zmp_stays_under_feet():
    """ZMP 参照が常に接地している足の凸包 (線分近似 + 足裏半長) の中にあること。"""
    half_foot = 0.05   # 足裏の半長のつもりの余裕
    _, outs = run(stop_after(3.0, 0.072, 0.024), 6.0)
    for o in outs:
        lf, rf = o.left_foot, o.right_foot
        grounded = [f for f in (lf, rf) if f[2] < 1e-9]
        d = min(_dist_to_segment(o.zmp, grounded[0], grounded[-1]), 1e9)
        assert d < half_foot, f't={o.t} zmp={o.zmp} feet={grounded}'


def _dist_to_segment(pt, a, b):
    abx, aby = b[0] - a[0], b[1] - a[1]
    den = abx * abx + aby * aby
    dot = (pt[0] - a[0]) * abx + (pt[1] - a[1]) * aby
    u = 0.0 if den == 0 else max(0.0, min(1.0, dot / den))
    px, py = a[0] + u * abx, a[1] + u * aby
    return math.hypot(pt[0] - px, pt[1] - py)


# ------------------------------------------------------------ 収束と停止姿勢
@pytest.mark.parametrize('sx,sy', [
    (0.06, 0.0), (0.09, 0.0), (-0.06, 0.0),
    (0.0, 0.036), (0.0, -0.036), (0.048, 0.03), (-0.048, -0.03),
])
def test_start_walk_stop_converges(sx, sy):
    """全方向で START → STEP → STOP が完走し、足が揃って ξ が中点に収束すること。"""
    p = GaitParams()
    e, outs = run(stop_after(4.0, sx, sy), 8.0)
    o = outs[-1]
    assert o.state == IDLE
    lf, rf = o.left_foot, o.right_foot
    # 足が揃う: y 間隔は W、x はそろう
    assert lf[1] - rf[1] == pytest.approx(p.foot_spacing, abs=1e-3)
    assert lf[0] - rf[0] == pytest.approx(0.0, abs=1e-3)
    # ξ と重心が両足の中点にある
    mid = [(lf[0] + rf[0]) / 2, (lf[1] + rf[1]) / 2]
    for ax in (0, 1):
        assert o.xi[ax] == pytest.approx(mid[ax], abs=2e-3)
        assert o.com[ax] == pytest.approx(mid[ax], abs=2e-3)
    # 発散していない
    for oo in outs:
        assert all(math.isfinite(v) for v in (*oo.xi, *oo.com, *oo.zmp))
        assert abs(oo.xi[0]) < 2.0 and abs(oo.xi[1]) < 2.0


@pytest.mark.parametrize('ds', [0.0, 0.08])
@pytest.mark.parametrize('sx,sy', [(0.06, 0.0), (0.0, 0.036), (0.048, 0.03)])
def test_no_com_jump_into_idle(ds, sx, sy):
    """止まって待機 (IDLE) に入るとき、重心 (= 骨盤の狙い) が 1 周期で飛ばないこと。

    待機は重心を両足の中点に置き直すので、静止の判定 settle_eps が粗いと残りを一度に
    跳ぶ。2 mm のときは MuJoCo の機体が 35 ms 浮いた (2026-12-02)。
    """
    e, outs = run(stop_after(3.0, sx, sy), 9.0, WalkEngine(GaitParams(ds_time=ds)))
    assert outs[-1].state == IDLE
    for a, b, c in zip(outs, outs[1:], outs[2:]):
        for ax in (0, 1):
            assert abs(c.com[ax] - 2 * b.com[ax] + a.com[ax]) < 0.3e-3


@pytest.mark.parametrize('ds', [0.0, 0.08])
@pytest.mark.parametrize('sx,sy', [(0.06, 0.0), (0.0, 0.036), (0.0, -0.036)])
def test_single_start_per_command(ds, sx, sy):
    """指令の立ち上がりで、歩き出し (START) と待機 (IDLE) を行き来しないこと。

    指令は step_rate で少しずつ立ち上がるので、START に入った直後の歩幅は
    step_start_eps をわずかに超えただけ。step_stop_eps のほうが大きいと、押し出しの
    打ち切りで STOP に落ちて往復する (2026-12-02 までの 0.003 / 0.006 で 3〜4 回)。
    """
    e, outs = run(stop_after(3.0, sx, sy), 9.0, WalkEngine(GaitParams(ds_time=ds)))
    states = [o.state for o in outs]
    assert sum(1 for a, b in zip(states, states[1:]) if a == IDLE and b == START) == 1


@pytest.mark.parametrize('sx,sy,ex,ey', [
    (0.06, 0.0, 1, 0), (-0.06, 0.0, -1, 0),
    (0.0, 0.036, 0, 1), (0.0, -0.036, 0, -1),
    (0.048, 0.03, 1, 1), (0.048, -0.03, 1, -1),
])
def test_net_displacement_direction(sx, sy, ex, ey):
    """正味の移動が指令の方向を向くこと (回転なしの平行移動)。"""
    e, outs = run(stop_after(4.0, sx, sy), 8.0)
    o = outs[-1]
    mid = [(o.left_foot[0] + o.right_foot[0]) / 2,
           (o.left_foot[1] + o.right_foot[1]) / 2]
    if ex:
        assert mid[0] * ex > 0.15
    else:
        assert abs(mid[0]) < 0.02
    if ey:
        assert mid[1] * ey > 0.08
    else:
        assert abs(mid[1]) < 0.02


def test_feet_never_cross():
    """左足は常に右足より左 (y_L > y_R)。脚同士の干渉なし。"""
    for cmd in [(0.072, 0.0), (0.0, 0.048), (0.0, -0.048), (0.06, 0.036), (-0.06, -0.036)]:
        _, outs = run(stop_after(4.0, *cmd), 8.0)
        for o in outs:
            gap = o.left_foot[1] - o.right_foot[1]
            assert gap > 0.03, f'cmd={cmd} t={o.t} gap={gap}'


def test_lateral_leads_with_travel_side_foot():
    """横移動は進行方向側の足から踏み出すこと。"""
    e, _ = run(stop_after(2.0, 0.0, 0.036), 3.0)
    assert e.steps[0].support == -1     # 左へ → 右足支持で左足から
    e, _ = run(stop_after(2.0, 0.0, -0.036), 3.0)
    assert e.steps[0].support == +1     # 右へ → 左足支持で右足から


# ---------------------------------------------------------------- 決定性ほか
def test_deterministic():
    """同じ入力列で同じ出力列 (文書 §1.3)。"""
    def cmd(t):
        return (0.048 * math.sin(t), 0.024 * math.cos(1.3 * t))
    _, a = run(cmd, 6.0)
    _, b = run(cmd, 6.0)
    for oa, ob in zip(a, b):
        assert oa == ob


def test_command_shaping_saturates():
    """指令の飽和と楕円制限 (式 1, 2 読み替え)。"""
    p = GaitParams()
    e, outs = run(lambda t: (10.0, 10.0), 3.0)
    for o in outs:
        assert abs(o.step[0]) <= p.step_max[0] + 1e-9
        assert abs(o.step[1]) <= p.step_max[1] + 1e-9
        s = math.hypot(o.step[0] / p.step_max[0], o.step[1] / p.step_max[1])
        assert s <= 1.0 + 1e-6


def test_landing_within_clamp():
    """確定した着地点が名目からのクランプ域に収まること (式 11)。"""
    p = GaitParams()

    def cmd(t):
        # 荒い指令変化でもクランプ内
        return (0.09, 0.048) if int(t * 2) % 2 == 0 else (-0.09, -0.048)
    e, _ = run(cmd, 8.0)
    walked = [r for r in e.steps if r.p_land is not None]
    assert len(walked) > 5
    for r in walked:
        assert abs(r.p_land[0] - r.p_nom[0]) <= p.step_clamp_x + 1e-9
        dy = r.p_land[1] - r.p_nom[1]
        assert -p.step_clamp_out - 1e-9 <= dy <= p.step_clamp_out + 1e-9


def test_swing_foot_height_profile():
    """遊脚が持ち上がって頂点 h_sw に達し、着地で 0 に戻ること。"""
    p = GaitParams()
    _, outs = run(stop_after(3.0, 0.06, 0.0), 5.0)
    zmax = max(max(o.left_foot[2], o.right_foot[2]) for o in outs)
    assert zmax == pytest.approx(p.swing_height, abs=2e-3)
    for o in outs:
        z = max(o.left_foot[2], o.right_foot[2])
        assert -p.td_overdrive - 1e-6 <= z <= p.swing_height + 1e-6


def test_estop_freezes():
    e = WalkEngine()
    for i in range(200):
        e.update(0.06, 0.0, DT)
    o1 = e.update(0.06, 0.0, DT, estop=True)
    o2 = e.update(0.06, 0.0, DT, estop=False)   # ラッチ: 解除は reset (home 技) から
    assert o1.state == 'ESTOP' and o2.state == 'ESTOP'
    assert o1.left_foot == o2.left_foot and o1.xi == o2.xi


# ------------------------------------------------------------ 両足支持 (ds_time)
def test_ds_default_is_off():
    """ds_time の既定は 0 で、両足支持の出力は立たない (従来と同じ)。"""
    assert GaitParams().ds_time == 0.0
    _, outs = run(stop_after(3.0, 0.06, 0.0), 6.0)
    assert not any(o.double_support for o in outs)


def test_ds_dcm_follows_moving_zmp():
    """両足支持で ZMP が動いている間も、ξ と重心が LIPM の式に乗っていること。

    ξ が ξ̇ = ω(ξ − p) を満たし、重心が ẋC = ω(ξ − xC) で進めば ẍC = ω²(xC − p) になる。
    ξ は閉形式なので中点則で細かく見る。重心の加速度を二階差分で見ないのは、
    オイラー積分の誤差 (ω²·dt·|ṗ| ≈ 0.04 m/s²) が、0 を横切る加速度に比べて大きいから。
    """
    p = GaitParams(ds_time=0.4)
    w = p.omega
    _, outs = run(stop_after(3.0, 0.048, 0.012), 6.0, WalkEngine(p))
    checked = 0
    for k in range(len(outs) - 1):
        a, b = outs[k], outs[k + 1]
        # 入った周期は、前の区間の積分で進んだ値なので除く
        if not (a.double_support and b.double_support and a.ds_elapsed > 0.0):
            continue
        for ax in (0, 1):
            dxi = (b.xi[ax] - a.xi[ax]) / DT
            mid = w * ((a.xi[ax] + b.xi[ax]) / 2 - (a.zmp[ax] + b.zmp[ax]) / 2)
            assert dxi == pytest.approx(mid, abs=2e-3)
            assert b.com[ax] == pytest.approx(
                a.com[ax] + w * (b.xi[ax] - a.com[ax]) * DT, abs=1e-12)
        checked += 1
    assert checked > 200


@pytest.mark.parametrize('ds,sx,sy', [
    (0.2, 0.06, 0.0), (0.4, 0.06, 0.0), (0.4, -0.06, 0.0), (0.4, 0.0, 0.024),
    (0.4, 0.0, -0.024), (0.4, 0.048, 0.015), (0.4, 0.0, 0.0),
])
def test_ds_start_walk_stop_converges(ds, sx, sy):
    """両足支持ありでも歩き出して止まり、足が揃って ξ が中点に来ること。"""
    p = GaitParams(ds_time=ds)
    e, outs = run(stop_after(4.5, sx, sy), 12.0, WalkEngine(p))
    o = outs[-1]
    assert o.state == IDLE
    lf, rf = o.left_foot, o.right_foot
    assert lf[1] - rf[1] == pytest.approx(p.foot_spacing, abs=1e-3)
    assert lf[0] - rf[0] == pytest.approx(0.0, abs=1e-3)
    mid = ((lf[0] + rf[0]) / 2, (lf[1] + rf[1]) / 2)
    assert o.xi[0] == pytest.approx(mid[0], abs=2e-3)
    assert o.xi[1] == pytest.approx(mid[1], abs=2e-3)
    assert max(abs(v) for oo in outs for v in oo.xi) < 1.0
    # 指令どおりに歩いた区間では着地点のクランプに当たらない (step_rate の範囲内)
    assert not any(r.clamped for r in e.steps)


def test_ds_steady_state_repeats():
    """一定の指令で歩き続けると、同じ足の歩の頭の状態 (ZMP の出発点から見た ξ) が繰り返すこと。"""
    p = GaitParams(ds_time=0.4)
    e = WalkEngine(p)
    starts = {1: [], -1: []}
    was_ds = False
    for i in range(int(9.0 / DT)):
        o = e.update(0.0, 0.018, DT)
        if o.double_support and not was_ds and o.state == STEP:
            starts[e.sup].append((o.xi[0] - e.ds_from[0], o.xi[1] - e.ds_from[1]))
        was_ds = o.double_support
    for side in (1, -1):
        s = starts[side]
        assert len(s) >= 3
        # 立ち上がり (step_rate で指令が伸びる間) を過ぎた 2 つを比べる
        (ax, ay), (bx, by) = s[-2], s[-1]
        assert ax == pytest.approx(bx, abs=1e-4)
        assert ay == pytest.approx(by, abs=1e-4)


def test_ds_outputs_during_double_support():
    """両足支持の間は support=0・phase=0・両足接地で、ZMP は両足の間を動く。"""
    p = GaitParams(ds_time=0.4)
    _, outs = run(stop_after(3.0, 0.06, 0.018), 8.0, WalkEngine(p))
    runs, cur = [], 0
    for o in outs:
        if o.double_support:
            assert o.support == 0 and o.phase == 0.0
            assert o.left_foot[2] == 0.0 and o.right_foot[2] == 0.0
            assert _dist_to_segment(o.zmp, o.left_foot, o.right_foot) < 1e-9
            # 入った周期は経過 0 (その周期はまだ前の区間の積分で進んでいる)
            assert 0.0 <= o.ds_elapsed < p.ds_time
            cur += 1
        else:
            assert o.ds_elapsed == 0.0
            if cur:
                runs.append(cur)
            cur = 0
    # 両足支持は毎回 Td ちょうど (最後の両足支持も含む)
    n = int(round(p.ds_time / DT))
    assert len(runs) >= 4
    assert all(r == n for r in runs)


# ------------------------------------------------------ 踏み出し補正 (xi_fb)
def test_xi_fb_zero_is_feedforward():
    """xi_fb = (0, 0) を渡しても、渡さないときと 1 ビットも変わらない (付け直しも 0)。"""
    p = GaitParams(ds_time=0.2)
    a, b = WalkEngine(p), WalkEngine(p)
    for i in range(int(8.0 / DT)):
        t = i * DT
        cmd = (0.048, 0.015) if 0.5 <= t < 4.5 else (0.0, 0.0)
        oa = a.update(*cmd, DT)
        ob = b.update(*cmd, DT, xi_fb=(0.0, 0.0))
        assert oa == ob
        assert ob.xi_shift == (0.0, 0.0)


def _run_push(k, push, p, t_push=2.0, t_end=9.0, sx=0.028):
    """押し試験。実機の ξ = 計画の ξ + e とし、e を ė = ωe で進める (理想化した LIPM)。

    計画と実機は同じ ZMP の上にいるので、ずれ e は ω で伸びる。着地で計画が付け直した分
    (xi_shift の増分) は計画が実機へ寄ったぶんなので e から引く。t_push で e に push を足し、
    xi_fb = k e を 1 周期遅れで渡す。STEP 以外では e = 0 (止まっている間のモデルは無い)。
    戻り値: (エンジン, 出力列, 各周期の |e|)
    """
    e = WalkEngine(p)
    grow = math.exp(p.omega * DT)
    err, prev, fb, pushed = [0.0, 0.0], (0.0, 0.0), (0.0, 0.0), False
    outs, errs = [], []
    for i in range(int(t_end / DT)):
        t = i * DT
        o = e.update(sx if 0.5 <= t < 5.0 else 0.0, 0.0, DT, xi_fb=fb)
        err = [err[j] * grow - (o.xi_shift[j] - prev[j]) for j in (0, 1)]
        prev = o.xi_shift
        if not pushed and t >= t_push:
            pushed = True
            err = [err[0] + push[0], err[1] + push[1]]
        if o.state != STEP:
            err = [0.0, 0.0]
        fb = (k * err[0], k * err[1])
        outs.append(o)
        errs.append(math.hypot(*err))
        if errs[-1] > 1.0:
            break
    return e, outs, errs


@pytest.mark.parametrize('ds', [0.0, 0.05])
@pytest.mark.parametrize('push', [(0.002, 0.0), (-0.002, 0.0), (0.0, 0.0015), (0.0, -0.0015),
                                  (0.0015, 0.001)])
def test_push_recovered_only_with_feedback(ds, push):
    """歩行中の押し (ξ を数 mm ずらす) を、補正ありなら受けきって止まれる。

    補正なし (純 FF) では計画が実機のずれを知らないので、ずれは 1 歩で e^{ω(Td+Ts)} 倍に
    伸び続ける (実機なら倒れる)。t_step は実機に近い 0.35 s。受けきれる大きさは、着地点の
    ずらしの上限 (step_clamp_*) を 1 歩の伸び e^{ω(Td+Ts)} で割ったくらいしかない
    (ξ で 2mm 前後。押す位相にもよる)。
    """
    p = GaitParams(t_step=0.35, ds_time=ds)
    e, outs, errs = _run_push(1.0, push, p)
    o = outs[-1]
    assert o.state == IDLE
    assert o.left_foot[1] - o.right_foot[1] == pytest.approx(p.foot_spacing, abs=1e-3)
    assert o.left_foot[0] - o.right_foot[0] == pytest.approx(0.0, abs=1e-3)
    assert max(errs) < 0.03                      # 実機の ξ は計画から 30mm 以内
    _, _, errs0 = _run_push(0.0, push, p)
    assert max(errs0) > 0.3                      # 補正なしは発散する


def test_push_relative_state_returns_to_nominal():
    """押しを受けたあと、計画の歩の状態が次の歩で押さないときの値へ戻る。

    歩の状態は、単脚支持に入った周期の支持足から見た ξ (文書 §4.5「1 歩で周期軌道に復帰」)。
    押しが見えた歩では着地点がずれる。着地で計画の ξ を付け直すので、次の歩からは
    支持足に対する計画の状態が名目のまま (実機側の 1 周期遅れの残りは次の着地点が吸収する)。
    """
    p = GaitParams(t_step=0.35, ds_time=0.05)
    # 押すのは単脚支持の終わりぎわ (位相 0.95)。それより前の押しは着地点で吸収しきって
    # 次の歩の状態に出ないので、この試験では見えない。押す時刻は押さない走りから拾う
    # (以前は t = 2.0 固定で、歩き出しのしきい値を変えた 2026-12-02 に両足支持へずれた)
    _, plain, _ = _run_push(1.0, (0.0, 0.0), p)
    t_push = next(o.t for o in plain
                  if o.t >= 1.9 and o.state == STEP and o.support != 0 and o.phase >= 0.95)

    def starts(push):
        # 各歩の単脚支持に入った周期の、支持足から見た ξ
        _, outs, _ = _run_push(1.0, push, p, t_push=t_push)
        rel, seen = [], None
        for o in outs:
            if o.state == STEP and o.support != 0 and o.step_idx != seen:
                seen = o.step_idx
                s = o.left_foot if o.support == LEFT else o.right_foot
                rel.append((o.step_idx, o.xi[0] - s[0], o.xi[1] - s[1]))
        return rel

    ref = {i: (x, y) for i, x, y in starts((0.0, 0.0))}
    got = [(i, x, y) for i, x, y in starts((0.002, 0.0015)) if i in ref]
    d = [math.hypot(x - ref[i][0], y - ref[i][1]) for i, x, y in got]
    k0 = next(i for i, v in enumerate(d) if v > 1e-6)   # 押しが見えた最初の歩
    assert d[k0] > 0.002
    assert len(d) > k0 + 5
    assert max(d[k0 + 1:]) < 1e-4                # 次の歩からは名目 (0.1mm 以内)
