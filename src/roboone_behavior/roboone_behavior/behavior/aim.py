# -*- coding: utf-8 -*-
"""腰のヨーで技の向きを相手へ合わせる（狙い）。2026-09-26。

ID7 は腰から上を丸ごと回すヨー軸で、両腕もカメラも乗っている。パンチは肩から
前へ突き出すので、拳の通る線は腰の軸から肩の横ずれ s だけ横にある。相手が
機体座標 (x 前, y 左) にいるとき、当てる瞬間の腰の角度 ψ（左回りが正）を

    右パンチ: ψ_R = β + asin(s/ρ)        左パンチ: ψ_L = β − asin(s/ρ)
    β = atan2(y, x)、ρ = hypot(x, y)

に取れば、拳の線が相手を通る。導出: 腰を ψ 回すと右肩は (s sinψ, −s cosψ)、
拳の向きは (cosψ, sinψ)。相手がこの線に乗る条件 x sinψ − y cosψ = s を解く
（左肩は s の符号が逆）。

**腕の選び方は「|ψ| の小さい方」で、それは相手のいる側の腕になる。** s = 0.10 m・
ρ = 0.30 m なら asin(s/ρ) ≒ 20 deg で、

    相手が左 +10 deg … 右なら ψ = +30、左なら ψ = −10 → 左で突く
    相手が正面        … 右 +20 / 左 −20。どちらでも同じなので交互に出す

競技規則は攻撃を正面から ±45 deg に収めることを求める。ψ がそのまま「どちらを
向いて突いたか」なので、|ψ| がそれ（から余裕を引いた値）を超えるなら撃たない。
行動層が歩いて向きを変えるのを待つ。

ρ が s 以下（相手が両肩の間にいる。近すぎる）のときは拳の線がどこにも届かないので、
asin の引数を 1 で打ち切る（ψ = β ± 90 deg になり、上の門で撃たない側に落ちる）。

ROS に依存しない。
"""

import math

RIGHT = 'right'
LEFT = 'left'


def aim_angles(x, y, shoulder):
    """(ψ_R, ψ_L) [rad]。上の式そのまま。"""
    rho = math.hypot(x, y)
    beta = math.atan2(y, x)
    k = math.asin(min(1.0, shoulder / rho)) if rho > 1e-9 else 0.5 * math.pi
    return beta + k, beta - k


def choose_arm(x, y, shoulder, alternate_band, prefer=RIGHT):
    """どちらの腕で突くかと、そのときの ψ [rad] を返す。

    相手の方位 |β| が alternate_band より小さい（ほぼ正面）なら、どちらで突いても
    |ψ| は同じなので prefer の腕にする（呼ぶ側が交互に回す）。それ以外は |ψ| の
    小さい方 = 相手のいる側の腕。
    """
    psi_r, psi_l = aim_angles(x, y, shoulder)
    if abs(math.atan2(y, x)) < alternate_band:
        return (prefer, psi_r if prefer == RIGHT else psi_l)
    if abs(psi_l) < abs(psi_r):
        return LEFT, psi_l
    return RIGHT, psi_r


def best_aim(x, y, shoulder):
    """|ψ| の小さい方の |ψ| [rad]。「今撃てるか」の判定に使う。"""
    psi_r, psi_l = aim_angles(x, y, shoulder)
    return min(abs(psi_r), abs(psi_l))
