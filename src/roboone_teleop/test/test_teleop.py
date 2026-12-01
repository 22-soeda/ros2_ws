# -*- coding: utf-8 -*-
"""teleop ノードの結線テスト。コントローラ無しで安全側の挙動を確かめる。

実機が無くても壊れたことに気付けるようにしておく。特にデッドマンと
ウォッチドッグは、壊れても手元では「動かないだけ」に見えてしまい、
気付くのが実機で歩かせたときになるので自動で見張る。
"""

import threading
import time

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from roboone_teleop.bindings import apply_deadzone, Binding, parse_motion_bindings
from roboone_teleop.teleop_node import LATCHED, TeleopNode
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

# テスト用のパラメータ。本番 config と同じキーだが、待ち時間を詰めてある。
PARAMS = {
    'rate_hz': 50.0, 'joy_timeout': 0.3, 'deadzone': 0.1,
    'axes.walk_x': 1, 'axes.walk_y': 0,
    'invert.walk_x': True, 'invert.walk_y': True,
    'scale.x': 0.1, 'scale.y': 0.1,          # 表の上限 [m/歩] (範囲外は起動時に拒否)
    'accel.x': 5.0, 'accel.y': 5.0,          # 同上。1 周期 (20ms) で 0.1 進む
    'buttons.deadman': 'b10', 'buttons.relax': 'b9',
    'buttons.home': 'b6', 'buttons.autonomy': 'b11',
    'buttons.hold': 'b7', 'buttons.march': 'a5-',
    'home_hold': 0.3, 'home_motion': 'home', 'home_torque_delay': 0.1,
    'hold_hold': 0.3, 'hold_motion': 'hold',
    'autonomy_hold': 0.3, 'autonomy.stop_on_joy_loss': True,
    'motion_bindings': ['b1:punch_r', 'b3:getup_front'],
    'motion_interrupts': ['getup_front'],
    'motion_requires_deadman': True,
    'motion_cooldown': 0.05,
}

DEADMAN, RELAX, HOME, AUTO, HOLD = 10, 9, 6, 11, 7
PUNCH_R, GETUP_F = 1, 3
MARCH_AXIS = 5           # R2。引くと負へ振れる

N_AXES = 6
N_BUTTONS = 21          # DualSense をひととおり覆う数


def _overrides():
    return [Parameter(k, value=v) for k, v in PARAMS.items()]


class Harness(Node):
    """Joy を撃ち込んで、出てきた指令を溜める側。"""

    def __init__(self):
        super().__init__('teleop_test_harness')
        self.walk = []
        self.estop = []
        self.motion = []
        self.auto = []
        self._joy = self.create_publisher(Joy, '/joy', 10)
        self.create_subscription(Twist, '/cmd_walk', lambda m: self.walk.append(m), 10)
        self.create_subscription(Bool, '/estop', lambda m: self.estop.append(m.data), LATCHED)
        self.create_subscription(String, '/cmd_motion', lambda m: self.motion.append(m.data), 10)
        self.create_subscription(Bool, '/autonomy', lambda m: self.auto.append(m.data), LATCHED)

    def send(self, axes=None, buttons=None):
        msg = Joy()
        msg.axes = list(axes or [0.0] * N_AXES)
        msg.buttons = list(buttons or [0] * N_BUTTONS)
        self._joy.publish(msg)


@pytest.fixture
def rig():
    rclpy.init()
    teleop = TeleopNode(parameter_overrides=_overrides())
    harness = Harness()
    ex = SingleThreadedExecutor()
    ex.add_node(teleop)
    ex.add_node(harness)
    stop = threading.Event()
    t = threading.Thread(target=lambda: _spin(ex, stop), daemon=True)
    t.start()
    time.sleep(0.3)                      # 接続確立を待つ
    try:
        yield harness, teleop
    finally:
        stop.set()
        t.join(timeout=2.0)
        harness.destroy_node()
        teleop.destroy_node()
        rclpy.shutdown()


def _spin(ex, stop):
    while not stop.is_set():
        ex.spin_once(timeout_sec=0.02)


def _btn(*ix):
    b = [0] * N_BUTTONS
    for i in ix:
        b[i] = 1
    return b


def _pump(harness, axes=None, buttons=None, seconds=0.4, hz=50.0):
    """/joy を撃ち続ける。実機の autorepeat_rate に相当。"""
    end = time.time() + seconds
    while time.time() < end:
        harness.send(axes, buttons)
        time.sleep(1.0 / hz)


# ---------------------------------------------------------------- bindings
def test_binding_button():
    b = Binding('b5')
    assert b.pressed([], [0, 0, 0, 0, 0, 1])
    assert not b.pressed([], [0, 0, 0, 0, 0, 0])
    assert not b.pressed([], [0, 0])           # 短い Joy でも落ちない


def test_binding_axis_sign():
    up = Binding('a7-')
    assert up.pressed([0] * 7 + [-1.0], [])
    assert not up.pressed([0] * 7 + [1.0], [])


def test_binding_rejects_garbage():
    for bad in ('', 'x1', 'a7', 'b-1'):
        with pytest.raises(ValueError):
            Binding(bad)


def test_motion_bindings_parse():
    assert parse_motion_bindings(['b0:home'])[0][1] == 'home'
    with pytest.raises(ValueError):
        parse_motion_bindings(['b0'])


def test_deadzone_is_continuous():
    assert apply_deadzone(0.09, 0.1) == 0.0
    assert apply_deadzone(0.11, 0.1) == pytest.approx(0.0111, abs=1e-3)   # 段差が無い
    assert apply_deadzone(-1.0, 0.1) == pytest.approx(-1.0)


# ------------------------------------------------------------------ ノード
def test_publishes_zero_without_joy(rig):
    """/joy が一度も来ていなくても、ゼロ指令は出続ける。"""
    harness, _ = rig
    time.sleep(0.4)
    assert len(harness.walk) >= 3
    assert all(m.linear.x == 0.0 for m in harness.walk)


def test_deadman_gates_walk(rig):
    """デッドマンを押していない間はスティックを倒しても値が乗らない。"""
    harness, teleop = rig
    axes = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0]      # 左スティック 前倒し
    _pump(harness, axes, None, seconds=0.4)     # デッドマン無し
    assert all(m.linear.x == 0.0 for m in harness.walk)

    harness.walk.clear()
    buttons = [0] * N_BUTTONS
    buttons[DEADMAN] = 1
    _pump(harness, axes, buttons, seconds=0.4)
    assert max(m.linear.x for m in harness.walk) > 0.0
    assert not teleop._estop


def _march_axes(pulled=True):
    a = [0.0] * N_AXES
    a[MARCH_AXIS] = -1.0 if pulled else 0.0
    return a


def test_march_only_while_held_and_needs_no_deadman(rig):
    """足踏みは R2 を押している間だけ。方向が要らないのでデッドマンは見ない。"""
    harness, teleop = rig
    _pump(harness, None, None, seconds=0.3)                  # 何も押さない (再武装)
    assert all(m.linear.z == 0.0 for m in harness.walk)

    harness.walk.clear()
    _pump(harness, _march_axes(), None, seconds=0.4)         # R2 だけ。R1 は押さない
    assert harness.walk[-1].linear.z == 1.0
    assert all(m.linear.x == 0.0 and m.linear.y == 0.0 for m in harness.walk)

    harness.walk.clear()
    _pump(harness, _march_axes(False), None, seconds=0.3)    # 離す
    assert harness.walk[-1].linear.z == 0.0


def test_march_is_blocked_while_relaxed(rig):
    """脱力中は足踏みも通さない (歩行指令と同じ条件)。"""
    harness, teleop = rig
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    assert teleop._estop
    harness.walk.clear()
    _pump(harness, _march_axes(), None, seconds=0.4)
    assert all(m.linear.z == 0.0 for m in harness.walk)


def test_march_stops_on_joy_loss(rig):
    """R2 を引いたまま電波が切れたら、足踏みも止める (脱力をラッチ)。"""
    harness, teleop = rig
    _pump(harness, None, None, seconds=0.3)
    _pump(harness, _march_axes(), None, seconds=0.3)
    assert harness.walk[-1].linear.z == 1.0
    time.sleep(0.6)                                          # joy_timeout 0.3s を超える
    assert teleop._estop
    assert harness.walk[-1].linear.z == 0.0


def test_deadman_held_at_startup_is_ignored(rig):
    """起動時からデッドマンを押しっぱなしなら、一度離すまで動かさない。"""
    harness, _ = rig
    axes = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0]
    buttons = [0] * N_BUTTONS
    buttons[DEADMAN] = 1
    _pump(harness, axes, buttons, seconds=0.5)  # 最初から押しっぱなし
    assert all(m.linear.x == 0.0 for m in harness.walk)


def test_relax_latches_and_home_needs_long_press(rig):
    harness, teleop = rig
    _pump(harness, seconds=0.2)                 # まず再武装させる

    buttons = [0] * N_BUTTONS
    buttons[RELAX] = 1                          # L1 脱力
    _pump(harness, None, buttons, seconds=0.2)
    assert teleop._estop
    assert harness.estop[-1] is True

    # ホームを短く押しても入らない
    buttons = [0] * N_BUTTONS
    buttons[HOME] = 1
    _pump(harness, None, buttons, seconds=0.15)
    assert teleop._estop

    # 長押しで入る
    _pump(harness, None, buttons, seconds=0.5)
    assert not teleop._estop
    assert harness.estop[-1] is False


def test_home_sends_pose_before_torque_on(rig):
    """ホームポジションは「目標角 → 少し置いてトルクオン」の順。

    逆順だと、サーボに残っている古い目標角へ飛んでからホームへ動く。
    """
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(RELAX), seconds=0.2)      # 脱力しておく
    assert teleop._estop
    harness.motion.clear()
    n_estop = len(harness.estop)

    # 長押し成立の直後は、技だけ出ていてトルクはまだ入っていない
    _pump(harness, None, _btn(HOME), seconds=0.35, hz=200.0)
    assert harness.motion == ['home'], harness.motion
    assert teleop._estop, 'ホーム姿勢より先にトルクが入った'
    assert len(harness.estop) == n_estop

    _pump(harness, None, _btn(HOME), seconds=0.2)
    assert not teleop._estop
    assert harness.estop[-1] is False


def test_watchdog_trips_on_joy_loss(rig):
    """/joy が途切れたら非常停止をラッチする。無線での本命。"""
    harness, teleop = rig
    _pump(harness, seconds=0.3)
    assert not teleop._estop
    time.sleep(0.6)                             # joy_timeout=0.3 を超えて黙る
    assert teleop._estop
    assert harness.estop[-1] is True


def test_motion_requires_deadman(rig):
    harness, _ = rig
    _pump(harness, seconds=0.2)

    buttons = [0] * N_BUTTONS
    buttons[PUNCH_R] = 1                        # ○ だけ
    _pump(harness, None, buttons, seconds=0.2)
    assert harness.motion == []

    _pump(harness, seconds=0.1)                 # 一度離す
    buttons[DEADMAN] = 1                        # ○ + R1
    _pump(harness, None, buttons, seconds=0.2)
    assert harness.motion == ['punch_r']        # 立ち上がり 1 回だけ


def test_translation_does_not_rotate(rig):
    """左スティックだけを斜めに倒しても angular.z は 0 のまま。"""
    harness, _ = rig
    _pump(harness, seconds=0.2)                 # 再武装
    harness.walk.clear()
    buttons = [0] * N_BUTTONS
    buttons[DEADMAN] = 1
    axes = [-1.0, -1.0, 0.0, 0.0, 0.0, 0.0]     # 左スティックを斜め前左へ
    _pump(harness, axes, buttons, seconds=0.4)
    moved = [m for m in harness.walk if m.linear.x != 0.0]
    assert moved, '斜め入力で前後成分が出ていない'
    assert all(m.linear.y > 0.0 for m in moved), '左倒しで +y が出ていない'
    assert all(m.angular.z == 0.0 for m in harness.walk), '並行移動で旋回が混ざった'


# ---------------------------------------------------------------- 自律動作
def _enter_auto(harness, teleop):
    _pump(harness, seconds=0.2)                     # 再武装
    _pump(harness, None, _btn(AUTO), seconds=0.5)   # 長押し
    assert teleop._auto, '自律動作に入れていない'
    _pump(harness, seconds=0.1)                     # ボタンを離す


def test_autonomy_needs_long_press(rig):
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(AUTO), seconds=0.15)  # 短押し
    assert not teleop._auto
    _pump(harness, None, _btn(AUTO), seconds=0.4)   # 続けて長押し
    assert teleop._auto
    assert harness.auto[-1] is True


def test_autonomy_stops_publishing_cmd_walk(rig):
    """自律動作中は /cmd_walk を出さない。behavior と奪い合わないため。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    assert harness.walk[-1].linear.x == 0.0, '自律に入る前にゼロを置いていない'

    harness.walk.clear()
    axes = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0]
    _pump(harness, axes, _btn(DEADMAN), seconds=0.5)   # スティックもデッドマンも効かない
    assert harness.walk == [], f'自律動作中に /cmd_walk が出ている: {len(harness.walk)}件'


def test_autonomy_ignores_punch(rig):
    """パンチは割り込みではないので、自律動作中は送らない。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    harness.motion.clear()
    _pump(harness, None, _btn(DEADMAN, PUNCH_R), seconds=0.3)
    assert harness.motion == []
    assert teleop._auto, 'パンチで自律動作が止まった'


def test_relax_interrupts_autonomy(rig):
    harness, teleop = rig
    _enter_auto(harness, teleop)
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    assert not teleop._auto
    assert harness.auto[-1] is False
    assert teleop._estop


def test_getup_interrupts_autonomy_without_deadman(rig):
    """起き上がりは割り込み技。デッドマン無しで通り、自律動作を止める。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    harness.motion.clear()
    _pump(harness, None, _btn(GETUP_F), seconds=0.3)   # R1 は押さない
    assert harness.motion == ['getup_front']
    assert not teleop._auto
    assert harness.auto[-1] is False


def test_home_interrupts_autonomy(rig):
    harness, teleop = rig
    _enter_auto(harness, teleop)
    harness.motion.clear()
    _pump(harness, None, _btn(HOME), seconds=0.6)
    assert not teleop._auto
    assert harness.motion == ['home']


def test_autonomy_stops_on_joy_loss(rig):
    """電波が切れたら自律動作も止めて脱力する (stop_on_joy_loss=true)。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    time.sleep(0.6)                                    # joy_timeout=0.3 を超えて黙る
    assert not teleop._auto
    assert harness.auto[-1] is False
    assert teleop._estop


def test_autonomy_refused_while_relaxed(rig):
    """脱力中は自律動作に入らない。先にホームポジションでトルクを入れる。"""
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    assert teleop._estop
    _pump(harness, None, _btn(AUTO), seconds=0.5)
    assert not teleop._auto


def test_walk_resumes_after_interrupt_only_after_rearm(rig):
    """自律から戻っても、デッドマンを一度離すまで歩かない。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    axes = [0.0, -1.0, 0.0, 0.0, 0.0, 0.0]
    # デッドマンを押したまま割り込む → 戻っても動かない
    _pump(harness, axes, _btn(DEADMAN, GETUP_F), seconds=0.4)
    assert not teleop._auto
    harness.walk.clear()
    _pump(harness, axes, _btn(DEADMAN), seconds=0.4)
    assert all(m.linear.x == 0.0 for m in harness.walk), '再武装せずに歩き出した'
    _pump(harness, seconds=0.15)                       # 一度離す
    harness.walk.clear()
    _pump(harness, axes, _btn(DEADMAN), seconds=0.5)
    assert max(m.linear.x for m in harness.walk) > 0.0


def test_home_does_not_repeat_while_held(rig):
    """ホームを押しっぱなしにしても home は 1 回だけ。

    2026-08-28 実機で、押し続けると home_hold ごとに再送されるのを確認して修正。
    """
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    harness.motion.clear()
    _pump(harness, None, _btn(HOME), seconds=1.5)      # home_hold=0.3 の 5 倍押し続ける
    assert harness.motion == ['home'], f'押しっぱなしで連射された: {harness.motion}'
    assert not teleop._estop

    _pump(harness, seconds=0.2)                        # 一度離すと再び効く
    _pump(harness, None, _btn(HOME), seconds=0.5)
    assert harness.motion == ['home', 'home']


def test_autonomy_does_not_repeat_while_held(rig):
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(AUTO), seconds=1.5)      # autonomy_hold=0.3 を超えて保持
    assert teleop._auto
    n = len([v for v in harness.auto if v is True])
    assert n == 1, f'/autonomy true が {n} 回出ている'


def test_autonomy_button_toggles_off_on_press(rig):
    """自律中に自律ボタンを押すと、押した瞬間に手動へ戻る。トルクは入ったまま。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    harness.walk.clear()
    _pump(harness, None, _btn(AUTO), seconds=0.06)     # autonomy_hold=0.3 より短い
    assert not teleop._auto, '短押しで自律が止まらない'
    assert harness.auto[-1] is False
    assert not teleop._estop, '自律ボタンで脱力した'
    _pump(harness, seconds=0.2)
    assert harness.walk, '手動に戻っても /cmd_walk が出ていない'
    assert all(m.linear.x == 0.0 for m in harness.walk)


def test_autonomy_toggle_off_does_not_reenter_while_held(rig):
    """切ったあと押しっぱなしでも入り直さない。離して長押しすると入る。"""
    harness, teleop = rig
    _enter_auto(harness, teleop)
    _pump(harness, None, _btn(AUTO), seconds=1.0)      # autonomy_hold=0.3 を超えて保持
    assert not teleop._auto, '押しっぱなしで入り直した'
    _pump(harness, seconds=0.1)                        # 一度離す
    _pump(harness, None, _btn(AUTO), seconds=0.5)
    assert teleop._auto
    assert harness.auto[-3:] == [True, False, True]


# ---------------------------------------------------------------- 起動時の検査
def test_out_of_range_config_is_rejected_at_startup():
    """YAML の値が表の範囲外なら起動時に止まる (黙って別の値で動かない)。"""
    rclpy.init()
    try:
        bad = _overrides() + [Parameter('scale.x', value=2.0)]
        with pytest.raises(ValueError, match='scale.x'):
            TeleopNode(parameter_overrides=bad)
    finally:
        rclpy.shutdown()


# ---------------------------------------------------------- その場保持で武装
def test_hold_arms_in_place_from_relax(rig):
    """その場保持: 脱力中に L3 長押しで "hold" → 少し置いて /estop false。ホームと同じ 2 段。"""
    harness, teleop = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    assert teleop._estop
    harness.motion.clear()
    n_estop = len(harness.estop)

    _pump(harness, None, _btn(HOLD), seconds=0.35, hz=200.0)
    assert harness.motion == ['hold'], harness.motion
    assert teleop._estop, 'hold より先にトルクが入った'
    assert len(harness.estop) == n_estop

    _pump(harness, None, _btn(HOLD), seconds=0.2)
    assert not teleop._estop
    assert harness.estop[-1] is False


def test_hold_does_not_repeat_while_held(rig):
    harness, _ = rig
    _pump(harness, seconds=0.2)
    _pump(harness, None, _btn(RELAX), seconds=0.2)
    harness.motion.clear()
    _pump(harness, None, _btn(HOLD), seconds=1.0)
    assert harness.motion == ['hold'], harness.motion


def test_hold_interrupts_autonomy(rig):
    harness, teleop = rig
    _enter_auto(harness, teleop)
    harness.motion.clear()
    _pump(harness, None, _btn(HOLD), seconds=0.5)
    assert not teleop._auto
    assert harness.auto[-1] is False
    assert harness.motion == ['hold']
