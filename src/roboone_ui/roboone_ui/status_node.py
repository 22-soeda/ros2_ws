# -*- coding: utf-8 -*-
"""ui_status ノード — 機体の状態を /ui/* (OLED / RGB LED / ブザー) へ変換して出す。

    /motion/state   (String, latched)  RELAX / ARMING / HOLD / WALK / MOTION:<技> / STAY
    /autonomy       (Bool,   latched)  自律に入っているか (teleop が出す)
    /behavior/state (String)           "<状態> <理由>"。変化したときだけ来る
        ↓
    /ui/oled/text, /ui/led/pattern, /ui/buzzer  → ui ノード

以前は teleop が自分の内部状態から出していたが外した (roboone_teleop の README §7)。
teleop の 20Hz 安全ループに表示の都合を混ぜないため、表示はここで持つ。
teleop の「武装したつもり」ではなく motion が実際に入っている状態を出すので、
表示と機体がずれない (allow_torque:=false でも motion の状態はそのまま出る)。

  * 状態が変わったときだけ送る。タイマーは持たない (購読の変化が起点)。
  * 音は「操作者が見ていなくても気付くべき変化」だけ: 脱力に落ちた・武装した・
    自律に入った。起動直後と、motion が上がってきた最初の状態では鳴らさない。
  * /estop は見ない。/estop true は motion の RELAX として /motion/state に出る。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from roboone_interfaces.msg import OledText
from std_msgs.msg import Bool, String

#: ui ノード・motion・teleop と同じ latched QoS。
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 表示キーごとの LED / ブザーのプリセット名 (ui_node.py の LED_PATTERNS / BUZZER_PATTERNS)。
LED_OF = {
    'nomotion': 'dark',
    'relax': 'estop',
    'arming': 'warn',
    'manual': 'ready',
    'auto': 'auto',
}
#: そのキーに「入ったとき」だけ鳴らす。ここに無いキーへの変化では鳴らさない。
BEEP_ON_ENTER = {
    'relax': 'error',
    'manual': 'beep',
    'auto': 'ack',
}

GRAY = (120, 120, 120)
RED = (255, 60, 60)
AMBER = (255, 180, 0)
GREEN = (0, 255, 0)
BLUE = (60, 140, 255)


def status(motion, autonomy, behavior):
    """今の状態を (キー, OLED 1 行目, OLED 2 行目, 文字色) で返す。

    OLED は 1 行 12 文字 (8x8 フォント)。はみ出しは ui 側がクリップする。ASCII のみ。

    motion   … /motion/state の文字列。未受信なら None
    autonomy … /autonomy
    behavior … /behavior/state の文字列。未受信なら None
    """
    if motion is None:
        return ('nomotion', 'NO MOTION', 'waiting', GRAY)
    words = motion.split()
    name, _, sub = words[0].partition(':') if words else ('', '', '')
    if name == 'RELAX':
        return ('relax', 'RELAX', 'OPTIONS=home', RED)
    if name == 'ARMING':
        return ('arming', 'ARMING', '', AMBER)
    if autonomy:
        # 自律に入っても behavior が上がっていなければ /cmd_walk は来ず、
        # 機体は止まったまま。「入ったのに動かない」をここで見分ける。
        b = behavior.split()[0] if behavior and behavior.split() else 'no behavior'
        return ('auto', 'AUTO ' + name, b, BLUE)
    if sub:
        line2 = sub                     # MOTION:<技名>
    elif 'march' in words:
        line2 = 'march'
    elif 'walk=static' in words:
        line2 = 'static'
    else:
        line2 = ''
    return ('manual', name, line2, GREEN)


class UiStatusNode(Node):

    def __init__(self):
        super().__init__('ui_status')
        self._motion = None
        self._auto = False
        self._behavior = None
        self._shown = None

        self._pub_oled = self.create_publisher(OledText, '/ui/oled/text', LATCHED)
        self._pub_led = self.create_publisher(String, '/ui/led/pattern', LATCHED)
        self._pub_buzzer = self.create_publisher(String, '/ui/buzzer', LATCHED)

        self.create_subscription(String, '/motion/state', self._on_motion, LATCHED)
        self.create_subscription(Bool, '/autonomy', self._on_autonomy, LATCHED)
        self.create_subscription(String, '/behavior/state', self._on_behavior, 10)

        self._update()
        self.get_logger().info('ui_status 開始')

    def _on_motion(self, msg):
        self._motion = msg.data
        self._update()

    def _on_autonomy(self, msg):
        self._auto = msg.data
        self._update()

    def _on_behavior(self, msg):
        self._behavior = msg.data
        self._update()

    def _update(self):
        st = status(self._motion, self._auto, self._behavior)
        if st == self._shown:
            return
        key, line1, line2, color = st
        prev = self._shown[0] if self._shown else None
        self._shown = st

        msg = OledText()
        msg.line1, msg.line2 = line1, line2
        msg.r, msg.g, msg.b = color
        self._pub_oled.publish(msg)
        if key != prev:
            self._pub_led.publish(String(data=LED_OF[key]))
            # motion が上がってきた最初の RELAX で「脱力に落ちた」を鳴らさない
            if prev not in (None, 'nomotion') and key in BEEP_ON_ENTER:
                self._pub_buzzer.publish(String(data=BEEP_ON_ENTER[key]))
        self.get_logger().info(f'{line1} / {line2}')


def main(args=None):
    rclpy.init(args=args)
    node = UiStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
