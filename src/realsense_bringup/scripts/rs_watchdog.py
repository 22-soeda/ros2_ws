#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rs_watchdog — RealSense のノードを子プロセスで回し、IMU が途絶えたら上げ直す。

    rs_watchdog [--imu-topic /camera/imu] [--stale 2.0] [--startup 30] \\
        [--ros-args ...(このプロセス自身の)] -- <子のコマンド...>

`--` から後ろがそのまま子のコマンドになる。ふつうは realsense.launch.py が
realsense2_camera_node のコマンドを組み立てて渡すので、手で叩くことはない。

なぜ要るか（2026-09-26 の調査。詳細は README の「倒れると IMU が戻らない」）:
  倒れた衝撃で RealSense の USB リンクが一瞬切れると、カーネルがデバイスを
  リセットして付け直す（dmesg に `reset SuperSpeed USB device number N`）。
  デバイス番号は変わらないので librealsense からは抜けたように見えず、
  realsense-ros の再接続も走らない。ところがリセットで IMU の HID インタフェースは
  hid-sensor-hub に取られており、ノードは何も言わずに /camera/imu を出さなくなる。
  ノードを落として initial_reset 付きで上げ直すと戻る（その間は depth も止まる）。

上げ直す条件:
  * IMU を一度受けたあと --stale 秒来ない
  * 起動（上げ直し）から --startup 秒たっても 1 本も来ない
  * 子が自分で落ちた（--respawn 秒おいて上げ直す）

上げ直すときは子のコマンドの後ろに `--ros-args -p initial_reset:=true` を足す。
リセット無しの再接続では IMU が戻らないため（09-24 03:12 に realsense-ros 自身の
再接続で「Node Is Up!」まで出たのに IMU は 1 本も来なかった）。
"""

import argparse
import shutil
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu

# 子を止めるときに SIGINT から SIGKILL までに待つ長さ [s]。
# launch はこのプロセスへ SIGINT の 5 s 後に SIGTERM、その 5 s 後に SIGKILL を送るので、
# その前に子を片付け終える長さにしてある。SIGKILL で落とすと IMU (HID) を握ったまま
# になるが、次の起動の initial_reset で掴み直せる（README「IMU が何も言わずに止まる」）。
_STOP_GRACE = 4.0
# 子を落としてから上げ直すまでの間 [s]。USB がカーネル側で落ち着くのを待つ。
_SETTLE = 1.0
# 上げ直しで子へ足す引数
_RESET_ARGS = ['--ros-args', '-p', 'initial_reset:=true']


class Watch:
    """いつ上げ直すかの判断だけを持つ。時刻は引数でもらい、プロセスも ROS も触らない。"""

    def __init__(self, stale, startup):
        self.stale = stale
        self.startup = startup
        self.started_at = 0.0
        self.last_rx = None

    def started(self, now):
        self.started_at = now
        self.last_rx = None

    def received(self, now):
        """IMU を 1 本受けた。上げてから最初の 1 本なら True。"""
        first = self.last_rx is None
        self.last_rx = now
        return first

    def reason(self, now):
        """上げ直すべきならその理由、そうでなければ None。"""
        if self.last_rx is not None:
            gap = now - self.last_rx
            return 'IMU が %.1f s 途絶えた' % gap if gap > self.stale else None
        wait = now - self.started_at
        if wait > self.startup:
            return '起動から %.0f s たっても IMU が 1 本も来ない' % wait
        return None


class Supervisor:
    """子プロセスの起動・停止と、Watch の判断に従った上げ直し。"""

    def __init__(self, node, cmd, watch, respawn, stopping):
        self.node = node
        self.log = node.get_logger()
        self.cmd = cmd
        self.watch = watch
        self.respawn = respawn
        self.stopping = stopping     # 呼ぶと True/False を返す（シグナルを受けたか）
        self.child = None
        self.restarts = 0
        self.no_imu_streak = 0       # 上げ直しても IMU が戻らなかった回数（続けて）
        # 見張りが SIGKILL で消えても子が残らないように、親が死んだら子に SIGTERM を送らせる。
        # 子が残るとカメラを掴んだままになり、次の launch で開けない。
        self.pdeath = (['setpriv', '--pdeathsig', 'TERM', '--']
                       if shutil.which('setpriv') else [])

    def spawn(self, reset):
        cmd = self.pdeath + self.cmd + (_RESET_ARGS if reset else [])
        self.child = subprocess.Popen(cmd)
        self.watch.started(time.monotonic())
        self.log.info('RealSense を起動した (pid %d%s)' % (
            self.child.pid, '、initial_reset あり' if reset else ''))

    def on_imu(self, _msg):
        now = time.monotonic()
        if self.watch.received(now):
            self.no_imu_streak = 0
            self.log.info('IMU を受け始めた (起動から %.1f s)' % (now - self.watch.started_at))

    def stop_child(self):
        c = self.child
        if c is None or c.poll() is not None:
            return
        c.send_signal(signal.SIGINT)
        try:
            c.wait(timeout=_STOP_GRACE)
        except subprocess.TimeoutExpired:
            self.log.warn('SIGINT から %.0f s で落ちないので SIGKILL する' % _STOP_GRACE)
            c.kill()
            c.wait()

    def _sleep(self, sec):
        """止める指示が来たら途中で抜ける。"""
        end = time.monotonic() + sec
        while time.monotonic() < end and not self.stopping():
            time.sleep(0.05)

    def tick(self):
        if self.child.poll() is not None:
            self.restarts += 1
            self.log.error('RealSense のノードが落ちた (終了コード %d)。%.0f s 後に上げ直す (%d 回目)' % (
                self.child.returncode, self.respawn, self.restarts))
            self._sleep(self.respawn)
            if not self.stopping():
                self.spawn(reset=True)
            return
        why = self.watch.reason(time.monotonic())
        if why is None:
            return
        if self.watch.last_rx is None:
            self.no_imu_streak += 1
        self.restarts += 1
        self.log.warn(
            '%s。RealSense を落として上げ直す (%d 回目)。IMU が戻るまで 10〜15 s、'
            'その間は depth も止まる' % (why, self.restarts))
        if self.no_imu_streak >= 2:
            self.log.warn(
                '上げ直しても %d 回続けて IMU が戻らない。USB が抜けていないか '
                '(lsusb | grep 8086) と dmesg を見ること' % self.no_imu_streak)
        self.stop_child()
        self._sleep(_SETTLE)
        if not self.stopping():
            self.spawn(reset=True)


def _split_argv(argv):
    if '--' not in argv:
        return argv, []
    i = argv.index('--')
    return argv[:i], argv[i + 1:]


def main(argv=None):
    own, child_cmd = _split_argv(sys.argv[1:] if argv is None else argv)
    p = argparse.ArgumentParser(
        prog='rs_watchdog', description='RealSense のノードを回し、IMU が途絶えたら上げ直す')
    p.add_argument('--imu-topic', default='/camera/imu')
    p.add_argument('--stale', type=float, default=2.0,
                   help='IMU がこれだけ来なければ上げ直す [s]')
    p.add_argument('--startup', type=float, default=30.0,
                   help='起動からこれだけ待って 1 本も来なければ上げ直す [s]')
    p.add_argument('--respawn', type=float, default=2.0,
                   help='子が自分で落ちたとき、上げ直すまで待つ [s]')
    a = p.parse_args(remove_ros_args(['rs_watchdog'] + own)[1:])
    if not child_cmd:
        p.error('`--` の後ろに子のコマンドが要る')

    # シグナルは自分で受ける。rclpy の既定のハンドラだと context が先に畳まれ、
    # 子を片付ける前に spin が例外で抜けてしまう。
    stop = {'flag': False}

    def on_signal(_signum, _frame):
        stop['flag'] = True

    rclpy.init(args=['rs_watchdog'] + own, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    node = rclpy.create_node('camera_watchdog')
    sup = Supervisor(node, child_cmd, Watch(a.stale, a.startup), a.respawn,
                     lambda: stop['flag'])
    # 中身は見ないので raw で受ける（200 Hz を Python で復号するのは無駄）
    node.create_subscription(Imu, a.imu_topic, sup.on_imu, qos_profile_sensor_data, raw=True)
    node.get_logger().info(
        '%s を見張る: %.1f s 途絶えたら / 起動から %.0f s 来なければ RealSense を上げ直す' % (
            a.imu_topic, a.stale, a.startup))
    try:
        sup.spawn(reset=False)       # 初回は launch の initial_reset のまま
        while not stop['flag']:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not stop['flag']:
                sup.tick()
    finally:
        sup.stop_child()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
