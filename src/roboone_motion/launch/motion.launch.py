# -*- coding: utf-8 -*-
"""motion ノードだけを立ち上げる launch。

    ros2 launch roboone_motion motion.launch.py
    ros2 launch roboone_motion motion.launch.py dry_run:=true   # バスを開かない
    ros2 launch roboone_motion motion.launch.py walk_mode:=static   # 静歩行で起動する
    ros2 launch roboone_motion motion.launch.py \
        motion_overrides:=~/ros2_ws/src/roboone_motion/config/overrides/pure_ff.yaml
                                        # 差分 YAML を motion_config の上に重ねる

機体一式は roboone_bringup/launch/roboone.launch.py から呼ぶ。こちらは
motion だけを個別に触りたいとき用。

★このノードはサーボにトルクを入れる（allow_torque が既定 true）。起動する前に
  機体を安全な高さで支えるか、脚が何にも当たらない姿勢にしておくこと。

  ただし起動しただけでは動かない。require_home_before_arm が既定 true なので、
  /cmd_motion を 1 回受けるまで脱力のまま待つ（teleop の Options 長押しが
  home → /estop false の順に送る）。動き出すときも、実測姿勢から torque_on_time 秒
  かけて保持姿勢へ補間するので、いきなり跳ねることはない。

  機体を動かさずに通し確認だけしたいときは allow_torque:=false
  （バスは開いて読むが、トルクも位置指令も送らない）。バスも開きたくないなら
  dry_run:=true。実装中の検証はこのどちらかで走らせること
  （CLAUDE.md「実装中の検証ではトルクを入れない」）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _motion_node(context, *args, **kwargs):
    """motion_config の上に motion_overrides を重ねる (後のファイルが勝つ)。"""
    params = [LaunchConfiguration('motion_config').perform(context)]
    overrides = LaunchConfiguration('motion_overrides').perform(context).strip()
    if overrides:
        params.append(os.path.expanduser(overrides))
    params += [
        {'dry_run': LaunchConfiguration('dry_run')},
        {'allow_torque': LaunchConfiguration('allow_torque')},
        {'walk_mode': LaunchConfiguration('walk_mode')},
    ]
    return [Node(package='roboone_motion', executable='motion_node', name='motion',
                 output='screen', parameters=params)]


def generate_launch_description():
    share = get_package_share_directory('roboone_motion')

    return LaunchDescription([
        # ★引数名に "config" を使わないこと。roboone_bringup から teleop と一緒に
        #   include されると、launch の設定値は兄弟の include にも漏れる。teleop 側も
        #   "config" を宣言しているので、同じ名前だと **teleop の yaml が motion に
        #   渡る**（2026-08-29 実機で motion が起動に失敗）。
        DeclareLaunchArgument(
            'motion_config',
            default_value=os.path.join(share, 'config', 'motion_node.yaml'),
            description='motion ノードのパラメータ YAML'),
        # 名前を "overrides" にしないこと (teleop の引数と兄弟で漏れる。上の注記と同じ理由)
        DeclareLaunchArgument(
            'motion_overrides', default_value='',
            description='motion の差分 YAML。motion_config の上に重ねる (省略可)'),
        DeclareLaunchArgument(
            'dry_run', default_value='false',
            description='true でシリアルバスを開かない（config と IK の通し確認用）'),
        DeclareLaunchArgument(
            'allow_torque', default_value='true',
            description='★サーボにトルクを入れる。false で「読むだけ」の通し確認になる'),
        # 起動時にしか読まない（実行中に切り替えない）。static は
        # roboone_walk_ref/config/static_gait.yaml の計画で歩く。
        DeclareLaunchArgument(
            'walk_mode', default_value='dynamic', choices=['dynamic', 'static'],
            description='歩行の計画器。dynamic = 動歩行 (gait.yaml) / static = 静歩行 '
                        '(static_gait.yaml)'),

        # 引数の確定後に組む (motion_overrides の有無で parameters が変わる)
        OpaqueFunction(function=_motion_node),
    ])
