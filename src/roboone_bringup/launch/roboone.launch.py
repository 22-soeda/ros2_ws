# -*- coding: utf-8 -*-
"""機体をひとまとめに立ち上げる launch。

    ros2 launch roboone_bringup roboone.launch.py

各パッケージの launch はそのまま残してある。このファイルが持つのは「どれを、
どの順で、どの引数で上げるか」だけ。個別に触りたいときは元の launch を直接叩く。

引数:

    ui:=true|false        ui ノード（OLED / RGB LED / ブザー）と ui_status
                          （/motion/state・/autonomy・/behavior/state を /ui/* へ
                          変換する。脱力・武装・自律に入ったときに音が鳴る）
    teleop:=true|false    joy + teleop ノード
    motion:=true|false    motion ノード（歩行 / 技 / IK / サーボ送信）
    allow_torque:=true|false  ★既定 true（機体が動く）。false で「読むだけ」の通し確認
    walk_mode:=dynamic|static 歩行の計画器。既定 dynamic（動歩行）。static で静歩行
                          （両足支持で重心を支持足の上へ移してから足を振り出す。
                          速さは static_gait.yaml。2026-09-18 は観察用に 1 歩約 6.4 s）。
                          起動時に決まり、コントローラでは切り替えない
    camera:=false|true    RealSense（深度 + 点群 + IMU）。既定 OFF（USB 帯域と CPU を
                          食うので、要るときだけ）
    imu:=true|false       RealSense を **IMU だけ** で上げる（深度・点群なし）。既定 ON。
                          motion ノードの安定化（足首戦略）の入力 /camera/imu を出す。
                          camera:=true のときは camera 側が IMU も出すので無視される
    detector:=false|true  opponent_detector（敵機検出）。camera:=true と対で使う
    behavior:=false|true  behavior（自律の行動判断）。detector:=true と対で使う
    record:=true|false    ros2 bag 記録（config/record_topics.yaml のトピック）。
                          **既定 true。** 走らせた記録が残っていないと、あとから
                          「なぜそうなったか」を追えない。切るなら record:=false
    log_dir:=<path>       記録の置き場。既定 ~/roboone_logs

    joy_backend:=game_controller|joy    teleop へそのまま渡す
    teleop_config:=<path>               teleop の割り当て YAML
    motion_config:=<path>               motion のパラメータ YAML
    motion_overrides:=<path>            motion の差分 YAML。motion_config の上に重ねる (省略可)。
                                        例: roboone_motion/config/overrides/pure_ff.yaml
                                        (IMU の安定化と荷重の前送りを切った純フィードフォワード)
    teleop_overrides:=<path>            teleop の差分 YAML。config の上に重ねる (省略可)

起動順と落ち方の設計:

  * **ui を先に上げる。** /ui/* は latched なので順序に厳密な依存はないが、購読側が
    先にいれば取りこぼしを考えなくてよい。
  * **どのノードが落ちても launch 全体は落とさない。** 特に teleop が死んだときに
    全部道連れにすると、記録が切れて原因が追えなくなる。teleop は終了時にゼロ指令と
    /estop true を置いていくので、teleop だけが死んでも機体は脱力して止まる
    （motion 側の /cmd_walk タイムアウトも効く）。
    **止めるより、止まったことが分かる状態を残すほうを採る。**
  * teleop が死んだことは、ターミナルの "process has died" と /estop true が
    ラッチされたままになることで分かる。

★既定でサーボにトルクが入る（allow_torque:=true）。起動前に機体を支えておくこと。
allow_torque:=false にすると、/cmd_walk → 歩行計画 → IK → 生カウント までは全部回って
/joint_states と /motion/state に出るが、トルクも位置指令も送らないので機体は動かない。
操縦系だけを確かめたいときはこちら。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import yaml


def _record_topics():
    """記録するトピック一覧を config から読む。"""
    path = os.path.join(
        get_package_share_directory('roboone_bringup'), 'config', 'record_topics.yaml')
    with open(path) as f:
        return list(yaml.safe_load(f)['topics'])


def _recorder(context, *args, **kwargs):
    """記録プロセス。出力先に時刻を入れたいので引数の確定後に組み立てる。"""
    if LaunchConfiguration('record').perform(context).lower() not in ('true', '1'):
        return []
    log_dir = LaunchConfiguration('log_dir').perform(context)
    os.makedirs(log_dir, exist_ok=True)
    # 出力名は ros2 bag の既定 (rosbag2_<日時>) に任せ、cwd だけ指定する。
    # launch 側で時刻を作ると、同じ秒に 2 回起動したときに名前が衝突する。
    return [ExecuteProcess(
        cmd=['ros2', 'bag', 'record'] + _record_topics(),
        cwd=log_dir, output='screen')]


def _imu_only():
    """imu:=true かつ camera:=false のとき true になる置換。"""
    return PythonExpression([
        "'", LaunchConfiguration('imu'), "'.lower() in ('true', '1') and '",
        LaunchConfiguration('camera'), "'.lower() not in ('true', '1')"])


def generate_launch_description():
    teleop_share = get_package_share_directory('roboone_teleop')

    return LaunchDescription([
        DeclareLaunchArgument('ui', default_value='true',
                              description='ui ノード（OLED / RGB LED / ブザー）'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='joy + teleop ノード'),
        DeclareLaunchArgument('motion', default_value='true',
                              description='motion ノード（歩行 / 技 / IK / サーボ送信）'),
        DeclareLaunchArgument('allow_torque', default_value='true',
                              description='★サーボにトルクを入れる。false で「読むだけ」の通し確認になる'),
        DeclareLaunchArgument('walk_mode', default_value='dynamic',
                              choices=['dynamic', 'static'],
                              description='歩行の計画器。dynamic = 動歩行 / static = 静歩行'),
        DeclareLaunchArgument('camera', default_value='false',
                              description='RealSense。USB 帯域と CPU を食うので既定 OFF'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='RealSense を IMU だけで上げる（安定化の入力）。'
                                          'camera:=true なら無視'),
        DeclareLaunchArgument('detector', default_value='false',
                              description='opponent_detector。camera:=true と対で使う'),
        DeclareLaunchArgument('behavior', default_value='false',
                              description='behavior（自律の行動判断）。detector:=true と対で使う'),
        DeclareLaunchArgument('record', default_value='true',
                              description='ros2 bag 記録（config/record_topics.yaml）。'
                                          '既定 true。切るなら record:=false'),
        DeclareLaunchArgument('log_dir',
                              default_value=os.path.expanduser('~/roboone_logs'),
                              description='記録の置き場'),
        DeclareLaunchArgument('joy_backend', default_value='game_controller',
                              description='teleop へ渡す。game_controller | joy'),
        DeclareLaunchArgument(
            'motion_config',
            default_value=os.path.join(
                get_package_share_directory('roboone_motion'),
                'config', 'motion_node.yaml'),
            description='motion ノードのパラメータ YAML'),
        DeclareLaunchArgument('motion_overrides', default_value='',
                              description='motion の差分 YAML。motion_config の上に重ねる (省略可)'),
        DeclareLaunchArgument(
            'teleop_config',
            default_value=os.path.join(teleop_share, 'config', 'ps5_dualsense.yaml'),
            description='teleop の割り当て YAML'),
        DeclareLaunchArgument('teleop_overrides', default_value='',
                              description='teleop の差分 YAML。config の上に重ねる (省略可)'),

        # --- 1) 表示を最初に上げる ------------------------------------------
        # ui ノードはデバイス単位で初期化失敗を握り潰すので、OLED が挿さって
        # いないだけで launch 全体が止まることはない。
        Node(package='roboone_ui', executable='ui_node', name='ui',
             output='screen', condition=IfCondition(LaunchConfiguration('ui'))),
        Node(package='roboone_ui', executable='ui_status', name='ui_status',
             output='screen', condition=IfCondition(LaunchConfiguration('ui'))),

        # --- 2) 操作系 ------------------------------------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(teleop_share, 'launch', 'teleop.launch.py')),
            condition=IfCondition(LaunchConfiguration('teleop')),
            launch_arguments={
                'joy_backend': LaunchConfiguration('joy_backend'),
                'config': LaunchConfiguration('teleop_config'),
                'overrides': LaunchConfiguration('teleop_overrides'),
            }.items()),

        # --- 3) motion -------------------------------------------------------
        # /cmd_walk・/cmd_motion・/estop の受け手。teleop より後で構わない
        # （/estop は latched なので、後から上げても直前の脱力状態が届く）。
        #
        # ★allow_torque は既定 true。**機体が動く。** 起動前に支えておくこと。
        #   ただし起動しただけでは動かず、/cmd_motion を 1 回受けるまで脱力で待つ
        #   （teleop の Options 長押しが home → /estop false の順に送る）。
        #   機体を動かさずに通し確認したいときは allow_torque:=false。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('roboone_motion'),
                             'launch', 'motion.launch.py')),
            condition=IfCondition(LaunchConfiguration('motion')),
            launch_arguments={
                'allow_torque': LaunchConfiguration('allow_torque'),
                'walk_mode': LaunchConfiguration('walk_mode'),
                # ★必ず明示的に渡す。渡さないと、上の teleop の include が置いていった
                #   launch 設定を拾ってしまう（launch の設定値は兄弟へ漏れる）。
                'motion_config': LaunchConfiguration('motion_config'),
                'motion_overrides': LaunchConfiguration('motion_overrides'),
            }.items()),

        # --- 4) カメラ（要るときだけ）----------------------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('realsense_bringup'),
                             'launch', 'realsense.launch.py')),
            condition=IfCondition(LaunchConfiguration('camera'))),

        # --- 4b) IMU だけ（カメラを上げないとき）------------------------------
        # motion ノードの安定化は /camera/imu を読む。深度と点群を止めた構成で
        # RealSense を上げる。camera:=true なら上の include が IMU も出すので上げない。
        # RealSense が挿さっていなくても motion は止まらない（安定化が効かないだけ。
        # 起動 10 秒後に警告が出る）。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('realsense_bringup'),
                             'launch', 'realsense.launch.py')),
            condition=IfCondition(_imu_only()),
            launch_arguments={
                'enable_depth': 'false',
                'enable_pointcloud': 'false',
                'enable_color': 'false',
                'enable_imu': 'true',
            }.items()),

        # --- 5) 知覚（カメラを上げているときだけ意味がある）--------------------
        # 検出器は点群ではなく深度画像を直接読む（理由は
        # roboone_perception/opponent_detector_node.py 冒頭）。camera:=true の
        # 既定構成では点群も出るが、検出器はそれを購読しない。
        Node(package='roboone_perception', executable='opponent_detector',
             name='opponent_detector', output='screen',
             parameters=[os.path.join(
                 get_package_share_directory('roboone_perception'),
                 'config', 'opponent_detector.yaml')],
             condition=IfCondition(LaunchConfiguration('detector'))),

        # --- 6) 判断（自律動作）------------------------------------------------
        # /opponent と /ring_edge の受け手なので detector より後で構わない。
        # **上げただけでは機体は動かない。** behavior は /autonomy が true の間しか
        # /cmd_walk を出さず、それを立てるのは teleop の長押しである（規則 5.1.2 の
        # 無線始動機構）。既定を false にしてあるのは、検出器の試走で行動層まで
        # 上がってしまうと、うっかり /autonomy を立てたときに歩き出すため。
        Node(package='roboone_behavior', executable='behavior',
             name='behavior', output='screen',
             parameters=[os.path.join(
                 get_package_share_directory('roboone_behavior'),
                 'config', 'behavior.yaml')],
             condition=IfCondition(LaunchConfiguration('behavior'))),

        # --- 7) 記録 ---------------------------------------------------------
        OpaqueFunction(function=_recorder),
    ])
