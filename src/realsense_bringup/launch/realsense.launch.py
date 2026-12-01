"""RealSense D435if を depth + IMU 構成で起動する。

    # 既定: depth 848x480x30 + IMU 200Hz + XYZ点群、RGB は OFF
    ros2 launch realsense_bringup realsense.launch.py

    # RGB も出す（点群に色が付く。USB帯域と CPU を食うので必要なときだけ）
    ros2 launch realsense_bringup realsense.launch.py enable_color:=true

    # 点群が要らない場合（depth 画像だけ使う / CPU を空けたい）
    ros2 launch realsense_bringup realsense.launch.py enable_pointcloud:=false

    # IMU だけ（motion ノードの安定化用。深度も点群も出さない）
    ros2 launch realsense_bringup realsense.launch.py enable_depth:=false

    # IMU の見張りを外す（ノードを直に上げる。IMU が途絶えても上げ直さない）
    ros2 launch realsense_bringup realsense.launch.py imu_watchdog:=false

出るトピック（docs/ros-architecture.md のトピック表に合わせてある）:
    /camera/imu                        sensor_msgs/Imu          200Hz  → motion（安定化）
    /camera/depth/color/points         sensor_msgs/PointCloud2   30Hz  → rviz など
    /camera/depth/image_rect_raw       sensor_msgs/Image         30Hz  → opponent_detector
    /camera/color/image_raw            sensor_msgs/Image         30Hz  (enable_color:=true のとき)

パラメータの中身は config/realsense.yaml。この launch はストリームの ON/OFF と、
そこから決まる値（点群のテクスチャ元・フレーム同期）だけを面倒みる。

IMU を出すときは realsense2_camera_node を直には上げず、見張り (rs_watchdog) の子として
上げる。倒れた衝撃で USB がリセットされると、ノードはエラーも出さずに IMU だけを
出さなくなる（README「倒れると IMU が戻らない」）。見張りは /camera/imu が
imu_stale_timeout 秒来なければノードを落とし、initial_reset 付きで上げ直す。
上げ直しの 10〜15 s は depth も止まる。
"""
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# ROS2 の起動引数は文字列で来るので、bool として解釈しなおす
_TRUE = ("true", "1", "yes", "on")

# stream_filter: 点群にどのストリームをテクスチャとして貼るか
#   0 = RS2_STREAM_ANY  … テクスチャなし。XYZ だけの点群
#   2 = RS2_STREAM_COLOR … カラー画像を貼る（enable_color:=true が前提）
_PC_TEXTURE_NONE = 0
_PC_TEXTURE_COLOR = 2

# 点群フィルタのパラメータ接頭辞。
#
# realsense2_camera はフィルタのパラメータ名を librealsense のフィルタ名から
# 機械的に作る。ところが librealsense は点群フィルタに SIMD バックエンド名を
# 付けるので、この Pi (aarch64) では "Pointcloud (NEON)" → pointcloud__neon_
# になり、公式ドキュメントや rs_launch.py が使う "pointcloud" では効かない
# （起動ログに "Failed to get parameters: pointcloud.enable" だけ出て、
#  点群トピックが黙って作られない、という形で刺さる）。
#
# 実際の名前は起動中に `ros2 param list /camera | grep point` で確認できる。
# x86 のビルドでは "pointcloud"、GPU 加速(GLSL)版では別名になる。
_PC_PREFIX_DEFAULT = "pointcloud__neon_"


def _params_file(params):
    """パラメータの dict を ROS のパラメータファイルに書き、そのパスを返す。

    見張りの子として上げるときは launch_ros の Node を通らないので、Node がやっている
    一時ファイルへの書き出しを自前でやる。名前の '.' はネストに直す（config/realsense.yaml
    と同じ書き方）。値の型は yaml.safe_dump が保つ（serial_no の数字列は引用符付きで
    文字列のまま残る）。
    """
    tree = {}
    for name, value in params.items():
        node = tree
        *parents, leaf = name.split(".")
        for key in parents:
            node = node.setdefault(key, {})
        node[leaf] = value
    with tempfile.NamedTemporaryFile(
            "w", prefix="rs_params_", suffix=".yaml", delete=False) as f:
        yaml.safe_dump({"/**": {"ros__parameters": tree}}, f, allow_unicode=True)
        return f.name


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return arg(name).lower() in _TRUE

    pc = arg("pointcloud_ns")
    enable_depth = flag("enable_depth")
    enable_color = flag("enable_color")
    enable_imu = flag("enable_imu")
    # 点群は深度から作るので、深度を止めたら点群も止める
    enable_pointcloud = flag("enable_pointcloud") and enable_depth

    # 色付き点群を作るときだけ、depth と color を同じフレームセットに揃える必要がある。
    # RGB を使わないなら同期は不要（余計なバッファ遅延を作らない）。
    sync_frames = enable_color and enable_pointcloud

    params = {
        # frame_id の接頭辞。ノード名と揃えておかないと TF とトピックがずれる
        "camera_name": arg("camera_name"),
        "serial_no": arg("serial_no"),
        # 起動時にカメラをハードリセットする。既定 true。
        #
        # RSUSB バックエンドでは、ノードを Ctrl-C 以外で落とすと IMU (HID) の
        # エンドポイントが握られたままになり、次の起動で「Motion Module: Starting /
        # Open profile Accel,Gyro」までログに出るのに /camera/imu が1つも流れない、
        # という状態に落ちることがある（エラーは何も出ないので気づきにくい）。
        # リセットすると確実に直るので、起動が数秒延びる代わりに既定で入れてある。
        # 起動時間を詰めたい場面では initial_reset:=false にできる。
        "initial_reset": flag("initial_reset"),

        "enable_depth": enable_depth,
        "enable_color": enable_color,
        # 赤外の生画像は使わない（帯域と CPU の無駄）
        "enable_infra": False,
        "enable_infra1": False,
        "enable_infra2": False,

        # IMU。gyro と accel の両方が要る（片方だけだと /camera/imu が作られない）
        "enable_gyro": enable_imu,
        "enable_accel": enable_imu,

        # 点群。接頭辞が環境依存なので、yaml ではなくここでまとめて組み立てる
        pc + ".enable": enable_pointcloud,
        pc + ".stream_filter": (
            _PC_TEXTURE_COLOR if (enable_pointcloud and enable_color) else _PC_TEXTURE_NONE
        ),
        # ordered_pc=false: 無効画素を落とした 1行 N点の非順序点群。点群を使うのは
        # 可視化だけなので、点数が減る分こちらが軽い。opponent_detector は点群では
        # なく深度画像を読む（画素の並びが要るため。roboone_perception/README.md）。
        pc + ".ordered_pc": False,
        # texture が取れない画素も点として残すか。RGB OFF 時は texture 自体を
        # 使わないので影響しない。
        pc + ".allow_no_texture_points": False,
        "enable_sync": sync_frames,
        # depth を color に射影しなおした画像は使わないので OFF（CPU を食う）
        "align_depth.enable": False,
        "enable_rgbd": False,
    }

    # depth のプロファイル。空なら yaml のまま（既定 848x480x30）。
    # **検出だけなら 30 Hz は要らない。** 下げると USB 帯域と CPU が両方空く
    # （2026-09-23: 30 Hz では検出器が 1 フレーム 44 ms かかって追いつかず、
    #   rclpy の単一スレッドの実行器が IMU のコールバックを取りこぼした）
    if arg("depth_profile"):
        params["depth_module.depth_profile"] = arg("depth_profile")

    config = os.path.join(
        get_package_share_directory("realsense_bringup"), "config", "realsense.yaml")

    # IMU を出すなら見張りの子として上げる（冒頭の docstring）。IMU を出さない構成では
    # 見張る物が無いので直に上げる
    if enable_imu and flag("imu_watchdog"):
        ns = arg("camera_namespace").strip("/")
        name = arg("camera_name")
        imu_topic = "/" + "/".join(x for x in (ns, name, "imu") if x)
        # __ns は空でも "/" を必ず渡す。渡さないと realsense-ros の既定の名前空間
        # (/camera) が付き、トピックが /camera/camera/imu になる（Node は常に渡している）
        child = [
            os.path.join(get_package_prefix("realsense2_camera"),
                         "lib", "realsense2_camera", "realsense2_camera_node"),
            "--ros-args", "-r", "__node:=" + name, "-r", "__ns:=/" + ns]
        # 後勝ち: yaml を土台にして、この launch が決めた ON/OFF で上書きする
        child += ["--params-file", config, "--params-file", _params_file(params),
                  "--log-level", arg("log_level")]
        watchdog = [
            os.path.join(get_package_prefix("realsense_bringup"),
                         "lib", "realsense_bringup", "rs_watchdog"),
            "--imu-topic", imu_topic, "--stale", arg("imu_stale_timeout"),
            "--ros-args", "-r", "__node:=" + name + "_watchdog", "-r", "__ns:=/" + ns]
        return [
            ExecuteProcess(
                cmd=watchdog + ["--"] + child,
                name=name + "_watchdog",
                output="screen",
                emulate_tty=True,
            ),
        ]

    return [
        Node(
            package="realsense2_camera",
            executable="realsense2_camera_node",
            namespace=arg("camera_namespace"),
            name=arg("camera_name"),
            # 後勝ち: yaml を土台にして、この launch が決めた ON/OFF で上書きする
            parameters=[config, params],
            output="screen",
            emulate_tty=True,
            arguments=["--ros-args", "--log-level", arg("log_level")],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_depth", default_value="true",
            description="深度を出すか。false で IMU だけのモードになる（点群も止まる）"),
        DeclareLaunchArgument(
            "enable_color", default_value="false",
            description="RGB ストリームを出すか。既定 false（使う予定がなく、USB帯域を空けるため）"),
        DeclareLaunchArgument(
            "enable_imu", default_value="true",
            description="gyro+accel を出し、統合した /camera/imu を publish するか"),
        DeclareLaunchArgument(
            "enable_pointcloud", default_value="true",
            description="/camera/depth/color/points を出すか。RGB OFF なら XYZ のみの点群になる"),
        DeclareLaunchArgument(
            "pointcloud_ns", default_value=_PC_PREFIX_DEFAULT,
            description="点群フィルタのパラメータ接頭辞。この Pi では pointcloud__neon_ "
                        "（`ros2 param list /camera | grep point` で確認できる）"),
        DeclareLaunchArgument(
            "camera_name", default_value="camera",
            description="ノード名 兼 frame_id の接頭辞。トピックは /<camera_namespace>/<camera_name>/... になる"),
        DeclareLaunchArgument(
            "camera_namespace", default_value="",
            description="名前空間。既定は空で、トピックが /camera/imu 等になる"),
        DeclareLaunchArgument(
            "serial_no", default_value="",
            description="カメラが複数あるときシリアル番号で選ぶ（例: '327122072324'）"),
        DeclareLaunchArgument(
            "initial_reset", default_value="true",
            description="起動時にカメラをハードリセットする。既定 true"),
        DeclareLaunchArgument(
            "depth_profile", default_value="",
            description="深度のプロファイル（例 848x480x15）。空なら config/realsense.yaml のまま"),
        DeclareLaunchArgument(
            "imu_watchdog", default_value="true",
            description="IMU が途絶えたら RealSense のノードを上げ直す（enable_imu:=true のときだけ効く）"),
        DeclareLaunchArgument(
            "imu_stale_timeout", default_value="2.0",
            description="IMU がこれだけ来なければ上げ直す [s]。瞬断（0.1〜0.3 s）では上げ直さない長さ"),
        DeclareLaunchArgument(
            "log_level", default_value="info",
            description="[DEBUG|INFO|WARN|ERROR|FATAL]"),
        OpaqueFunction(function=launch_setup),
    ])
