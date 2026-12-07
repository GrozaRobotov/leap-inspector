"""Запуск симулятора Gazebo с макетом ЛЭП и двумя камерами.

Отличия от штатного clover2_sim/gz_simple.launch.py:
  * свой мир clover2_aruco;
  * своя расширенная карта ArUco (map/clover2_aruco_map.yaml);
  * включена фронтальная камера, обе камеры публикуют image_raw и camera_info;
  * в GZ_SIM_RESOURCE_PATH добавляются модели пакета leap_inspector.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _check_assets(context, *args, **kwargs):
    """Предупреждает, если мир или карта ещё не сгенерированы."""
    world = LaunchConfiguration("world").perform(context)
    map_file = LaunchConfiguration("map_file").perform(context)
    world_path = os.path.join(
        get_package_share_directory("clover2_gz_sim"), "worlds", world + ".sdf"
    )

    messages = []
    if not os.path.exists(world_path):
        messages.append(
            LogInfo(
                msg=(
                    "Мир не найден: "
                    + world_path
                    + ". Выполните: ros2 run leap_inspector generate_world"
                )
            )
        )
    else:
        messages.append(LogInfo(msg="Мир: " + world_path))
    if not os.path.exists(map_file):
        messages.append(
            LogInfo(
                msg=(
                    "Карта ArUco не найдена: "
                    + map_file
                    + ". Выполните: ros2 run leap_inspector generate_world"
                )
            )
        )
    else:
        messages.append(LogInfo(msg="Карта ArUco: " + map_file))
    return messages


def generate_launch_description():
    pkg_leap = get_package_share_directory("leap_inspector")
    pkg_sim = get_package_share_directory("clover2_sim")
    pkg_gz = get_package_share_directory("clover2_gz_sim")
    pkg_bringup = get_package_share_directory("clover2_bringup")

    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")
    world = LaunchConfiguration("world")
    map_file = LaunchConfiguration("map_file")
    params_file = LaunchConfiguration("params_file")
    enable_main_camera = LaunchConfiguration("enable_main_camera")
    enable_front_camera = LaunchConfiguration("enable_front_camera")
    video_server = LaunchConfiguration("video_server")

    declare = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument(
            "world",
            default_value="clover2_aruco",
            description="Имя мира в clover2_gz_sim/worlds (без .sdf)",
        ),
        DeclareLaunchArgument(
            "map_file",
            default_value=PathJoinSubstitution(
                [pkg_leap, "map", "clover2_aruco_map.yaml"]
            ),
            description="Путь к YAML-карте ArUco",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([pkg_sim, "params", "klever5.yaml"]),
            description="Параметры симулятора Клевер 5",
        ),
        DeclareLaunchArgument("enable_main_camera", default_value="true"),
        DeclareLaunchArgument("enable_front_camera", default_value="true"),
        DeclareLaunchArgument("video_server", default_value="true"),
    ]

    resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            os.path.join(pkg_leap, "models"),
            os.pathsep,
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )

    check_assets = OpaqueFunction(function=_check_assets)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim, "launch", "sim.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "log_level": log_level,
            "params_file": params_file,
            "sim_type": "gz",
            "world": world,
        }.items(),
    )

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gz, "launch", "spawn.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "log_level": log_level,
            "params_file": params_file,
            "name": "px4",
            "world": world,
            "enable_main_camera": enable_main_camera,
            "enable_front_camera": enable_front_camera,
            "enable_led_strip": "false",
            "rangefinder_type": "raycast",
        }.items(),
    )

    bringup = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(pkg_bringup, "launch", "klever5.launch.xml")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "fcu_bridge.fcu_conn": "udp",
            "localization.map_server.map_filename": map_file,
            "sensing_pkg": "clover2_gz_sim",
            "main_camera.enable": enable_main_camera,
            "front_camera.enable": enable_front_camera,
            "indication.led_strip": "false",
            "display.enable": "false",
        }.items(),
    )

    # Мосты сенсоров gz→ROS: фактическое имя мира и правильные frame_id.
    #
    # 1. Имя мира. Штатный clover2_gz_sim/launch/sensing/camera.launch.xml объявляет
    #    <arg name="world_name" default="clover2_aruco" /> и строит из него имя
    #    gz-топика, а clover2_bringup/launch/vision/camera_pipeline.launch.xml имя
    #    мира не пробрасывает; штатный clover2_gz_sim/config/gz_common_bridge.yaml
    #    зашивает clover2_aruco точно так же. Поэтому в мире clover2_aruco все три
    #    моста висят на /world/clover2_aruco/... и в ROS не приходит ни нижняя
    #    камера, ни фронтальная, ни дальномер.
    #
    # 2. frame_id. Мост обязан подменить кадр: Gazebo кладёт в сообщение своё имя
    #    сенсора (px4/base_link/main_camera), которого в TF нет, и потребители
    #    детекций падают на преобразовании:
    #        aruco_tracker: Unable got transform base_link to px4/base_link/main_camera
    #    Штатные мосты задают frame_id через параметры bridges.*.frame_id
    #    (camera.launch.xml:51,58 и gz_common_bridge.yaml), поэтому и здесь
    #    используется тот же режим параметров, а не аргументы командной строки.
    def _gz_topic(link: str, sensor: str, leaf: str) -> ParameterValue:
        return ParameterValue(
            [
                "/world/",
                world,
                "/model/px4/link/",
                link,
                "/sensor/",
                sensor,
                "/",
                leaf,
            ],
            value_type=str,
        )

    def _bridge(
        name: str,
        gz_topic: ParameterValue,
        ros_topic: str,
        ros_type: str,
        gz_type: str,
        frame_id: str,
    ) -> dict:
        prefix = "bridges." + name + "."
        return {
            prefix + "gz_topic_name": gz_topic,
            prefix + "ros_topic_name": ros_topic,
            prefix + "ros_type_name": ros_type,
            prefix + "gz_type_name": gz_type,
            prefix + "direction": "GZ_TO_ROS",
            prefix + "frame_id": frame_id,
        }

    bridge_params: dict = {
        "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        "bridge_names": [
            "front_image",
            "front_info",
            "main_image",
            "main_info",
            "rangefinder",
        ],
    }
    bridge_params.update(
        _bridge(
            "front_image",
            _gz_topic("front_camera_body_link", "front_camera", "image"),
            "/front_camera/camera/image_raw",
            "sensor_msgs/msg/Image",
            "gz.msgs.Image",
            "front_camera_link",
        )
    )
    bridge_params.update(
        _bridge(
            "front_info",
            _gz_topic("front_camera_body_link", "front_camera", "camera_info"),
            "/front_camera/camera/camera_info",
            "sensor_msgs/msg/CameraInfo",
            "gz.msgs.CameraInfo",
            "front_camera_link",
        )
    )
    bridge_params.update(
        _bridge(
            "main_image",
            _gz_topic("base_link", "main_camera", "image"),
            "/main_camera/camera/image_raw",
            "sensor_msgs/msg/Image",
            "gz.msgs.Image",
            "main_camera_link",
        )
    )
    bridge_params.update(
        _bridge(
            "main_info",
            _gz_topic("base_link", "main_camera", "camera_info"),
            "/main_camera/camera/camera_info",
            "sensor_msgs/msg/CameraInfo",
            "gz.msgs.CameraInfo",
            "main_camera_link",
        )
    )
    bridge_params.update(
        _bridge(
            "rangefinder",
            _gz_topic("base_link", "rangefinder", "scan"),
            "/mavros/distance_sensor/rangefinder",
            "sensor_msgs/msg/Range",
            "gz.msgs.LaserScan",
            "main_camera_link",
        )
    )

    sensor_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="leap_sensor_bridge",
        parameters=[bridge_params],
    )

    video = Node(
        package="web_video_server",
        executable="web_video_server",
        name="web_video_server",
        condition=IfCondition(video_server),
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "port": 8081,
                "default_qos_profile": "sensor_data",
            }
        ],
    )

    # Псевдоним системы координат: в условии задачи карта называется aruco_map,
    # в Клевере 5 базовый фрейм карты — map. Совмещаем их без сдвига.
    aruco_alias = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="aruco_map_alias",
        arguments=[
            "--frame-id", "map",
            "--child-frame-id", "aruco_map",
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
        ],
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription(
        declare
        + [
            resource_path,
            check_assets,
            gazebo,
            spawn,
            bringup,
            sensor_bridge,
            video,
            aruco_alias,
        ]
    )
