"""Запуск симулятора Clover2 для задачи обследования ЛЭП.

Отличия от штатного `ros2 launch clover2_sim gz_simple.launch.py`:
  * мир берётся из репозитория (`generated/lep_world.sdf`, мир называется `clover2_aruco`);
  * карта маркеров для локализации — `generated/aruco_map.yaml`; она построена из тех же
    параметров (config/arena.yaml), что и маркеры в мире, поэтому id/координаты/размеры совпадают;
  * включена передняя камера (`/front_camera/camera/{image_raw,camera_info}`) одновременно с
    нижней (`/main_camera/camera/...`); TF-кадры камер публикует clover2_description;
  * в GZ_SIM_RESOURCE_PATH добавлены модели ЛЭП и текстуры маркеров;
  * (необязательно) GUI Gazebo автоматически следует за дроном — для записи видео.

Запуск:
    ros2 launch ~/lep_nto/01_simulator_setup/launch/lep_sim.launch.py
Аргументы:
    world_file:=<путь к .sdf>   (по умолчанию generated/lep_world.sdf)
    map_file:=<путь к .yaml>    (по умолчанию generated/aruco_map.yaml)
    gui:=false                  (без окна; камеры продолжают работать)
    follow_drone:=false         (не включать слежение камерой GUI)
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare

REPO = Path(__file__).resolve().parents[2]
GENERATED = REPO / "generated"
WORLD_NAME = "clover2_aruco"  # имя <world> внутри SDF (его ждёт ros_gz_sim create)
MODEL_NAME = "px4"            # имя модели дрона в Gazebo


def _gazebo(context, *args, **kwargs):
    world_file = LaunchConfiguration("world_file").perform(context)
    if not os.path.isfile(world_file):
        raise RuntimeError(
            f"Не найден мир: {world_file}\n"
            "Сначала сгенерируйте его: python3 03_world_generation/generate_world.py"
        )
    map_file = LaunchConfiguration("map_file").perform(context)
    if not os.path.isfile(map_file):
        raise RuntimeError(f"Не найдена карта маркеров: {map_file} (01_simulator_setup/generate_aruco_map.py)")

    gui = LaunchConfiguration("gui").perform(context)
    render_engine = LaunchConfiguration("render_engine").perform(context)

    gz_args = f"{world_file} -v 2 -r"
    if gui == "false":
        gz_args += " --headless-rendering -s"
    if render_engine:
        gz_args += f" --render-engine {render_engine}"

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
            ),
            launch_arguments={
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "log_level": LaunchConfiguration("log_level"),
                "gz_args": gz_args,
            }.items(),
        )
    ]


def generate_launch_description():
    pkg_gz_sim = get_package_share_directory("clover2_gz_sim")
    pkg_sim = get_package_share_directory("clover2_sim")

    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")
    params_file = LaunchConfiguration("params_file")
    map_file = LaunchConfiguration("map_file")

    declare = [
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(pkg_sim, "params", "klever5.yaml")),
        DeclareLaunchArgument("world_file", default_value=str(GENERATED / "lep_world.sdf")),
        DeclareLaunchArgument("map_file", default_value=str(GENERATED / "aruco_map.yaml")),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("follow_drone", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument(
            "render_engine",
            default_value=EnvironmentVariable("CLOVER2_GZ_SIM_RENDER_ENGINE", default_value=""),
        ),
    ]

    # --- пути ресурсов Gazebo: модели ЛЭП + текстуры маркеров --------------------------
    resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            str(GENERATED / "models"),
            os.pathsep,
            str(REPO / "02_lep_models" / "models"),
            os.pathsep,
            EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
        ],
    )
    plugin_path = SetEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=[
            os.path.join(pkg_gz_sim, "lib"),
            os.pathsep,
            EnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", default_value=""),
        ],
    )

    # --- мост Gazebo <-> ROS (общий: clock и т.п.) -------------------------------------
    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("clover2_gz_sim"), "launch", "bridge.launch.py"])
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    # --- дрон: генерация SDF из xacro, спавн, PX4 SITL; ОБЕ камеры включены -------------
    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gz_sim, "launch", "spawn.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "log_level": log_level,
            "params_file": params_file,
            "world": WORLD_NAME,
            "name": MODEL_NAME,
            "enable_main_camera": "true",
            "enable_front_camera": "true",
            "enable_led_strip": "false",
        }.items(),
    )

    # --- стек Clover2: MAVROS, камеры, локализация по нашей карте маркеров -------------
    clover2 = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory("clover2_bringup"), "launch", "klever5.launch.xml")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "log_level": log_level,
            "params_file": params_file,
            "fcu_bridge.fcu_conn": "udp",
            "localization.map_server.map_filename": map_file,
            "sensing_pkg": "clover2_gz_sim",
            "main_camera.enable": "true",
            "front_camera.enable": "true",
            "indication.led_strip": "false",
        }.items(),
    )

    # --- GUI Gazebo следует за дроном (для записи видео) -------------------------------
    follow = TimerAction(
        period=20.0,
        actions=[
            ExecuteProcess(
                cmd=["bash", str(REPO / "01_simulator_setup" / "follow_drone.sh"), MODEL_NAME],
                output="screen",
                condition=IfCondition(LaunchConfiguration("follow_drone")),
            )
        ],
    )

    return LaunchDescription(
        [
            *declare,
            resource_path,
            plugin_path,
            LogInfo(msg=["[lep_sim] мир: ", LaunchConfiguration("world_file"), "  карта: ", map_file]),
            OpaqueFunction(function=_gazebo),
            bridge,
            spawn,
            clover2,
            follow,
        ]
    )
