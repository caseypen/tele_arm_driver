"""Connect the existing single-arm controller to the optional driver interface."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _nodes(context):
    # Resolve and check all configuration before creating either process.
    files = {}
    for name in ("control_config", "transmission_config"):
        path = Path(LaunchConfiguration(name).perform(context)).expanduser().resolve()
        if not path.is_file():
            raise ValueError(f"{name} must name an existing hardware parameter file: {path}")
        files[name] = str(path)
    namespace = LaunchConfiguration("namespace").perform(context).strip("/")
    if not namespace:
        raise ValueError("namespace must identify this single arm")
    driver = Path(get_package_share_directory("tele_arm_driver"))
    control = Path(get_package_share_directory("tele_arm_control"))
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver / "launch/start_driver.launch.py")),
            launch_arguments={
                "config_dir": LaunchConfiguration("config_dir"),
                "setup_can": LaunchConfiguration("setup_can"),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(control / "launch/control.launch.py")),
            launch_arguments={
                "namespace": namespace,
                "config": files["control_config"],
                "transmission_config": files["transmission_config"],
                "urdf_path": LaunchConfiguration("urdf_path"),
                "use_sim_time": "false",
            }.items()),
    ]


def generate_launch_description():
    driver = Path(get_package_share_directory("tele_arm_driver"))
    return LaunchDescription([
        DeclareLaunchArgument("control_config", description="Hardware controller limits/gains YAML"),
        DeclareLaunchArgument("transmission_config", description="Calibrated hardware transmission YAML"),
        DeclareLaunchArgument("namespace", default_value="tele_arm"),
        DeclareLaunchArgument("config_dir", default_value=str(driver / "config")),
        DeclareLaunchArgument("setup_can", default_value="false"),
        DeclareLaunchArgument("urdf_path", default_value=""),
        OpaqueFunction(function=_nodes),
    ])
