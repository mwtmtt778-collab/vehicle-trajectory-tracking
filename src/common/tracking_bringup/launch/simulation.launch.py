"""Start the simulation adapter only."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    root = Path(get_package_share_directory('tracking_bringup'))
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(root / 'launch' / 'tracking.launch.py')),
            launch_arguments={'mode': 'simulation'}.items(),
        )
    ])
