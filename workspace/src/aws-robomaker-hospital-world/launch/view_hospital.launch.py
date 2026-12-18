from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    ld = launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [get_package_share_directory(
                    'aws_robomaker_hospital_world'), '/launch/hospital.launch.py']
            )
        )
    ])
    return ld


if __name__ == '__main__':
    generate_launch_description()
