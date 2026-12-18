import os
import sys
import tempfile
import launch
from launch.substitutions import LaunchConfiguration, Command, PythonExpression
from ament_index_python.packages import get_package_share_directory
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, GroupAction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
import argparse
import json
import yaml

def generate_launch_description():
    multi_robot_sim_dir = get_package_share_directory('multi_robot_sim')
    world_file_name = "aws_hospital_no_humans.world"
    world = os.path.join(multi_robot_sim_dir, 'worlds', world_file_name)
    gui_config = os.path.join(multi_robot_sim_dir, 'config', 'gazebo_gui.config')


    arguments = parse_arguments(sys.argv)
    scenario_file = get_scenario_file_from_arguments(arguments)
    if not scenario_file or not os.path.exists(scenario_file):
        print(f"Error: Scenario file not found at '{scenario_file}'")
        sys.exit(1)
        
    positions = get_robot_positions(scenario_file)
    robot_names = [f'robot{i + 1}' for i in range(len(positions))]


    declare_robot_urdf_cmd = DeclareLaunchArgument(
        'robot_urdf',
        default_value=os.path.join(multi_robot_sim_dir, 'urdf', 'turtlebot3_waffle.urdf.xacro'),
        description='Full path to robot URDF file to spawn the robot in gazebo')


    robot_urdf = LaunchConfiguration('robot_urdf')
    
    headless = LaunchConfiguration('headless')
    gz_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    launch_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={
            # -r: start unpaused. -s: server only (no GUI).
            'gz_args': [
                PythonExpression(
                    ["'-r -s --headless-rendering ' if '", headless,
                     "'.lower() == 'true' else '-r '"]),
                '--gui-config ', gui_config, ' ',
                world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    bridge_config = write_bridge_config(
        robot_names,
        get_obstacle_names(os.path.join(
            multi_robot_sim_dir, 'config', 'humans_waypoint_config.yaml')))
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    ld = launch.LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'headless', default_value='False', description='Run Gazebo without its GUI'))
    ld.add_action(declare_robot_urdf_cmd)
    # Meshes referenced by the robot model as package://nav2_minimal_tb3_sim/...
    ld.add_action(AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(get_package_share_directory('nav2_minimal_tb3_sim'))))
    ld.add_action(AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(multi_robot_sim_dir)))
    ld.add_action(launch_gazebo)
    ld.add_action(bridge)


    obstacle_spawner = Node(
        package='multi_robot_sim',
        executable='moving_obstacle_spawner.py',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'waypoint_file': os.path.join(multi_robot_sim_dir, 'config',
                                        'humans_waypoint_config.yaml'),
            'linear_speed': 0.4,
            'radius': 0.3,
            'height': 1.0,
        }]
    )
    ld.add_action(TimerAction(period=10.0, actions=[obstacle_spawner]))


    # WARNING! GAZEBO ACTORS DO NOT HAVE COLLISIONS FOR THE LIDAR DETECTION!

    # actor_patrol = Node(
    #     package='multi_robot_sim',
    #     executable='moving_actor_patrol.py',
    #     output='screen',
    #     parameters=[{
    #         'use_sim_time': True,
    #         'waypoint_file': os.path.join(multi_robot_sim_dir, 'config',
    #                                     'humans_waypoint_config.yaml'),
    #         'linear_speed': 0.8,
    #     }]
    # )
    # ld.add_action(TimerAction(period=5.0, actions=[actor_patrol]))


    for i, robot_name in enumerate(robot_names):
        namespace = robot_name
        pose = {
            'x': str(positions[i][0]),
            'y': str(positions[i][1]),
            'z': '0.01',
            'R': '0.00',
            'P': '0.00',
            'Y': '0.00'
        }

        # Create frame tree for the nth robot
        robot_state_publisher_node = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                # Process the URDF file with the current robot's namespace
                'robot_description': ParameterValue(
                    Command(['xacro ', robot_urdf, ' namespace:=', f"{namespace}/"]),
                    value_type=str),
                'frame_prefix': f"{namespace}/"
            }]
        )

        # Spawn model of the robot in gazebo
        spawn_entity_node = Node(
            package='ros_gz_sim',
            executable='create',
            output='screen',
            arguments=[
                '-name', robot_name,
                # The spawner listens to the 'robot_description' topic in its namespace
                '-topic', 'robot_description',
                '-x', pose['x'], '-y', pose['y'], '-z', pose['z'],
                '-R', pose['R'], '-P', pose['P'], '-Y', pose['Y']
            ]
        )

        namespaced_group = GroupAction(
            actions=[
                # Push the robot's namespace to all nodes within this group
                PushRosNamespace(namespace),
                robot_state_publisher_node,
                spawn_entity_node
            ]
        )
        
        ld.add_action(namespaced_group)

    return ld

def get_obstacle_names(waypoint_file):
    """Names used by moving_obstacle_spawner.py for the cylinders it creates."""
    with open(waypoint_file, 'r', encoding='utf-8') as f:
        config = yaml.safe_load(f)
    return [f'moving_obstacle_{key}' for key, waypoints in config.items() if waypoints]

def write_bridge_config(robot_names, obstacle_names, world_name='default'):
    """Write the ros_gz_bridge configuration for this set of robots and obstacles."""
    def entry(ros_topic, gz_topic, ros_type, gz_type, direction='GZ_TO_ROS', lazy=False):
        return {
            'ros_topic_name': ros_topic, 'gz_topic_name': gz_topic,
            'ros_type_name': ros_type, 'gz_type_name': gz_type,
            'direction': direction, 'lazy': lazy,
        }

    config = [entry('/clock', '/clock', 'rosgraph_msgs/msg/Clock', 'gz.msgs.Clock')]
    for robot in robot_names:
        topic = f'/{robot}'
        camera = f'{topic}/intel_realsense_r200_depth'
        config += [
            entry(f'{topic}/scan', f'{topic}/scan',
                  'sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan'),
            entry(f'{topic}/odom', f'{topic}/odom',
                  'nav_msgs/msg/Odometry', 'gz.msgs.Odometry'),
            entry('/tf', f'{topic}/tf', 'tf2_msgs/msg/TFMessage', 'gz.msgs.Pose_V'),
            entry(f'{topic}/joint_states', f'{topic}/joint_states',
                  'sensor_msgs/msg/JointState', 'gz.msgs.Model'),
            entry(f'{topic}/imu', f'{topic}/imu', 'sensor_msgs/msg/Imu', 'gz.msgs.IMU'),
            entry(f'{camera}/depth/image_raw', f'{camera}/depth',
                  'sensor_msgs/msg/Image', 'gz.msgs.Image', lazy=True),
            entry(f'{camera}/points', f'{camera}/depth/points',
                  'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked', lazy=True),
            entry(f'{topic}/cmd_vel', f'{topic}/cmd_vel',
                  'geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist', 'ROS_TO_GZ'),
        ]
    for name in obstacle_names:
        config.append(entry(f'/{name}/cmd_vel', f'/{name}/cmd_vel',
                            'geometry_msgs/msg/Twist', 'gz.msgs.Twist', 'ROS_TO_GZ'))
    config.append({
        'service_name': f'/world/{world_name}/create',
        'ros_type_name': 'ros_gz_interfaces/srv/SpawnEntity',
        'gz_req_type_name': 'gz.msgs.EntityFactory',
        'gz_rep_type_name': 'gz.msgs.Boolean',
    })

    with tempfile.NamedTemporaryFile(
            'w', prefix='hospital_bridge_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(config, f)
        return f.name

def get_robot_positions(file):
    """Load robot starting positions from scenario file"""
    with open(file, 'r') as f:
        scenario_setup = json.load(f) 
    positions = [] 
    for robot in scenario_setup["agents"].values():
        print(f"Robot: {robot}")
        positions.append(robot["start"])
    return positions

def get_scenario_file_from_arguments(argv):
    """Parse scenario file from command line arguments"""
    print(f"Arguments: {argv}")
    parser = argparse.ArgumentParser(
        add_help=False, allow_abbrev=False,  # '-headless' must not be read as '-h'
       
        description='Start multi-robot hospital simulation'
    )
    parser.add_argument('-input_file', type=str, help='Scenario file', required=True)
    args, _ = parser.parse_known_args(argv)  # ignore other launch args
    return args.input_file

def parse_arguments(argv):
    """Parse launch arguments"""
    args = []
    for arg in argv:
        if ":=" in arg:
            parsed_arg = arg.split(':')
            print(parsed_arg)
            if not parsed_arg[0] == 'use_sim_time' and not parsed_arg[0] == 'autostart':
                args.append(f"-{parsed_arg[0]}")
                args.append(parsed_arg[1][1:])
    return args

if __name__ == '__main__':
    generate_launch_description()
