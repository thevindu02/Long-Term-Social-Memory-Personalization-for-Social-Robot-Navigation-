import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    RegisterEventHandler,
    DeclareLaunchArgument,
    SetEnvironmentVariable,
    LogInfo,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    PathJoinSubstitution,
    PythonExpression,
    LaunchConfiguration,
    EnvironmentVariable,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessStart


def generate_launch_description():
    environment_name = LaunchConfiguration('environment_name')
    configuration_file = LaunchConfiguration('configuration_file')
    headless = LaunchConfiguration('headless')
    record_sim = LaunchConfiguration('record_sim')
    params_file = LaunchConfiguration('params_file')
    governor_enabled = LaunchConfiguration('governor_enabled')

    pkg_social_nav_env = FindPackageShare('social_nav_env')
    pkg_nav2_bringup = FindPackageShare('nav2_bringup')

    default_params = PathJoinSubstitution([pkg_social_nav_env, 'config', 'nav2_params.yaml'])
    map_path = PathJoinSubstitution([pkg_social_nav_env, 'maps', 'proxy_map.yaml'])

    declare_arg_world = DeclareLaunchArgument(
        'environment_name',
        default_value='proxy_map',
        description='Specify world file name (without .sdf)',
    )
    declare_agents_file = DeclareLaunchArgument(
        'configuration_file',
        default_value='proxy_agents.yaml',
        description='Specify agent scenario configuration file name',
    )
    declare_headless = DeclareLaunchArgument(
        'headless',
        default_value='True',
        description='Run Gazebo headless (-s) if True',
    )
    declare_record_sim = DeclareLaunchArgument(
        'record_sim',
        default_value='False',
        description='Enable Gazebo state recording (--record-resources) only when explicitly requested',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to project-owned Nav2 parameter YAML file',
    )
    declare_governor_enabled = DeclareLaunchArgument(
        'governor_enabled',
        default_value='True',
        description='Enable proxemic closing-speed governor node',
    )

    world_file = PathJoinSubstitution([
        pkg_social_nav_env,
        'worlds',
        PythonExpression(["'", environment_name, ".sdf'"]),
    ])

    agent_conf_file = PathJoinSubstitution([
        FindPackageShare('hunav_gazebo_fortress_wrapper'),
        'scenarios',
        configuration_file,
    ])

    hunav_loader_node = Node(
        package='hunav_agent_manager',
        executable='hunav_loader',
        output='screen',
        parameters=[agent_conf_file],
    )

    hunav_gazebo_worldgen_node = Node(
        package='hunav_gazebo_fortress_wrapper',
        executable='hunav_gazebo_world_generator',
        output='screen',
        parameters=[
            {'base_world': world_file},
            {'use_gazebo_obs': True},
            {'update_rate': 1000.0},
            {'robot_name': 'simple_robot'},
            {'global_frame_to_publish': 'map'},
            {'use_navgoal_to_start': False},
            {'ignore_models': 'ground_plane sunVisual sun point_lightVisual point_light'},
            {'plugin_position': 0},
        ],
    )

    ordered_launch_event = RegisterEventHandler(
        OnProcessStart(
            target_action=hunav_loader_node,
            on_start=[
                LogInfo(msg='HuNavLoader started, launching generator after 2 seconds...'),
                TimerAction(period=2.0, actions=[hunav_gazebo_worldgen_node]),
            ],
        )
    )

    my_gazebo_models = PathJoinSubstitution([
        FindPackageShare('hunav_gazebo_fortress_wrapper'),
        'worlds',
    ])

    set_env_gz_resources = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''), ':', my_gazebo_models],
    )

    set_env_pythonpath = SetEnvironmentVariable(
        name='PYTHONPATH',
        value=['/home/rosdev/gazebo_workspace:', EnvironmentVariable('PYTHONPATH', default_value='')],
    )

    generated_world = PathJoinSubstitution([
        pkg_social_nav_env,
        'worlds',
        'generatedWorld.sdf',
    ])

    gz_flags = PythonExpression([
        "'-r ' + ('-s ' if '", headless, "'.lower() == 'true' else '') + "
        "('--record-resources --record-path /tmp/sim_record ' if '", record_sim, "'.lower() == 'true' else '')"
    ])

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [gz_flags, generated_world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    ordered_launch_event2 = RegisterEventHandler(
        OnProcessStart(
            target_action=hunav_gazebo_worldgen_node,
            on_start=[
                LogInfo(msg='GenerateWorld started, launching Gazebo after 3 seconds...'),
                TimerAction(period=3.0, actions=[gzserver_cmd]),
            ],
        )
    )

    hunav_manager_node = Node(
        package='hunav_agent_manager',
        executable='hunav_agent_manager',
        name='hunav_agent_manager',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    proxemic_governor_node = Node(
        package='social_nav_env',
        executable='proxemic_speed_governor.py',
        name='proxemic_speed_governor',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'enabled': governor_enabled},
            {'default_v_hat': 0.60},
            {'d_active': 3.0},
        ],
    )

    reaction_env_node = Node(
        package='social_nav_env',
        executable='reaction_environment_node.py',
        name='reaction_environment_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        ],
        remappings=[('/cmd_vel', '/cmd_vel_governed')],
        output='screen',
    )

    static_tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'simple_robot/lidar_link/lidar'],
        output='screen',
    )

    static_tf_footprint = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_footprint'],
        output='screen',
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_nav2_bringup, 'launch', 'bringup_launch.py'])
        ),
        launch_arguments={
            'map': map_path,
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    return LaunchDescription([
        set_env_gz_resources,
        set_env_pythonpath,
        declare_arg_world,
        declare_agents_file,
        declare_headless,
        declare_record_sim,
        declare_params_file,
        declare_governor_enabled,
        hunav_loader_node,
        ordered_launch_event,
        ordered_launch_event2,
        hunav_manager_node,
        proxemic_governor_node,
        reaction_env_node,
        bridge,
        static_tf_lidar,
        static_tf_footprint,
        nav2,
    ])
