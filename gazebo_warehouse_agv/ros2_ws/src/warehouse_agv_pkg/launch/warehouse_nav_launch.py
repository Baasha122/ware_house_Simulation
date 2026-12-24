import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory


def _find_project_root():
    """Locate gazebo_warehouse_agv regardless of src/ vs install/ (--symlink-install or copied)."""
    for start in (os.path.realpath(__file__), os.path.abspath(__file__), os.getcwd()):
        cur = os.path.dirname(start) if os.path.isfile(start) else start
        for _ in range(8):
            if (
                os.path.isfile(os.path.join(cur, 'models', 'agv_eb300', 'agv_eb300.urdf'))
                and os.path.isfile(os.path.join(cur, 'config', 'ros_gz_bridge.yaml'))
            ):
                return cur
            parent = os.path.dirname(cur)
            if parent == cur:
                break
            cur = parent
    raise FileNotFoundError(
        'Could not locate gazebo_warehouse_agv containing models/agv_eb300/agv_eb300.urdf '
        f'starting from {__file__} (realpath={os.path.realpath(__file__)})'
    )


def generate_launch_description():
    project_root = _find_project_root()
    bridge_cfg = os.path.join(project_root, 'config', 'ros_gz_bridge.yaml')
    slam_cfg = os.path.join(project_root, 'config', 'slam_params.yaml')
    nav2_cfg = os.path.join(project_root, 'config', 'nav2_params.yaml')
    urdf_path = os.path.join(project_root, 'models', 'agv_eb300', 'agv_eb300.urdf')
    meshes_dir = os.path.join(project_root, 'models', 'agv_eb300', 'meshes')
    models_dir = os.path.join(project_root, 'models')
    world_sdf = os.path.join(project_root, 'worlds', 'smart_warehouse.sdf')
    bridge_script = os.path.join(project_root, 'scripts', 'warehouse_mission_bridge.py')

    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    gz_resource_path = f'{models_dir}:{existing_gz_path}' if existing_gz_path else models_dir

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_description = f.read().replace(
            'filename="meshes/', f'filename="file://{meshes_dir}/'
        )

    use_slam = LaunchConfiguration('use_slam')
    use_nav2 = LaunchConfiguration('use_nav2')
    launch_gz = LaunchConfiguration('launch_gz')
    launch_dashboard = LaunchConfiguration('launch_dashboard')
    map_yaml = LaunchConfiguration('map')

    actions = [
        DeclareLaunchArgument('launch_gz', default_value='true', description='Launch Gazebo Harmonic smart_warehouse.sdf automatically'),
        DeclareLaunchArgument('launch_dashboard', default_value='true', description='Launch live mission bridge (:8770) and dashboard server (:8095)'),
        DeclareLaunchArgument('use_slam', default_value='false', description='Run slam_toolbox online async mapping (requires LiDAR)'),
        DeclareLaunchArgument('use_nav2', default_value='false', description='Run Nav2 bringup with saved map'),
        DeclareLaunchArgument('map', default_value='', description='Path to saved warehouse map.yaml when use_nav2=true'),

        # 0. Export Gazebo model resource path & unbuffered Python logs
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),
        SetEnvironmentVariable(name='PYTHONUNBUFFERED', value='1'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_sdf],
            output='screen',
            condition=IfCondition(launch_gz),
        ),
        # 0b. Start live Gazebo <-> Dashboard mission bridge (:8770) & static server (:8095)
        ExecuteProcess(
            cmd=['python3', bridge_script],
            output='screen',
            condition=IfCondition(launch_dashboard),
        ),
        ExecuteProcess(
            cmd=['python3', '-m', 'http.server', '8095', '--directory', project_root],
            output='log',
            condition=IfCondition(launch_dashboard),
        ),

        # 1. Gazebo Harmonic <-> ROS 2 Jazzy bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
            output='screen',
        ),

        # 2. Robot State Publisher (AGV-EB300 TF tree)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
            output='screen',
        ),
    ]

    # 3. SLAM Toolbox (only load share dir when installed so use_slam:=false works anytime)
    try:
        slam_share = get_package_share_directory('slam_toolbox')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_share, 'launch', 'online_async_launch.py')
                ),
                condition=IfCondition(use_slam),
                launch_arguments={
                    'slam_params_file': slam_cfg,
                    'use_sim_time': 'true',
                }.items(),
            )
        )
    except PackageNotFoundError:
        pass

    # 4. Nav2 Bringup (only load share dir when installed)
    try:
        nav2_share = get_package_share_directory('nav2_bringup')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_share, 'launch', 'bringup_launch.py')
                ),
                condition=IfCondition(use_nav2),
                launch_arguments={
                    'map': map_yaml,
                    'params_file': nav2_cfg,
                    'use_sim_time': 'true',
                }.items(),
            )
        )
    except PackageNotFoundError:
        pass

    return LaunchDescription(actions)
