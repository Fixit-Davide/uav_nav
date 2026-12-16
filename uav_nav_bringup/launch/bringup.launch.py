"""UAV navigation servers: map, perception, planner, controller, behavior, navigator + their
lifecycle manager.

use_composition:=true (default) loads the servers into one component container with
intra-process comms, so the map server's voxel_map snapshots reach the other servers without
being copied or serialized. use_composition:=false runs each server in its own process (they
then rebuild the map from the uav_nav_msgs/VoxelMapUpdate change stream), useful to debug or
restart one server alone.

perception:=true (default) runs the perception node: the map server maps its static_points
(the lidar scan without the moving objects) instead of the raw scan, and the moving objects go
to the planner, controller and behavior server. perception:=false maps the raw scan.

depth_camera:=true (default) adds the front depth camera: the perception node makes a cloud of
every depth_camera.stride-th pixel from the depth image itself (depth_in_perception:=true, the
default; false: depth_image_proc in a container of its own, mapping.launch.py, sends the full
cloud), removes the moving objects from it as well and passes it on in static_points, so the
map server maps both sensors (with perception:=false, the map server takes depth_image_proc's
cloud directly).

localization:=true runs the lidar-inertial odometry DLIO (direct_lidar_inertial_odometry, on the
lidar and PX4's IMU) and uav_localization's bridge, which sends its pose to PX4 as vision
odometry, for flight without GPS: PX4 must fuse it (config/px4/gps_denied_params.txt; in SITL GPS_DENIED=1
run_px4_sitl.sh). The stack's own frames still come from PX4's estimate (drone_pose).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml

# (package, component plugin, executable, node name), in lifecycle start-up order.
SERVERS = [
    ('uav_map_server', 'uav_map_server::MapServer', 'map_server', 'map_server'),
    ('uav_perception', 'uav_perception::PerceptionNode', 'perception', 'perception'),
    ('uav_planner_server', 'uav_planner_server::PlannerServer', 'planner_server', 'planner_server'),
    ('uav_controller_server', 'uav_controller_server::ControllerServer', 'controller_server',
     'controller_server'),
    ('uav_behavior_server', 'uav_behavior_server::BehaviorServer', 'behavior_server',
     'behavior_server'),
    ('uav_navigator', 'uav_navigator::Navigator', 'navigator', 'navigator'),
]
# Servers that read the map: in separate processes they rebuild it from the change stream.
MAP_READERS = {'perception', 'planner_server', 'controller_server', 'behavior_server'}


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1', 'yes')


def launch_servers(context, params, use_sim_time):
    """The servers (composed or not) and their lifecycle manager, for perception:=true|false."""
    perception = is_true(context, 'perception')
    servers = [s for s in SERVERS if perception or s[3] != 'perception']
    server_params = [params, {'use_sim_time': use_sim_time}]
    depth_cloud = LaunchConfiguration('depth_cloud_topic').perform(context)
    depth = is_true(context, 'depth_camera')
    # The perception node makes the depth cloud from the image itself (depth_in_perception):
    # no depth_image_proc container, no full-size cloud between the two.
    in_perception = depth and perception and is_true(context, 'depth_in_perception')

    def own_params(name):
        # topics.extra_clouds and depth_camera.image/info are not in nav.yaml: a node's own
        # section there would beat these.
        if in_perception and name == 'perception':
            return [{'depth_camera.image': LaunchConfiguration('depth_image').perform(context),
                     'depth_camera.info': LaunchConfiguration('depth_camera_info').perform(context),
                     # for RViz's depth camera display, published only while subscribed
                     'depth_camera.cloud': depth_cloud}]
        if depth and name == 'perception':
            return [{'topics.extra_clouds': [depth_cloud]}]
        if depth and not perception and name == 'map_server':
            return [{'topics.extra_clouds': [depth_cloud]}]
        return []
    log_args = ['--ros-args', '--log-level', LaunchConfiguration('log_level')]

    def remappings(name):
        # The map server maps the perception's static scan instead of the raw one.
        if perception and name == 'map_server':
            return [('/lidar/points', '/static_points')]
        return []

    actions = []
    if is_true(context, 'use_composition'):
        actions.append(ComposableNodeContainer(
            name='nav_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            # One executor thread per server: a planner solve or a map insert never delays
            # the controller's setpoint stream.
            arguments=['--executor-type', 'single-threaded', '--isolated'] + log_args,
            output='screen',
            composable_node_descriptions=[
                ComposableNode(package=pkg, plugin=plugin, name=name,
                               parameters=server_params + own_params(name),
                               remappings=remappings(name),
                               extra_arguments=[{'use_intra_process_comms': True}])
                for pkg, plugin, _, name in servers
            ],
        ))
    else:
        # Separate processes: the map readers rebuild the map from the change stream
        # (voxel_map_updates) instead of receiving the whole map with every scan.
        actions += [
            Node(package=pkg, executable=exe, name=name, output='screen',
                 parameters=server_params + own_params(name) + (
                     [{'map_source': 'updates'}] if name in MAP_READERS else []),
                 remappings=remappings(name), arguments=log_args)
            for pkg, _, exe, name in servers
        ]
    actions.append(Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[params, {
            'use_sim_time': use_sim_time,
            'autostart': ParameterValue(LaunchConfiguration('autostart'), value_type=bool),
            'node_names': [name for _, _, _, name in servers],
        }],
    ))
    return actions


def launch_localization(context, params, use_sim_time):
    """localization:=true: DLIO and the bridge to PX4, in a container of their own.

    One process, intra-process comms: the IMU (250 Hz, out of the bridge) and DLIO's odometry
    pass between them as the published object, no serialization or copy. Multi-threaded: DLIO
    takes its IMU while it registers a scan (single-threaded, the IMU waited behind each scan).
    Not in nav_container (single-threaded per server). The lidar cloud still comes from another
    process (gz_sensor_bridge, or the lidar's driver): serialized whatever the subscriber's
    type; a driver loaded into this container would hand it over without a copy too.
    use_composition:=false: one process each.
    """
    if not is_true(context, 'localization'):
        return []
    dlio_params = [os.path.join(get_package_share_directory('uav_nav_bringup'), 'config', 'dlio.yaml'),
                   {'use_sim_time': use_sim_time}]
    dlio_remaps = [('pointcloud', LaunchConfiguration('cloud_topic').perform(context)),
                   ('imu', '/px4_vision_bridge/imu'),
                   ('odom', '/dlio/odom_node/odom'),
                   ('pose', '/dlio/odom_node/pose'),
                   ('path', '/dlio/odom_node/path'),
                   ('kf_pose', '/dlio/odom_node/keyframes'),
                   ('kf_cloud', '/dlio/odom_node/pointcloud/keyframe'),
                   ('deskewed', '/dlio/odom_node/pointcloud/deskewed')]
    bridge_params = [params, {'use_sim_time': use_sim_time}]
    log_args = ['--ros-args', '--log-level', LaunchConfiguration('log_level')]
    if is_true(context, 'use_composition'):
        # 4 executor threads (DLIO's scans and IMU, the bridge), 4 OpenMP threads for DLIO's
        # registration. By default each of the executor's 24 threads (one per core) that entered
        # DLIO's OpenMP code started a team of 24: 589 threads in the container.
        threads = LaunchConfiguration('localization_threads').perform(context)
        return [ComposableNodeContainer(
            name='localization_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            arguments=['--executor-type', 'multi-threaded'] + log_args + ['-p', f'thread_num:={threads}'],
            additional_env={'OMP_NUM_THREADS': threads},
            output='screen',
            composable_node_descriptions=[
                ComposableNode(package='direct_lidar_inertial_odometry', plugin='dlio::OdomNode',
                               name='dlio_odom_node', parameters=dlio_params, remappings=dlio_remaps,
                               extra_arguments=[{'use_intra_process_comms': True}]),
                ComposableNode(package='uav_localization', plugin='uav_localization::Px4VisionBridge',
                               name='px4_vision_bridge', parameters=bridge_params,
                               extra_arguments=[{'use_intra_process_comms': True}]),
            ],
        )]
    return [
        Node(package='direct_lidar_inertial_odometry', executable='dlio_odom_node',
             name='dlio_odom_node', output='screen', parameters=dlio_params, remappings=dlio_remaps,
             additional_env={'OMP_NUM_THREADS': LaunchConfiguration('localization_threads').perform(context)}),
        Node(package='uav_localization', executable='px4_vision_bridge', name='px4_vision_bridge',
             output='screen', parameters=bridge_params, arguments=log_args),
    ]


def generate_launch_description():
    share = get_package_share_directory('uav_nav_bringup')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    # auto_arm sits in the controller's own section of the params file, and a node's own
    # section beats any override passed as a dict or with -p (both land under /**): rewrite it
    # in the file instead, the way Nav2's bringup does.
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'auto_arm': LaunchConfiguration('auto_arm')},
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'nav.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('auto_arm', default_value='false',
                              description='Let the controller switch PX4 to OFFBOARD and arm'),
        DeclareLaunchArgument('use_composition', default_value='true',
                              description='One container, zero-copy intra-process map'),
        DeclareLaunchArgument('perception', default_value='true',
                              description='Track moving objects; map only the static scan'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Configure and activate the servers at start-up'),
        DeclareLaunchArgument('mapping', default_value='true',
                              description='Also start drone_pose, the sensor frames and the '
                              'depth cloud (mapping.launch.py)'),
        DeclareLaunchArgument('gz_bridge', default_value='false',
                              description='Bridge the Gazebo lidar, depth camera and /clock (SITL)'),
        DeclareLaunchArgument('depth_camera', default_value='true',
                              description='Map and check the front depth camera cloud too'),
        DeclareLaunchArgument('depth_cloud_topic', default_value='/depth_camera/points'),
        DeclareLaunchArgument('depth_image', default_value='/depth_camera/image',
                              description='Depth image (32FC1 m or 16UC1 mm)'),
        DeclareLaunchArgument('depth_camera_info', default_value='/depth_camera/camera_info'),
        DeclareLaunchArgument('depth_in_perception', default_value='true',
                              description='With perception, the perception node makes the depth '
                              'cloud from the image (false: depth_image_proc in its own container)'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz2 with the navigation view (config/nav.rviz)'),
        DeclareLaunchArgument('cloud_topic', default_value='/lidar/points',
                              description='The lidar cloud (DLIO; mapping.launch.py)'),
        DeclareLaunchArgument('localization', default_value='false',
                              description='Run the lidar-inertial odometry (DLIO) and feed it to PX4 '
                              '(vision odometry: flight without GPS)'),
        DeclareLaunchArgument('localization_threads', default_value='4',
                              description='Executor and OpenMP threads of the localization container'),
        DeclareLaunchArgument('log_level', default_value='info'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py')),
            condition=IfCondition(LaunchConfiguration('mapping')),
            launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'gz_bridge': LaunchConfiguration('gz_bridge'),
                              'cloud_topic': LaunchConfiguration('cloud_topic'),
                              'depth_camera': LaunchConfiguration('depth_camera'),
                              'depth_cloud_topic': LaunchConfiguration('depth_cloud_topic'),
                              'depth_image': LaunchConfiguration('depth_image'),
                              'depth_camera_info': LaunchConfiguration('depth_camera_info'),
                              # depth_image_proc only where the perception does not do it
                              'depth_cloud': PythonExpression([
                                  "'false' if '", LaunchConfiguration('perception'),
                                  "'.lower() in ('true', '1', 'yes') and '",
                                  LaunchConfiguration('depth_in_perception'),
                                  "'.lower() in ('true', '1', 'yes') else 'true'"])}.items(),
        ),

        OpaqueFunction(function=launch_servers, args=[params, use_sim_time]),

        OpaqueFunction(function=launch_localization, args=[params, use_sim_time]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(share, 'config', 'nav.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
