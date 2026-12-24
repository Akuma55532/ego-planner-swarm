"""ROS 2 real-flight entry point. Simulation keeps its own launch files."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('ego_planner'), 'config')
    arguments = [
        DeclareLaunchArgument('sensor_mode', default_value='only-lidar',
                              choices=['only-lidar', 'only-d435', 'lidar-d435']),
        DeclareLaunchArgument('use_drone_detect', default_value='auto',
                              choices=['auto', 'true', 'false']),
    ]
    defaults = {}
    for group in ('common', 'lidar', 'd435', 'extrinsics', 'swarm'):
        with open(os.path.join(config, group + '.yaml'), encoding='utf-8') as stream:
            defaults.update(yaml.safe_load(stream))
    for i, xyz in enumerate(((0, 0, 0), (10, 10, 0), (20, 20, 1), (-10, -10, 1), (30, 30, 1))):
        for axis, value in zip('xyz', xyz):
            defaults[f'point{i}_{axis}'] = float(value)
    for key, value in defaults.items():
        default = str(value).lower() if isinstance(value, bool) else str(value)
        arguments.append(DeclareLaunchArgument(key, default_value=default))
    return LaunchDescription([*arguments, OpaqueFunction(function=launch_nodes)])


def launch_nodes(context):
    mode = LaunchConfiguration('sensor_mode').perform(context)
    depth_map = mode == 'only-d435'
    detect = LaunchConfiguration('use_drone_detect').perform(context)
    if mode == 'only-lidar' and detect == 'true':
        raise RuntimeError('only-lidar has no camera. Select lidar-d435 for drone detection.')
    use_detector = mode != 'only-lidar' and detect != 'false'
    launch_dir = os.path.join(get_package_share_directory('ego_planner'), 'launch')
    map_inputs = [
        ('grid_map/depth', LaunchConfiguration('depth_topic')),
        ('grid_map/camera_info', LaunchConfiguration('camera_info_topic')),
    ] if depth_map else [
        ('grid_map/cloud', LaunchConfiguration('cloud_topic')),
        ('grid_map/cloud_body', LaunchConfiguration('cloud_topic_body')),
    ]
    drone_id = LaunchConfiguration('drone_id')
    odometry_topic = LaunchConfiguration('odom_topic')

    def number(key):
        return ParameterValue(LaunchConfiguration(key), value_type=float)

    mount_keys = ('camera_x', 'camera_y', 'camera_z', 'camera_roll', 'camera_pitch', 'camera_yaw')
    map_prefix = 'd435_' if depth_map else 'lidar_'
    ego_planner_node = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name=['drone_', drone_id, '_ego_planner_node'],
        output='screen',
        remappings=[
            ('odom_world', odometry_topic),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('planning/data_display', ['drone_', drone_id, '_planning/data_display']),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline2'),

            ('goal_point', ['drone_', drone_id, '_plan_vis/goal_point']),
            ('global_list', ['drone_', drone_id, '_plan_vis/global_list']),
            ('init_list', ['drone_', drone_id, '_plan_vis/init_list']),
            ('optimal_list', ['drone_', drone_id, '_plan_vis/optimal_list']),
            ('a_star_list', ['drone_', drone_id, '_plan_vis/a_star_list']),

            # 建图与规划共用同一路里程计；机载传感器话题不拼接无人机编号。
            ('grid_map/odom', odometry_topic),
            *map_inputs,
            ('grid_map/occupancy', ['drone_', drone_id, '_grid/grid_map/occupancy']),
            ('grid_map/occupancy_inflate', ['drone_', drone_id, '_grid/grid_map/occupancy_inflate']),
        ],
        parameters=[{
            'fsm/goal_height': number('goal_height'),
            'grid_map/d435': depth_map,
            'grid_map/lidar': not depth_map,
            'fsm/flight_type': ParameterValue(LaunchConfiguration('flight_type'), value_type=int),
            'fsm/waypoint_num': ParameterValue(LaunchConfiguration('point_num'), value_type=int),
            **{f'fsm/waypoint{i}_{axis}': number(f'point{i}_{axis}')
               for i in range(5) for axis in 'xyz'},
            'fsm/thresh_replan_time': 1.0,
            'fsm/thresh_no_replan_meter': 1.0,
            'fsm/planning_horizon': number('planning_horizon'),
            'fsm/planning_horizen_time': 3.0,
            'fsm/emergency_time': 1.0,
            'fsm/realworld_experiment': False,
            'fsm/fail_safe': True,

            'grid_map/resolution': number('resolution'),
            'grid_map/map_size_x': number('map_size_x'),
            'grid_map/map_size_y': number('map_size_y'),
            'grid_map/map_size_z': number('map_size_z'),
            'grid_map/map_offset_x': number('map_offset_x'),
            'grid_map/map_offset_y': number('map_offset_y'),
            'grid_map/map_offset_z': number('map_offset_z'),
            'grid_map/local_update_range_x': number(map_prefix + 'local_update_range_x'),
            'grid_map/local_update_range_y': number(map_prefix + 'local_update_range_y'),
            'grid_map/local_update_range_z': number(map_prefix + 'local_update_range_z'),
            'grid_map/obstacles_inflation': number('obstacles_inflation'),
            'grid_map/local_map_margin': 10,
            'grid_map/ground_height': number('ground_height'),
            'grid_map/use_depth_filter': True,
            'grid_map/depth_filter_tolerance': 0.15,
            'grid_map/depth_filter_maxdist': number('depth_filter_maxdist') if depth_map else 5.0,
            'grid_map/depth_filter_mindist': number('depth_filter_mindist') if depth_map else 0.2,
            'grid_map/depth_filter_margin': 2,
            'grid_map/k_depth_scaling_factor': 1000.0,
            'grid_map/skip_pixel': 2,
            'grid_map/p_hit': 0.65,
            'grid_map/p_miss': 0.35,
            'grid_map/p_min': 0.12,
            'grid_map/p_max': 0.90,
            'grid_map/p_occ': 0.80,
            'grid_map/min_ray_length': 0.3,
            'grid_map/max_ray_length': number('depth_filter_maxdist') if depth_map else 5.0,
            'grid_map/virtual_ceil_height': number('virtual_ceil_height'),
            'grid_map/visualization_truncate_height': 2.5,
            'grid_map/show_occ_time': False,
            'grid_map/pose_type': 2,
            'grid_map/frame_id': "world",
            'manager/max_vel': number('max_vel'),
            'manager/max_acc': number('max_acc'),
            'manager/max_jerk': 4.0,
            'manager/control_points_distance': 0.4,
            'manager/feasibility_tolerance': 0.05,
            'manager/planning_horizon': number('planning_horizon'),
            'manager/use_distinctive_trajs': ParameterValue(
                LaunchConfiguration('use_distinctive_trajs'), value_type=bool),
            'manager/drone_id': ParameterValue(drone_id, value_type=int),
            'optimization/lambda_smooth': 1.0,
            'optimization/lambda_collision': 0.5,
            'optimization/lambda_feasibility': 0.1,
            'optimization/lambda_fitness': 1.0,
            'optimization/dist0': 0.5,
            'optimization/swarm_clearance': 0.5,
            'optimization/max_vel': number('max_vel'),
            'optimization/max_acc': number('max_acc'),
            'bspline/limit_vel': number('max_vel'),
            'bspline/limit_acc': number('max_acc'),
            'bspline/limit_ratio': 1.1,
            'prediction/obj_num': ParameterValue(LaunchConfiguration('obj_num'), value_type=int),
            'prediction/lambda': 1.0,
            'prediction/predict_rate': 1.0,
            **({f'grid_map/{key}': number(key) for key in
                ('fx', 'fy', 'cx', 'cy', *mount_keys)} if depth_map else {}),
        }],
    )

    trajectory_server = Node(
        package='ego_planner', executable='traj_server',
        name=['drone_', drone_id, '_traj_server'], output='screen',
        remappings=[
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('position_cmd', LaunchConfiguration('pos_cmd_topic')),
        ],
        parameters=[{'traj_server/time_forward': 1.0}],
    )

    waypoint_generator_node = Node(
        package='waypoint_generator',
        executable='waypoint_generator',
        name='waypoint_generator',
        output='screen',
        parameters=[
            {'waypoint_type': 'manual-lonely-waypoint'}
        ],
        remappings=[
            ('odom', LaunchConfiguration('odom_topic')),
            ('goal', '/move_base_simple/goal'),
            ('traj_start_trigger', '/traj_start_trigger'),
        ]
    )

    bridge_node = Node(
        package='rosmsg_tcp_bridge',
        executable='bridge_node',
        name=['drone_', drone_id, '_bridge_node'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_bridge')),
        parameters=[
            {'real_multicast': True},
            {'next_drone_ip': ParameterValue(LaunchConfiguration('next_drone_ip'), value_type=str)},
            {'local_ip': LaunchConfiguration('local_ip')},
            {'multicast_ip': LaunchConfiguration('multicast_ip')},
            {'drone_id': ParameterValue(drone_id, value_type=int)},
            {'odom_max_freq': number('odom_max_freq')},
            {'udp_port': ParameterValue(LaunchConfiguration('udp_port'), value_type=int)}
        ],
        remappings=[
            ('position_cmd', LaunchConfiguration('pos_cmd_topic')),
            ('planning/bspline', ['drone_', drone_id, '_planning/bspline']),
            ('my_odom', LaunchConfiguration('odom_topic'))
        ]
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', os.path.join(launch_dir, 'd435.rviz' if depth_map else 'super_lio.rviz')],
        remappings=[
            ('/odom_global_001', LaunchConfiguration('odom_topic')),
            ('/camera/depth/image_rect_raw', LaunchConfiguration('depth_topic')),
            ('/lio/cloud_world', LaunchConfiguration('cloud_topic')),
            ('/local_map', ['drone_', drone_id, '_grid/grid_map/occupancy']),
            ('/local_obstacles', ['drone_', drone_id, '_grid/grid_map/occupancy_inflate']),
            ('/planned_path', ['drone_', drone_id, '_plan_vis/optimal_list']),
        ],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    nodes = [ego_planner_node, trajectory_server, waypoint_generator_node, bridge_node, rviz]
    if use_detector:
        config = os.path.join(get_package_share_directory('drone_detect'), 'config')
        nodes.append(Node(
            package='drone_detect', executable='drone_detect', name='drone_detect',
            output='screen',
            parameters=[
                os.path.join(config, 'camera.yaml'),
                os.path.join(config, 'default.yaml'),
                {'my_id': ParameterValue(drone_id, value_type=int),
                 **{key: number(key) for key in mount_keys}},
            ],
            remappings=[
                ('odometry', odometry_topic),
                ('depth', LaunchConfiguration('depth_topic')),
            ],
        ))
    return nodes
