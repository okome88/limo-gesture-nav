import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
import yaml


def include(package, filename, args):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=args.items())


def stop_on_bridge_exit(_event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason='The LIMO ROS 1 sensor bridge exited'))]


def lifecycle_manager(name, use_sim_time, node_names):
    return Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
        output='screen', parameters=[{'autostart': True, 'use_sim_time': use_sim_time,
                                      'node_names': node_names}],
    )


def navigation_nodes(params_file, use_sim_time, scan_topic, exploration_tree=None):
    # Explicit per-node remaps keep Nav2's final output away from the base in both releases.
    humble = os.environ.get('ROS_DISTRO') == 'humble'
    separator = '/' if humble else '::'
    bt_params = {}
    if humble:
        defaults = Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'
        with defaults.open(encoding='utf-8') as stream:
            bt_params['plugin_lib_names'] = (
                yaml.safe_load(stream)['bt_navigator']['ros__parameters']['plugin_lib_names']
            )
    behavior_types = {
        'spin': 'Spin', 'backup': 'BackUp', 'drive_on_heading': 'DriveOnHeading', 'wait': 'Wait',
        'assisted_teleop': 'AssistedTeleop',
    }
    behavior_params = {
        'behavior_plugins': list(behavior_types),
        **{f'{name}.plugin': f'nav2_behaviors{separator}{kind}'
           for name, kind in behavior_types.items()},
    }
    if humble:
        behavior_params['global_frame'] = 'odom'
    controller_output = [('cmd_vel', '/limo/nav/cmd_vel_unsmoothed')]
    specs = [
        ('nav2_controller', 'controller_server', {}, controller_output),
        ('nav2_smoother', 'smoother_server', {
            'smoother_plugins': ['simple_smoother'],
            'simple_smoother.plugin': 'nav2_smoother::SimpleSmoother',
        }, []),
        ('nav2_planner', 'planner_server', {
            'GridBased.plugin': f'nav2_navfn_planner{separator}NavfnPlanner',
        }, []),
        ('nav2_behaviors', 'behavior_server', behavior_params, controller_output),
        ('nav2_bt_navigator', 'bt_navigator', bt_params, []),
        ('nav2_waypoint_follower', 'waypoint_follower', {}, []),
        ('nav2_velocity_smoother', 'velocity_smoother', {}, controller_output + [
            ('cmd_vel_smoothed', '/cmd_vel_nav_raw'),
        ]),
    ]
    if exploration_tree:
        bt_params['default_nav_to_pose_bt_xml'] = str(exploration_tree)
        # BackUp shares the normal smoother and watchdog. Forward goals are gated separately.
        specs[0][2].update({
            'FollowPath.plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'FollowPath.desired_linear_vel': .072,
            'FollowPath.lookahead_dist': .31,
            'FollowPath.use_rotate_to_heading': True,
            'FollowPath.rotate_to_heading_min_angle': .56,
            'FollowPath.rotate_to_heading_angular_vel': .31,
            'FollowPath.allow_reversing': False,
            'FollowPath.use_collision_detection': True,
            'goal_checker.xy_goal_tolerance': .12,
            'goal_checker.yaw_goal_tolerance': .28,
        })
        specs[-1][2].update({
            'min_velocity': [-0.04, 0.0, -0.32],
            'max_velocity': [0.075, 0.0, 0.32],
            'max_accel': [.21, 0.0, .7],
            'max_decel': [-.35, 0.0, -.7],
        })
    nodes = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=[params_file, {'use_sim_time': use_sim_time, **overrides}],
             remappings=remaps + [('/scan', scan_topic)])
        for package, name, overrides, remaps in specs
    ]
    nodes.append(lifecycle_manager(
        'lifecycle_manager_navigation', use_sim_time, [name for _, name, _, _ in specs],
    ))
    return nodes


def bringup(context, share):
    def setting(name):
        return LaunchConfiguration(name).perform(context)

    mode = setting('mode')
    motion = setting('enable_motion') == 'true'
    use_sim_time = setting('use_sim_time') == 'true'
    external_gesture = setting('external_gesture') == 'true'
    map_file = setting('map')
    model_path = setting('model_path')
    waypoints = setting('waypoints')
    exploration = setting('exploration') == 'true'
    mapping_goals = setting('mapping_goals') == 'true' or exploration
    relocalization = setting('relocalization') == 'true' or (exploration and mode == 'localization')
    turn_return = exploration and setting('turn_return') == 'true'
    scan_topic = setting('scan_topic')
    base_port = setting('base_port')
    ros1_target = setting('ros1_target')
    ros1_camera = setting('ros1_camera')
    ros1_control = setting('ros1_control')
    orbbec_model = setting('orbbec_model_path')
    rgbd_params = setting('rgbd_params')
    nav2_params = setting('nav2_params')
    if mode == 'localization' and not Path(map_file).is_file():
        raise ValueError('mode:=localization requires an existing map YAML: map:=/path/to/map.yaml')
    if relocalization and mode != 'localization':
        raise ValueError('Global relocalization requires a saved map in localization mode')
    if model_path and not Path(model_path).is_file():
        raise ValueError('model_path must point to the Hand Landmarker task file')
    if model_path and external_gesture:
        raise ValueError('Choose either model_path or external_gesture')
    camera_required = bool(model_path) or external_gesture
    if motion and (mode == 'preview' or not camera_required or not waypoints):
        raise ValueError('Motion requires SLAM/localization, gesture input, and explicit waypoints')
    if mapping_goals and (mode == 'preview' or not motion):
        raise ValueError('Mapping goals require navigation and explicitly enabled motion')
    if base_port and not base_port.startswith('tty'):
        raise ValueError('base_port is the LIMO device name, e.g. ttylimo or ttyUSB0')
    if ros1_control != 'off' and not ros1_target:
        raise ValueError('ROS 1 chassis control requires ros1_target')
    if ros1_target and (base_port or use_sim_time):
        raise ValueError('The ROS 1 connection uses its remote base and wall time')
    if ros1_control == 'drive' and (not motion or mode == 'preview'):
        raise ValueError('ROS 1 drive requires enable_motion and SLAM or localization')
    if ros1_target and motion and ros1_control != 'drive':
        raise ValueError('Only ros1_control:=drive can enable motion on the remote base')
    if ros1_target and mode != 'preview' and ros1_control == 'off':
        raise ValueError('ROS 1 navigation modes require odometry using verify or drive')
    if orbbec_model and (not ros1_target or ros1_camera == 'orbbec' or not Path(orbbec_model).is_file()):
        raise ValueError('Orbbec RGB recognition requires an SSH target, a separate camera source, and a model file')
    if rgbd_params and (mode != 'slam' or not Path(rgbd_params).is_file()):
        raise ValueError('3D mapping requires mode:=slam and an existing RGB-D parameter file')

    velocity_topic = '/limo/preview/cmd_vel'
    if motion:
        velocity_topic = '/limo/control/cmd_vel' if ros1_target else '/cmd_vel'

    params = {'use_sim_time': use_sim_time}
    nodes = [
        Node(package='limo_gesture_nav', executable='behavior_manager_node', output='screen',
             parameters=[params, {
                 'waypoints_file': waypoints or str(share / 'config/waypoints.yaml'),
                 'require_camera': camera_required, 'require_scan': mode != 'preview',
                 'require_remote_drive': ros1_control == 'drive',
                 'mapping_goals': mapping_goals,
                 'supervised_exploration': exploration,
                 'require_localization': exploration and relocalization,
                 'rear_scan_topic': setting('rear_scan_topic'),
                 'turn_return': turn_return,
             }], remappings=[('/scan', scan_topic)]),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[str(share / 'config/twist_mux.yaml'), params],
             remappings=[('cmd_vel_out', '/cmd_vel_muxed')]),
        Node(package='limo_gesture_nav', executable='velocity_watchdog_node', output='screen',
             parameters=[{'output_topic': velocity_topic}]),
    ]
    if model_path:
        nodes.append(Node(
            package='limo_gesture_nav', executable='gesture_recognizer_node', output='screen',
            parameters=[params, {'model_path': model_path, 'color_topic': setting('color_topic'),
                                'reliable_images': bool(ros1_target),
                                'max_frame_age_sec': 0.65 if ros1_target and ros1_camera == 'realsense'
                                else 0.4,
                                'depth_topic': setting('depth_topic')}],
        ))
    if ros1_target:
        discovery = ('ROS_LOCALHOST_ONLY', '1') if os.environ.get('ROS_DISTRO') == 'humble' else (
            'ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST',
        )
        nodes.insert(0, SetEnvironmentVariable(*discovery))
        nodes.insert(1, SetEnvironmentVariable('ROS_STATIC_PEERS', ''))
        bridge = Node(
            package='limo_gesture_nav', executable='ros1_sensor_bridge_node', output='screen',
            parameters=[{'ssh_target': ros1_target,
                         'camera': ros1_camera,
                         'control_mode': ros1_control,
                         'ssh_control_path': setting('ros1_control_path')}],
            remappings=[('/scan', scan_topic),
                        ('/camera/color/image_raw', setting('color_topic')),
                        ('/camera/depth/image_raw', setting('depth_topic'))],
        )
        nodes.extend([
            RegisterEventHandler(OnProcessExit(target_action=bridge, on_exit=stop_on_bridge_exit)),
            bridge,
        ])
    if orbbec_model:
        nodes.append(Node(package='limo_gesture_nav', executable='orbbec_obstacle_node', output='screen',
                          parameters=[{'model_path': orbbec_model, 'ssh_target': ros1_target,
                                       'ssh_control_path': setting('ros1_control_path')}]))
    if rgbd_params:
        nodes.append(Node(package='limo_gesture_nav', executable='rgbd_map_node', output='screen',
                          parameters=[rgbd_params, params],
                          remappings=[('/camera/color/image_raw', setting('color_topic')),
                                      ('/camera/depth/image_raw', setting('depth_topic'))]))
    if base_port:
        nodes.append(include('limo_base', 'limo_base.launch.py', {'port_name': base_port}))
    if mode == 'slam':
        slam = include('slam_toolbox', 'online_async_launch.py', {
            'slam_params_file': setting('slam_params'), 'use_sim_time': setting('use_sim_time'),
        })
        slam_remaps = [SetRemap(src='/scan', dst=scan_topic)]
        if ros1_target:
            slam_remaps.append(SetRemap(src='/map', dst='/limo/slam/map_raw'))
            nodes.append(Node(package='limo_gesture_nav', executable='slam_map_node',
                              output='screen'))
        nodes.append(GroupAction(slam_remaps + [slam]))
    elif mode == 'localization':
        nodes.extend([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen', parameters=[nav2_params, params,
                                              {'yaml_filename': str(Path(map_file).resolve())}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[nav2_params, params], remappings=[('/scan', scan_topic)]),
            lifecycle_manager('lifecycle_manager_localization', use_sim_time, ['map_server', 'amcl']),
        ])
        if relocalization:
            nodes.append(Node(package='limo_gesture_nav', executable='relocalization_node',
                              output='screen', parameters=[params],
                              remappings=[('/scan', scan_topic)]))
    if mode != 'preview':
        tree = share / 'config/exploration_bt.xml' if exploration else None
        nodes.extend(navigation_nodes(nav2_params, use_sim_time, scan_topic, tree))
    if exploration:
        nodes.append(Node(package='limo_gesture_nav', executable='exploration_node',
                          output='screen', parameters=[params, {'require_localization': relocalization,
                                                               'turn_return': turn_return}],
                          remappings=[('/scan', scan_topic),
                                      ('/limo/exploration/drive_command', velocity_topic)]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('limo_gesture_nav'))
    arguments = [
        DeclareLaunchArgument('mode', default_value='preview',
                              choices=['preview', 'slam', 'localization']),
        DeclareLaunchArgument('enable_motion', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('waypoints', default_value=''),
        DeclareLaunchArgument('mapping_goals', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('relocalization', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('exploration', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('turn_return', default_value='true', choices=['false', 'true'],
                              description='Recover via a surveyed turn and a forward return with Orbbec detection.'),
        DeclareLaunchArgument('rear_scan_topic', default_value='auto',
                              description='Auto checks scan_topic for rear coverage. Set a rear LaserScan topic or leave empty for manual rear confirmation.'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('external_gesture', default_value='false', choices=['false', 'true']),
        DeclareLaunchArgument('orbbec_model_path', default_value='',
                              description='Object detection model for the separate Orbbec RGB stream.'),
        DeclareLaunchArgument('rgbd_params', default_value='',
                              description='Parameter YAML enabling the parallel 3D map.'),
        DeclareLaunchArgument('base_port', default_value=''),
        DeclareLaunchArgument('ros1_target', default_value='',
                              description='SSH target for the LIMO ROS 1 bridge'),
        DeclareLaunchArgument('ros1_control_path', default_value='',
                              description='Optional authenticated SSH connection socket'),
        DeclareLaunchArgument('ros1_camera', default_value='orbbec',
                              choices=['orbbec', 'realsense', 'none']),
        DeclareLaunchArgument('ros1_control', default_value='off',
                              choices=['off', 'verify', 'drive']),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('color_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('nav2_params', default_value=str(share / 'config/nav2_params.yaml')),
        DeclareLaunchArgument('slam_params', default_value=str(share / 'config/slam_params.yaml')),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=bringup, args=[share])])
