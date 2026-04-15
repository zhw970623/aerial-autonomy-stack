"""Dual-EKF launch: ekf_local + ekf_global + navsat_transform.

Phase-2 primary positioning. Consumes /gps/fix (gps_bridge) and /imu/px4
(imu_bridge), produces /odometry/local, /odometry/global, /odometry/gps, and
tf chain map -> odom -> base_link.

Pitfall #5 (tf double-publish) is guarded by the YAMLs: ekf_local has
world_frame=odom, ekf_global has world_frame=map, navsat_transform has
broadcast_cartesian_transform=false. This launch file does NOT override those.

Launch args:
  use_sim_time (default: False)              — set True under SITL.
  magnetic_declination_radians (default: 0.0) — site-specific override
                                                (RESEARCH Pitfall #6, Open Q #6).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('ekf_launch')
    ekf_local_yaml = os.path.join(pkg_share, 'config', 'ekf_local.yaml')
    ekf_global_yaml = os.path.join(pkg_share, 'config', 'ekf_global.yaml')
    navsat_yaml = os.path.join(pkg_share, 'config', 'navsat_transform.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    magnetic_declination_radians = LaunchConfiguration(
        'magnetic_declination_radians'
    )

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (SITL) clock if true.',
    )
    declare_mag_decl = DeclareLaunchArgument(
        'magnetic_declination_radians',
        default_value='0.0',
        description=(
            'Magnetic declination in radians for the deployment site. '
            'Overrides navsat_transform YAML default (0.0). '
            'See RESEARCH Pitfall #6 — wrong value rotates GPS ENU frame.'
        ),
    )

    ekf_local_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        output='screen',
        parameters=[ekf_local_yaml, {'use_sim_time': use_sim_time}],
        # No remaps: imu0=/imu/px4 resolved via YAML.
    )

    ekf_global_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global',
        output='screen',
        parameters=[ekf_global_yaml, {'use_sim_time': use_sim_time}],
        # No remaps: odom0=/odometry/gps, imu0=/imu/px4 resolved via YAML.
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[
            navsat_yaml,
            {
                'use_sim_time': use_sim_time,
                # Launch-arg override for per-site tuning (Open Q #6).
                'magnetic_declination_radians': magnetic_declination_radians,
            },
        ],
        remappings=[
            # Inputs:
            ('gps/fix', '/gps/fix'),                        # from gps_bridge
            ('imu/data', '/imu/px4'),                       # from imu_bridge
            # navsat_transform needs the global filter's odometry to compute
            # the ENU origin; map to ekf_global's output:
            ('odometry/filtered', '/odometry/global'),
            # Output consumed by ekf_global (odom0):
            ('odometry/gps', '/odometry/gps'),
            # Diagnostic (publish_filtered_gps=true in YAML):
            ('gps/filtered', '/gps/filtered'),
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_mag_decl,
        ekf_local_node,
        ekf_global_node,
        navsat_transform_node,
    ])
