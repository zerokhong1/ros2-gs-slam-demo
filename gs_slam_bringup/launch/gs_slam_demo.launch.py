"""
gs_slam_demo.launch.py — Launch file for 3DGS-SLAM perception demo.

Usage:
  # With ORB-SLAM3 live tracking (Option A):
  ros2 launch gs_slam_bringup gs_slam_demo.launch.py \
      dataset_path:=/path/to/tum/rgbd_dataset_freiburg1_desk \
      dataset_type:=tum \
      model_path:=/path/to/point_cloud.ply \
      slam_mode:=live

  # With pose replay fallback (Option B):
  ros2 launch gs_slam_bringup gs_slam_demo.launch.py \
      dataset_path:=/path/to/tum/rgbd_dataset_freiburg1_desk \
      dataset_type:=tum \
      model_path:=/path/to/point_cloud.ply \
      slam_mode:=replay \
      trajectory_path:=/path/to/KeyFrameTrajectory.txt

Author: Cong Thai
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare arguments
    dataset_path_arg = DeclareLaunchArgument(
        'dataset_path', description='Path to TUM or Replica dataset')
    dataset_type_arg = DeclareLaunchArgument(
        'dataset_type', default_value='tum',
        description='Dataset type: tum or replica')
    model_path_arg = DeclareLaunchArgument(
        'model_path', description='Path to pre-trained 3DGS .ply model')
    slam_mode_arg = DeclareLaunchArgument(
        'slam_mode', default_value='replay',
        description='SLAM mode: live (ORB-SLAM3) or replay (pre-computed poses)')
    trajectory_path_arg = DeclareLaunchArgument(
        'trajectory_path', default_value='',
        description='Path to pre-computed trajectory (for replay mode)')
    playback_speed_arg = DeclareLaunchArgument(
        'playback_speed', default_value='1.0',
        description='Playback speed multiplier')
    
    # ORB-SLAM3 paths (configure for crl@tea)
    vocab_path_arg = DeclareLaunchArgument(
        'vocabulary_path',
        default_value=os.path.expanduser(
            '~/ros2_gs_slam_ws/thirdparty/ORB_SLAM3/Vocabulary/ORBvoc.txt'),
        description='Path to ORB-SLAM3 vocabulary')
    settings_path_arg = DeclareLaunchArgument(
        'settings_path',
        default_value=os.path.expanduser(
            '~/ros2_gs_slam_ws/config/TUM_freiburg1.yaml'),
        description='Path to ORB-SLAM3 settings YAML')

    def launch_setup(context):
        slam_mode = LaunchConfiguration('slam_mode').perform(context)
        
        nodes = []
        
        # Node 1: Data publisher (always needed)
        data_publisher = Node(
            package='gs_slam_data',
            executable='data_publisher',
            name='data_publisher',
            parameters=[{
                'dataset_path': LaunchConfiguration('dataset_path'),
                'dataset_type': LaunchConfiguration('dataset_type'),
                'playback_speed': LaunchConfiguration('playback_speed'),
            }],
            output='screen',
        )
        nodes.append(data_publisher)
        
        # Node 2: SLAM tracker (live or replay)
        if slam_mode == 'live':
            slam_node = Node(
                package='gs_slam_tracker',
                executable='orb_slam3_node',
                name='slam_tracker',
                parameters=[{
                    'vocabulary_path': LaunchConfiguration('vocabulary_path'),
                    'settings_path': LaunchConfiguration('settings_path'),
                    'use_viewer': False,
                }],
                output='screen',
            )
        else:
            slam_node = Node(
                package='gs_slam_data',
                executable='pose_replay',
                name='pose_replay',
                parameters=[{
                    'trajectory_path': LaunchConfiguration('trajectory_path'),
                    'trajectory_format': LaunchConfiguration('dataset_type'),
                }],
                output='screen',
            )
        nodes.append(slam_node)
        
        # Node 3: 3DGS renderer
        gs_renderer = Node(
            package='gs_slam_render',
            executable='gs_renderer',
            name='gs_renderer',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
            }],
            output='screen',
        )
        nodes.append(gs_renderer)
        
        # RViz2
        rviz_config = os.path.join(
            os.path.expanduser('~/ros2_gs_slam_ws/src/gs_slam_bringup'),
            'config', 'gs_slam_demo.rviz'
        )
        rviz_node = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
            output='screen',
        )
        nodes.append(rviz_node)
        
        return nodes

    return LaunchDescription([
        dataset_path_arg,
        dataset_type_arg,
        model_path_arg,
        slam_mode_arg,
        trajectory_path_arg,
        playback_speed_arg,
        vocab_path_arg,
        settings_path_arg,
        OpaqueFunction(function=launch_setup),
    ])
