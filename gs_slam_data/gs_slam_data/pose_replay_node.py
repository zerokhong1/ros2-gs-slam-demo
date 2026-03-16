#!/usr/bin/env python3
"""
pose_replay_node.py — FALLBACK: Replays pre-computed poses from Photo-SLAM output.

Use this if ORB-SLAM3 C++ wrapper fails to build by T3 21:00 deadline.
Same interface as orb_slam3_node: publishes /slam/pose, /slam/path, /tf.

Reads poses from:
  - TUM format: groundtruth.txt or KeyFrameTrajectory.txt
  - Replica format: traj.txt (4×4 matrices)

Author: Cong Thai
"""

import os
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation


class PoseReplayNode(Node):
    def __init__(self):
        super().__init__('pose_replay')
        
        # Parameters
        self.declare_parameter('trajectory_path', '')
        self.declare_parameter('trajectory_format', 'tum')  # 'tum' or 'replica'
        
        traj_path = self.get_parameter('trajectory_path').value
        traj_format = self.get_parameter('trajectory_format').value
        
        if not traj_path or not os.path.exists(traj_path):
            self.get_logger().error(f'Invalid trajectory_path: {traj_path}')
            sys.exit(1)
        
        # Load trajectory
        if traj_format == 'tum':
            self.poses = self._load_tum_trajectory(traj_path)
        elif traj_format == 'replica':
            self.poses = self._load_replica_trajectory(traj_path)
        else:
            self.get_logger().error(f'Unknown format: {traj_format}')
            sys.exit(1)
        
        self.get_logger().info(f'Loaded {len(self.poses)} poses from {traj_path}')
        
        # Publishers (same interface as orb_slam3_node)
        self.pose_pub = self.create_publisher(PoseStamped, '/slam/pose', 10)
        self.path_pub = self.create_publisher(Path, '/slam/path', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribe to RGB to sync pose publishing with data
        self.rgb_sub = self.create_subscription(
            Image, '/camera/rgb', self._rgb_callback, 10)
        
        self.pose_idx = 0
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'world'
    
    def _load_tum_trajectory(self, path):
        """Load TUM format: timestamp tx ty tz qx qy qz qw"""
        poses = []
        with open(path, 'r') as f:
            for line in f:
                line = line.strip()
                if line.startswith('#') or not line:
                    continue
                parts = line.split()
                if len(parts) >= 8:
                    poses.append({
                        'timestamp': float(parts[0]),
                        'tx': float(parts[1]),
                        'ty': float(parts[2]),
                        'tz': float(parts[3]),
                        'qx': float(parts[4]),
                        'qy': float(parts[5]),
                        'qz': float(parts[6]),
                        'qw': float(parts[7]),
                    })
        return poses
    
    def _load_replica_trajectory(self, path):
        """Load Replica format: 4×4 transformation matrix per frame."""
        poses = []
        with open(path, 'r') as f:
            lines = [l.strip() for l in f if l.strip()]
        
        for i in range(0, len(lines), 4):
            if i + 3 >= len(lines):
                break
            mat = np.array([
                [float(x) for x in lines[i].split()],
                [float(x) for x in lines[i+1].split()],
                [float(x) for x in lines[i+2].split()],
                [float(x) for x in lines[i+3].split()],
            ])
            
            r = Rotation.from_matrix(mat[:3, :3])
            q = r.as_quat()  # [qx, qy, qz, qw]
            t = mat[:3, 3]
            
            poses.append({
                'timestamp': (i // 4) / 30.0,
                'tx': t[0], 'ty': t[1], 'tz': t[2],
                'qx': q[0], 'qy': q[1], 'qz': q[2], 'qw': q[3],
            })
        
        return poses
    
    def _rgb_callback(self, msg):
        """On each RGB frame, publish the corresponding pose."""
        if self.pose_idx >= len(self.poses):
            return
        
        p = self.poses[self.pose_idx]
        stamp = msg.header.stamp
        
        # PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header.stamp = stamp
        pose_msg.header.frame_id = 'world'
        pose_msg.pose.position.x = p['tx']
        pose_msg.pose.position.y = p['ty']
        pose_msg.pose.position.z = p['tz']
        pose_msg.pose.orientation.x = p['qx']
        pose_msg.pose.orientation.y = p['qy']
        pose_msg.pose.orientation.z = p['qz']
        pose_msg.pose.orientation.w = p['qw']
        self.pose_pub.publish(pose_msg)
        
        # Path
        self.path_msg.header.stamp = stamp
        self.path_msg.poses.append(pose_msg)
        self.path_pub.publish(self.path_msg)
        
        # TF
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = 'world'
        tf_msg.child_frame_id = 'camera_optical_frame'
        tf_msg.transform.translation.x = p['tx']
        tf_msg.transform.translation.y = p['ty']
        tf_msg.transform.translation.z = p['tz']
        tf_msg.transform.rotation.x = p['qx']
        tf_msg.transform.rotation.y = p['qy']
        tf_msg.transform.rotation.z = p['qz']
        tf_msg.transform.rotation.w = p['qw']
        self.tf_broadcaster.sendTransform(tf_msg)
        
        if self.pose_idx % 50 == 0:
            self.get_logger().info(
                f'Pose {self.pose_idx}/{len(self.poses)} | '
                f'[{p["tx"]:.3f}, {p["ty"]:.3f}, {p["tz"]:.3f}]'
            )
        
        self.pose_idx += 1


def main(args=None):
    rclpy.init(args=args)
    node = PoseReplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
