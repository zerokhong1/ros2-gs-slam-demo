#!/usr/bin/env python3
"""
data_publisher_node.py — Publishes RGB-D data from TUM/Replica datasets as ROS2 topics.

Supports two modes:
  - TUM RGB-D: reads association file, publishes at original timestamps
  - Replica: reads rendered frames, publishes at fixed rate

Published topics:
  /camera/rgb       (sensor_msgs/Image)
  /camera/depth     (sensor_msgs/Image)
  /camera/info      (sensor_msgs/CameraInfo)

Author: Cong Thai
"""

import os
import sys
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
from builtin_interfaces.msg import Time


class DataPublisherNode(Node):
    def __init__(self):
        super().__init__('data_publisher')
        
        # Parameters
        self.declare_parameter('dataset_path', '')
        self.declare_parameter('dataset_type', 'tum')  # 'tum' or 'replica'
        self.declare_parameter('publish_rate', 30.0)     # Hz, for Replica
        self.declare_parameter('playback_speed', 1.0)    # Playback speed multiplier
        
        self.dataset_path = self.get_parameter('dataset_path').value
        self.dataset_type = self.get_parameter('dataset_type').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.playback_speed = self.get_parameter('playback_speed').value
        
        if not self.dataset_path or not os.path.isdir(self.dataset_path):
            self.get_logger().error(f'Invalid dataset_path: {self.dataset_path}')
            sys.exit(1)
        
        # Publishers
        self.rgb_pub = self.create_publisher(Image, '/camera/rgb', 10)
        self.depth_pub = self.create_publisher(Image, '/camera/depth', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/info', 10)
        
        self.bridge = CvBridge()
        
        # Load dataset
        if self.dataset_type == 'tum':
            self.frames = self._load_tum_dataset()
            self.camera_info = self._tum_camera_info()
        elif self.dataset_type == 'replica':
            self.frames = self._load_replica_dataset()
            self.camera_info = self._replica_camera_info()
        else:
            self.get_logger().error(f'Unknown dataset_type: {self.dataset_type}')
            sys.exit(1)
        
        self.get_logger().info(
            f'Loaded {len(self.frames)} frames from {self.dataset_type} dataset'
        )
        
        self.frame_idx = 0
        
        # Timer for publishing
        if self.dataset_type == 'replica':
            period = 1.0 / self.publish_rate
        else:
            # TUM: use first frame interval, scaled by playback speed
            period = 1.0 / (30.0 * self.playback_speed)
        
        self.timer = self.create_timer(period, self._publish_frame)
    
    # -------------------------------------------------------------------------
    # TUM RGB-D dataset loader
    # -------------------------------------------------------------------------
    def _load_tum_dataset(self):
        """Load TUM dataset using association file or by matching timestamps."""
        assoc_file = os.path.join(self.dataset_path, 'association.txt')
        
        if os.path.exists(assoc_file):
            return self._load_tum_from_association(assoc_file)
        
        # Fallback: match rgb.txt and depth.txt by closest timestamp
        return self._load_tum_by_matching()
    
    def _load_tum_from_association(self, assoc_file):
        frames = []
        with open(assoc_file, 'r') as f:
            for line in f:
                line = line.strip()
                if line.startswith('#') or not line:
                    continue
                parts = line.split()
                if len(parts) >= 4:
                    frames.append({
                        'timestamp': float(parts[0]),
                        'rgb_path': os.path.join(self.dataset_path, parts[1]),
                        'depth_path': os.path.join(self.dataset_path, parts[3]),
                    })
        return frames
    
    def _load_tum_by_matching(self):
        """Match RGB and depth frames by closest timestamps."""
        def read_file_list(filename):
            file_list = {}
            filepath = os.path.join(self.dataset_path, filename)
            if not os.path.exists(filepath):
                return file_list
            with open(filepath, 'r') as f:
                for line in f:
                    line = line.strip()
                    if line.startswith('#') or not line:
                        continue
                    parts = line.split()
                    if len(parts) >= 2:
                        file_list[float(parts[0])] = parts[1]
            return file_list
        
        rgb_list = read_file_list('rgb.txt')
        depth_list = read_file_list('depth.txt')
        
        frames = []
        depth_times = sorted(depth_list.keys())
        
        for rgb_ts in sorted(rgb_list.keys()):
            # Find closest depth timestamp
            closest_depth_ts = min(depth_times, key=lambda t: abs(t - rgb_ts))
            if abs(closest_depth_ts - rgb_ts) < 0.02:  # 20ms threshold
                frames.append({
                    'timestamp': rgb_ts,
                    'rgb_path': os.path.join(self.dataset_path, rgb_list[rgb_ts]),
                    'depth_path': os.path.join(self.dataset_path, depth_list[closest_depth_ts]),
                })
        return frames
    
    def _tum_camera_info(self):
        """TUM freiburg1 camera intrinsics (default)."""
        info = CameraInfo()
        info.width = 640
        info.height = 480
        # fx, fy, cx, cy for TUM freiburg1
        info.k = [517.3, 0.0, 318.6,
                   0.0, 516.5, 255.3,
                   0.0, 0.0, 1.0]
        info.d = [0.2624, -0.9531, -0.0054, 0.0026, 1.1633]
        info.distortion_model = 'plumb_bob'
        return info
    
    # -------------------------------------------------------------------------
    # Replica dataset loader
    # -------------------------------------------------------------------------
    def _load_replica_dataset(self):
        """Load Replica dataset (rendered frames + poses)."""
        results_dir = os.path.join(self.dataset_path, 'results')
        
        frames = []
        idx = 0
        while True:
            rgb_path = os.path.join(results_dir, f'frame{idx:06d}.jpg')
            depth_path = os.path.join(results_dir, f'depth{idx:06d}.png')
            
            if not os.path.exists(rgb_path):
                # Try alternative naming
                rgb_path = os.path.join(results_dir, f'frame{idx:06d}.png')
                if not os.path.exists(rgb_path):
                    break
            
            if os.path.exists(depth_path):
                frames.append({
                    'timestamp': idx / 30.0,  # 30 FPS synthetic
                    'rgb_path': rgb_path,
                    'depth_path': depth_path,
                })
            idx += 1
        
        return frames
    
    def _replica_camera_info(self):
        """Replica default camera intrinsics (680×680, pinhole)."""
        info = CameraInfo()
        info.width = 680
        info.height = 680
        info.k = [600.0, 0.0, 340.0,
                   0.0, 600.0, 340.0,
                   0.0, 0.0, 1.0]
        info.d = [0.0] * 5
        info.distortion_model = 'plumb_bob'
        return info
    
    # -------------------------------------------------------------------------
    # Publishing
    # -------------------------------------------------------------------------
    def _publish_frame(self):
        if self.frame_idx >= len(self.frames):
            self.get_logger().info('Dataset playback complete.')
            self.timer.cancel()
            return
        
        frame = self.frames[self.frame_idx]
        
        # Read images
        rgb = cv2.imread(frame['rgb_path'], cv2.IMREAD_COLOR)
        depth = cv2.imread(frame['depth_path'], cv2.IMREAD_UNCHANGED)
        
        if rgb is None or depth is None:
            self.get_logger().warn(f'Skipping frame {self.frame_idx}: read failed')
            self.frame_idx += 1
            return
        
        # Convert timestamp to ROS2 Time
        stamp = self._float_to_stamp(frame['timestamp'])
        
        # Publish RGB (BGR8 from OpenCV)
        rgb_msg = self.bridge.cv2_to_imgmsg(rgb, encoding='bgr8')
        rgb_msg.header.stamp = stamp
        rgb_msg.header.frame_id = 'camera_optical_frame'
        self.rgb_pub.publish(rgb_msg)
        
        # Publish Depth (16UC1 for TUM, scale factor 5000 → meters)
        if depth.dtype == np.uint16:
            depth_msg = self.bridge.cv2_to_imgmsg(depth, encoding='16UC1')
        else:
            # Replica depth may be float32
            depth_msg = self.bridge.cv2_to_imgmsg(depth.astype(np.float32), encoding='32FC1')
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = 'camera_optical_frame'
        self.depth_pub.publish(depth_msg)
        
        # Publish CameraInfo
        self.camera_info.header.stamp = stamp
        self.camera_info.header.frame_id = 'camera_optical_frame'
        self.info_pub.publish(self.camera_info)
        
        if self.frame_idx % 50 == 0:
            self.get_logger().info(
                f'Published frame {self.frame_idx}/{len(self.frames)} '
                f't={frame["timestamp"]:.3f}s'
            )
        
        self.frame_idx += 1
    
    def _float_to_stamp(self, t):
        stamp = Time()
        stamp.sec = int(t)
        stamp.nanosec = int((t - int(t)) * 1e9)
        return stamp


def main(args=None):
    rclpy.init(args=args)
    node = DataPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
