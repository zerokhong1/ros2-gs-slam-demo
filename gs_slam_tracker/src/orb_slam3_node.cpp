/**
 * orb_slam3_node.cpp — ROS2 wrapper for ORB-SLAM3 RGB-D tracking
 * 
 * Subscribes:
 *   /camera/rgb       (sensor_msgs/Image)
 *   /camera/depth     (sensor_msgs/Image)
 * 
 * Publishes:
 *   /slam/pose        (geometry_msgs/PoseStamped) — current camera pose in world frame
 *   /slam/path        (nav_msgs/Path)             — full trajectory
 *   /tf               (tf2)                       — world → camera_optical_frame
 * 
 * Author: Cong Thai
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>

// ORB-SLAM3 headers
#include "System.h"

#include <memory>
#include <string>
#include <mutex>

class OrbSlam3Node : public rclcpp::Node
{
public:
    OrbSlam3Node() : Node("orb_slam3_node")
    {
        // Declare parameters
        this->declare_parameter<std::string>("vocabulary_path", "");
        this->declare_parameter<std::string>("settings_path", "");
        this->declare_parameter<bool>("use_viewer", false);

        std::string vocab_path = this->get_parameter("vocabulary_path").as_string();
        std::string settings_path = this->get_parameter("settings_path").as_string();
        bool use_viewer = this->get_parameter("use_viewer").as_bool();

        if (vocab_path.empty() || settings_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), 
                "vocabulary_path and settings_path must be set!");
            rclcpp::shutdown();
            return;
        }

        // Initialize ORB-SLAM3 in RGB-D mode
        RCLCPP_INFO(this->get_logger(), "Initializing ORB-SLAM3...");
        slam_system_ = std::make_unique<ORB_SLAM3::System>(
            vocab_path,
            settings_path,
            ORB_SLAM3::System::RGBD,
            use_viewer  // false = headless, no Pangolin
        );
        RCLCPP_INFO(this->get_logger(), "ORB-SLAM3 initialized successfully.");

        // Publishers
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/slam/pose", 10);
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/slam/path", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Synchronized subscribers for RGB + Depth
        rgb_sub_.subscribe(this, "/camera/rgb");
        depth_sub_.subscribe(this, "/camera/depth");

        using SyncPolicy = message_filters::sync_policies::ApproximateTime<
            sensor_msgs::msg::Image, sensor_msgs::msg::Image>;
        sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(10), rgb_sub_, depth_sub_);
        sync_->registerCallback(std::bind(
            &OrbSlam3Node::rgbd_callback, this,
            std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "OrbSlam3Node ready. Waiting for data...");
    }

    ~OrbSlam3Node()
    {
        if (slam_system_) {
            RCLCPP_INFO(this->get_logger(), "Shutting down ORB-SLAM3...");
            slam_system_->Shutdown();
        }
    }

private:
    void rgbd_callback(
        const sensor_msgs::msg::Image::ConstSharedPtr& rgb_msg,
        const sensor_msgs::msg::Image::ConstSharedPtr& depth_msg)
    {
        // Convert ROS2 images to OpenCV
        cv_bridge::CvImageConstPtr cv_rgb, cv_depth;
        try {
            cv_rgb = cv_bridge::toCvShare(rgb_msg, "bgr8");
            cv_depth = cv_bridge::toCvShare(depth_msg);
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        // Extract timestamp
        double timestamp = rgb_msg->header.stamp.sec + 
                          rgb_msg->header.stamp.nanosec * 1e-9;

        // Track with ORB-SLAM3
        // Returns Tcw (camera pose in world frame, as Sophus::SE3f)
        Sophus::SE3f Tcw = slam_system_->TrackRGBD(
            cv_rgb->image, cv_depth->image, timestamp);

        // Check if tracking succeeded (Tcw is not identity/zero)
        if (Tcw.translation().norm() < 1e-6 && frame_count_ > 5) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Tracking may be lost (pose near origin)");
        }

        // Convert SE3 → world-to-camera → camera-in-world (invert)
        Sophus::SE3f Twc = Tcw.inverse();
        Eigen::Quaternionf q = Twc.unit_quaternion();
        Eigen::Vector3f t = Twc.translation();

        auto stamp = rgb_msg->header.stamp;

        // Publish PoseStamped
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.stamp = stamp;
        pose_msg.header.frame_id = "world";
        pose_msg.pose.position.x = t.x();
        pose_msg.pose.position.y = t.y();
        pose_msg.pose.position.z = t.z();
        pose_msg.pose.orientation.x = q.x();
        pose_msg.pose.orientation.y = q.y();
        pose_msg.pose.orientation.z = q.z();
        pose_msg.pose.orientation.w = q.w();
        pose_pub_->publish(pose_msg);

        // Accumulate path
        path_.header.stamp = stamp;
        path_.header.frame_id = "world";
        path_.poses.push_back(pose_msg);
        path_pub_->publish(path_);

        // Broadcast TF: world → camera_optical_frame
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = stamp;
        tf_msg.header.frame_id = "world";
        tf_msg.child_frame_id = "camera_optical_frame";
        tf_msg.transform.translation.x = t.x();
        tf_msg.transform.translation.y = t.y();
        tf_msg.transform.translation.z = t.z();
        tf_msg.transform.rotation.x = q.x();
        tf_msg.transform.rotation.y = q.y();
        tf_msg.transform.rotation.z = q.z();
        tf_msg.transform.rotation.w = q.w();
        tf_broadcaster_->sendTransform(tf_msg);

        frame_count_++;
        if (frame_count_ % 30 == 0) {
            RCLCPP_INFO(this->get_logger(), 
                "Tracked frame %d | pos: [%.3f, %.3f, %.3f]",
                frame_count_, t.x(), t.y(), t.z());
        }
    }

    // ORB-SLAM3 system
    std::unique_ptr<ORB_SLAM3::System> slam_system_;

    // ROS2 communication
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    message_filters::Subscriber<sensor_msgs::msg::Image> rgb_sub_;
    message_filters::Subscriber<sensor_msgs::msg::Image> depth_sub_;
    
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
        sensor_msgs::msg::Image, sensor_msgs::msg::Image>;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    nav_msgs::msg::Path path_;
    int frame_count_ = 0;
};


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<OrbSlam3Node>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
