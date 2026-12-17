#pragma once

#include <chrono>
#include <deque>
#include <functional>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "common_types.hpp"

// 订阅 Point-LIO 的 IMU 系点云，按帧尾位姿整帧转换，不做逐点运动补偿。
class BodyCloudTransform {
public:
    using MapCallback = std::function<void(const std_msgs::msg::Header&, const CloudT::Ptr&)>;
    BodyCloudTransform(rclcpp::Node& node, MapCallback on_map_cloud);

private:
    using CloudMsg = sensor_msgs::msg::PointCloud2;
    struct PendingFrame {
        CloudMsg::ConstSharedPtr msg;
        std::chrono::steady_clock::time_point deadline;
    };

    void receive(CloudMsg::ConstSharedPtr msg);
    void processPending();

    rclcpp::Node& node_;
    MapCallback on_map_cloud_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    const Eigen::Isometry3d base_from_body_;
    const std::chrono::milliseconds tf_wait_;
    std::deque<PendingFrame> pending_;
    rclcpp::Subscription<CloudMsg>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr retry_timer_;
};
