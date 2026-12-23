#pragma once

#include <chrono>
#include <deque>
#include <functional>
#include <optional>
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include "motionUndistorter.hpp"
#include "cloudExtraction.hpp"

// 按帧尾时间同步 /cloud_registered_body 和 TF，结合安装外参将点云转到 map 系。
// 开启补偿时，MotionUndistorter 还会用 /aft_mapped_to_init 逐点补偿己方运动。
// 用采集时的 body 坐标剔除己方车身，转换后的点云交给 main.cpp 的 processMapCloud() 做背景差分、ROI 过滤和聚类。
class BodyCloudTransform {
public:
    // 最后两个参数为转换开始时刻和本帧剔除的车身点数，帧尾时间仍以 header 为准。
    using MapCallback = std::function<void(const std_msgs::msg::Header&, const CloudT::Ptr&,
                                           std::chrono::steady_clock::time_point, std::size_t)>;

    // 用 ROS 节点初始化订阅和 TF 监听，并注册接收 map 系点云的回调。
    BodyCloudTransform(rclcpp::Node& node, MapCallback on_map_cloud, std::optional<Rect> footprint);

private:
    using CloudMsg = sensor_msgs::msg::PointCloud2;
    using OdomMsg = nav_msgs::msg::Odometry;
    struct PendingFrame {
        CloudMsg::ConstSharedPtr msg;
        std::chrono::steady_clock::time_point deadline;
    };

    // 接收 body 系点云，将帧名和时间戳有效的帧加入队列并尝试处理。
    void receive(CloudMsg::ConstSharedPtr msg);

    // 从里程计消息中提取 IMU 位姿，写入补偿器后重试待处理帧。
    void receiveOdom(OdomMsg::ConstSharedPtr msg);

    // 按顺序处理队列中的帧，通过回调输出帧尾时间戳和 map 系点云，跳过超时或无效帧。
    void processPending();

    rclcpp::Node& node_;
    MapCallback on_map_cloud_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    const Eigen::Isometry3d base_from_body_;
    const std::optional<Rect> footprint_;  // base_link 系下的底盘投影，空值表示关闭
    const std::chrono::milliseconds tf_wait_;
    std::deque<PendingFrame> pending_;
    std::optional<MotionUndistorter> undistorter_;
    rclcpp::Subscription<OdomMsg>::SharedPtr odom_subscription_;
    rclcpp::Subscription<CloudMsg>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr retry_timer_;
};
