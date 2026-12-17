#include "bodyCloudTransform.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2_eigen/tf2_eigen.hpp>

namespace {
Eigen::Vector3d readVector(rclcpp::Node& node, const std::string& name) {
    const auto values = node.declare_parameter<std::vector<double>>(name);
    if (values.size() != 3 || !Eigen::Map<const Eigen::Vector3d>(values.data()).allFinite()) {
        throw std::invalid_argument(name + " 需要 3 个有限数值");
    }
    return {values[0], values[1], values[2]};
}

Eigen::Isometry3d computeBaseFromBody(rclcpp::Node& node) {
    using Eigen::AngleAxisd;
    using Eigen::Vector3d;
    const Vector3d rpy = readVector(node, "body_transform.mount_rpy_deg") * (M_PI / 180.0);
    const Vector3d lidar = readVector(node, "body_transform.lidar_xyz");
    const Vector3d trim = readVector(node, "body_transform.trim_xyz");

    // 与 chassis_odom_global 的 T_BC 一致，先求 body <- base_link，再取逆。
    Eigen::Isometry3d body_from_base = Eigen::Isometry3d::Identity();
    body_from_base.linear() = (AngleAxisd(rpy.z() - M_PI_2, Vector3d::UnitZ()) *
                               AngleAxisd(rpy.y(), Vector3d::UnitY()) *
                               AngleAxisd(rpy.x(), Vector3d::UnitX())).toRotationMatrix();
    // body 点已经过 LiDAR -> IMU 转换，trim 仅用于计算两个坐标原点的相对位置。
    body_from_base.translation() = trim - body_from_base.linear() * lidar;
    return body_from_base.inverse();
}
}  // namespace

BodyCloudTransform::BodyCloudTransform(rclcpp::Node& node, MapCallback on_map_cloud)
    : node_(node), on_map_cloud_(std::move(on_map_cloud)), buffer_(node.get_clock()),
      listener_(buffer_, &node, false), base_from_body_(computeBaseFromBody(node)),
      tf_wait_(node.declare_parameter<int>("body_transform.tf_wait_ms", 200)) {
    if (tf_wait_.count() < 0) throw std::invalid_argument("body_transform.tf_wait_ms 不能为负");
    subscription_ = node.create_subscription<CloudMsg>(
        "/cloud_registered_body", rclcpp::SensorDataQoS(),
        std::bind(&BodyCloudTransform::receive, this, std::placeholders::_1));
    // TF 和点云共用单线程执行器，不能在点云回调中阻塞等待 TF。
    retry_timer_ = node.create_wall_timer(std::chrono::milliseconds(5),
        std::bind(&BodyCloudTransform::processPending, this));
    const auto t = base_from_body_.translation();
    RCLCPP_INFO(node.get_logger(), "订阅 %s，IMU 在 base_link 中的位置 (%.5f, %.5f, %.5f) m",
                subscription_->get_topic_name(), t.x(), t.y(), t.z());
}

void BodyCloudTransform::receive(CloudMsg::ConstSharedPtr msg) {
    const auto& header = msg->header;
    // TF2 将零时间戳解释为最新位姿，不能用于本帧的时间同步。
    if (header.frame_id != "body" || (header.stamp.sec == 0 && header.stamp.nanosec == 0)) {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
            "跳过点云，要求 frame_id=body 且帧尾时间戳非零，收到 frame_id=%s", header.frame_id.c_str());
        return;
    }
    pending_.push_back({std::move(msg), std::chrono::steady_clock::now() + tf_wait_});
    processPending();
}

void BodyCloudTransform::processPending() {
    while (!pending_.empty()) {
        const auto& frame = pending_.front();
        const auto stamp = tf2_ros::fromMsg(frame.msg->header.stamp);
        Eigen::Matrix4f map_from_body;
        try {
            const auto tf = buffer_.lookupTransform("map", "base_link", stamp);
            map_from_body = (tf2::transformToEigen(tf) * base_from_body_).matrix().cast<float>();
        } catch (const tf2::TransformException& e) {
            if (std::chrono::steady_clock::now() < frame.deadline) return;
            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                "等待 map -> base_link 超时，跳过该帧，%s", e.what());
            pending_.pop_front();
            continue;
        }

        const auto msg = frame.msg;
        pending_.pop_front();
        auto cloud = std::make_shared<CloudT>();
        pcl::fromROSMsg(*msg, *cloud);
        pcl::transformPointCloud(*cloud, *cloud, map_from_body);
        auto header = msg->header;
        header.frame_id = cloud->header.frame_id = "map";
        on_map_cloud_(header, cloud);
    }
}
