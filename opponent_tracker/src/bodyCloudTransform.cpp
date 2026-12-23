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

BodyCloudTransform::BodyCloudTransform(rclcpp::Node& node, MapCallback on_map_cloud, std::optional<Rect> footprint)
    : node_(node), on_map_cloud_(std::move(on_map_cloud)), buffer_(node.get_clock()),
      listener_(buffer_, &node, false), base_from_body_(computeBaseFromBody(node)),
      footprint_(footprint), tf_wait_(node.declare_parameter<int>("body_transform.tf_wait_ms", 200)) {
    if (tf_wait_.count() < 0) throw std::invalid_argument("body_transform.tf_wait_ms 不能为负");
    if (node.declare_parameter<bool>("motion_undistortion.enabled", true)) {
        const auto topic = node.declare_parameter<std::string>(
            "motion_undistortion.odom_topic", "/aft_mapped_to_init");
        undistorter_.emplace(node.declare_parameter<double>("motion_undistortion.buffer_duration", 1.0),
                              node.declare_parameter<double>("motion_undistortion.max_pose_gap", 0.15));
        odom_subscription_ = node.create_subscription<OdomMsg>(topic, rclcpp::SensorDataQoS(),
            std::bind(&BodyCloudTransform::receiveOdom, this, std::placeholders::_1));
        RCLCPP_INFO(node.get_logger(), "逐点运动补偿已开启，里程计 %s", topic.c_str());
    } else {
        RCLCPP_INFO(node.get_logger(), "运动补偿已关闭，使用帧尾位姿整帧转换");
    }
    subscription_ = node.create_subscription<CloudMsg>(
        "/cloud_registered_body", rclcpp::SensorDataQoS(),
        std::bind(&BodyCloudTransform::receive, this, std::placeholders::_1));
    // TF、里程计和点云共用单线程执行器，不能在回调中阻塞等待。
    retry_timer_ = node.create_wall_timer(std::chrono::milliseconds(5),
        std::bind(&BodyCloudTransform::processPending, this));
    const auto t = base_from_body_.translation();
    RCLCPP_INFO(node.get_logger(), "订阅 %s，IMU 在 base_link 中的位置 (%.5f, %.5f, %.5f) m",
                subscription_->get_topic_name(), t.x(), t.y(), t.z());
}

void BodyCloudTransform::receiveOdom(OdomMsg::ConstSharedPtr msg) {
    const auto& p = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    if (msg->header.stamp.sec < 0 || msg->header.frame_id != "camera_init" ||
        msg->child_frame_id != "aft_mapped" ||
        !undistorter_->addPose(rclcpp::Time(msg->header.stamp).nanoseconds(),
                               {p.x, p.y, p.z}, {q.w, q.x, q.y, q.z})) {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
            "忽略无效里程计，要求 camera_init -> aft_mapped 的 IMU 位姿");
        return;
    }
    processPending();
}

void BodyCloudTransform::receive(CloudMsg::ConstSharedPtr msg) {
    const auto& header = msg->header;
    // TF2 将零时间戳解释为最新位姿，不能用于本帧的时间同步。
    if (header.frame_id != "body" || header.stamp.sec < 0 ||
        (header.stamp.sec == 0 && header.stamp.nanosec == 0)) {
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
        const auto end_ns = rclcpp::Time(frame.msg->header.stamp).nanoseconds();
        if (undistorter_ && !undistorter_->hasReached(end_ns)) {
            if (std::chrono::steady_clock::now() < frame.deadline) return;
            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                "等待帧尾里程计超时，跳过该帧");
            pending_.pop_front();
            continue;
        }
        Eigen::Isometry3d map_from_body;
        try {
            const auto tf = buffer_.lookupTransform("map", "base_link", stamp);
            map_from_body = tf2::transformToEigen(tf) * base_from_body_;
        } catch (const tf2::TransformException& e) {
            if (std::chrono::steady_clock::now() < frame.deadline) return;
            RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                "等待 map -> base_link 超时，跳过该帧，%s", e.what());
            pending_.pop_front();
            continue;
        }

        const auto msg = frame.msg;
        pending_.pop_front();
        const auto transform_start = std::chrono::steady_clock::now();  // 排除等待里程计、TF 的时间
        auto cloud = std::make_shared<CloudT>();
        if (undistorter_) {
            // 不能提前转成 PointXYZI，否则会丢失 curvature 中的逐点时间。
            MotionUndistorter::TimedCloud timed;
            pcl::fromROSMsg(*msg, timed);
            const auto result = undistorter_->transform(timed, end_ns, map_from_body, *cloud);
            if (result == MotionUndistorter::Result::InvalidPointTime) {
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                    "跳过点云：逐点时间无效，请检查 Point-LIO 是否发布了 curvature (ms)");
                continue;
            }
            if (result == MotionUndistorter::Result::MissingPose) {
                RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                    "跳过点云：里程计未覆盖扫描起点或相邻位姿间隔过大");
                continue;
            }
            // 先用完整帧确定扫描时间，避免删掉帧尾点导致整帧时间偏移。
            // 补偿保持点序，按原始 body 点判断车身，可避免底盘运动造成车身拖影。
            if (footprint_) cloudExtraction::removeSelf(timed, *cloud, base_from_body_, *footprint_);
        } else {
            pcl::fromROSMsg(*msg, *cloud);
            if (footprint_) cloudExtraction::removeSelf(*cloud, *cloud, base_from_body_, *footprint_);
            const Eigen::Matrix4f matrix = map_from_body.matrix().cast<float>();
            pcl::transformPointCloud(*cloud, *cloud, matrix);
        }
        auto header = msg->header;
        header.frame_id = cloud->header.frame_id = "map";
        const auto input_size = static_cast<std::size_t>(msg->width) * msg->height;
        on_map_cloud_(header, cloud, transform_start, input_size - cloud->size());
    }
}
