#pragma once

#include <cstdint>
#include <deque>
#include <Eigen/Geometry>
#include "common_types.hpp"

// 缓存 IMU 在 camera_init 系下的位姿，按各点采集时间插值，补偿己方机器人在扫描期间的运动。
// 将帧内相对运动与帧尾的 body 到 map 变换合并，直接输出 map 系点云，不估计目标自身运动。
class MotionUndistorter {
public:
    using TimedCloud = pcl::PointCloud<pcl::PointXYZINormal>;
    enum class Result { Ok, InvalidPointTime, MissingPose };

    // 用缓存时长和允许插值的最大相邻位姿间隔初始化补偿器，单位均为秒。
    MotionUndistorter(double buffer_seconds, double max_gap_seconds);

    // 缓存给定时间戳（ns）对应的 IMU 位置和姿态，写入成功返回 true。
    bool addPose(int64_t stamp_ns, const Eigen::Vector3d& position, Eigen::Quaterniond rotation);

    // 若缓存中最新位姿的时间已达到或超过给定时间戳（ns），返回 true。
    bool hasReached(int64_t stamp_ns) const;

    // 根据逐点时间（curvature，ms）、帧尾时间（ns）和帧尾位姿，将 body 点云补偿到 map 系并返回处理状态。
    Result transform(const TimedCloud& input, int64_t end_ns,
                     const Eigen::Isometry3d& map_from_body_end, CloudT& output) const;

private:
    struct Pose {
        int64_t stamp_ns;
        Eigen::Vector3d position;
        Eigen::Quaterniond rotation;
    };

    // 给定缓存覆盖范围内的时间戳（ns），返回插值得到的 IMU 在 camera_init 系下的位姿。
    Eigen::Isometry3d interpolate(int64_t stamp_ns) const;

    std::deque<Pose> poses_;
    const double buffer_seconds_;
    const double max_gap_seconds_;
};
