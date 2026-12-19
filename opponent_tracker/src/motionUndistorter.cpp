#include "motionUndistorter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

MotionUndistorter::MotionUndistorter(double buffer_seconds, double max_gap_seconds)
    : buffer_seconds_(buffer_seconds), max_gap_seconds_(max_gap_seconds) {
    if (!std::isfinite(buffer_seconds) || !std::isfinite(max_gap_seconds) ||
        max_gap_seconds <= 0 || buffer_seconds < max_gap_seconds) {
        throw std::invalid_argument("运动补偿要求 buffer_duration >= max_pose_gap > 0 (s)");
    }
}

bool MotionUndistorter::addPose(int64_t stamp_ns, const Eigen::Vector3d& position,
                                Eigen::Quaterniond rotation) {
    const double norm = rotation.norm();
    if (stamp_ns <= 0 || !position.allFinite() || !std::isfinite(norm) || norm < 1e-9) return false;
    rotation.coeffs() /= norm;
    // 单路里程计时钟回退时重新积累轨迹，不能跨两次回放插值。
    if (!poses_.empty() && stamp_ns < poses_.back().stamp_ns) poses_.clear();
    if (!poses_.empty() && stamp_ns == poses_.back().stamp_ns) poses_.pop_back();
    poses_.push_back({stamp_ns, position, rotation});
    while (stamp_ns - poses_.front().stamp_ns > buffer_seconds_ * 1e9) poses_.pop_front();
    return true;
}

bool MotionUndistorter::hasReached(int64_t stamp_ns) const {
    return !poses_.empty() && poses_.back().stamp_ns >= stamp_ns;
}

// transform 已检查整段时间范围；这里仅在相邻位姿间做平移线性插值和旋转球面插值。
Eigen::Isometry3d MotionUndistorter::interpolate(int64_t stamp_ns) const {
    const auto right = std::lower_bound(poses_.begin() + 1, poses_.end(), stamp_ns,
        [](const Pose& pose, int64_t t) { return pose.stamp_ns < t; });
    const auto& left = *(right - 1);
    const double alpha = double(stamp_ns - left.stamp_ns) / (right->stamp_ns - left.stamp_ns);
    Eigen::Isometry3d pose;
    pose.linear() = left.rotation.slerp(alpha, right->rotation).toRotationMatrix();
    pose.translation() = left.position + alpha * (right->position - left.position);
    return pose;
}

MotionUndistorter::Result MotionUndistorter::transform(
    const TimedCloud& input, int64_t end_ns, const Eigen::Isometry3d& map_from_body_end,
    CloudT& output) const {
    // Point-LIO 的 header 是帧尾，curvature 是相对帧头的毫秒数。点不必有序。
    double min_ms = INFINITY, max_ms = 0;
    for (const auto& point : input) {
        const double ms = point.curvature;
        if (!std::isfinite(ms) || ms < 0) return Result::InvalidPointTime;
        min_ms = std::min(min_ms, ms);
        max_ms = std::max(max_ms, ms);
    }
    // 旧版 Point-LIO 虽有 curvature 字段，但未赋值，不能当作有效时间。
    if (max_ms <= min_ms || max_ms * 1e6 > end_ns) return Result::InvalidPointTime;
    const auto pointTime = [end_ns, max_ms](double ms) {
        return end_ns - std::llround((max_ms - ms) * 1e6);
    };
    const int64_t first_ns = pointTime(min_ms);
    if (poses_.size() < 2 || poses_.front().stamp_ns > first_ns || !hasReached(end_ns)) {
        return Result::MissingPose;
    }
    // 只检查与本帧重叠的区间，丢帧时不跨过长的里程计空档插值。
    for (size_t i = 1; i < poses_.size() && poses_[i - 1].stamp_ns < end_ns; ++i) {
        if (poses_[i].stamp_ns > first_ns &&
            poses_[i].stamp_ns - poses_[i - 1].stamp_ns > max_gap_seconds_ * 1e9) {
            return Result::MissingPose;
        }
    }

    // W = camera_init。用帧尾 TF 锚定 map，帧内只用局部里程计，避免把全局纠偏当作运动。
    // p_map = T_map_body(end) * inverse(T_W_body(end)) * T_W_body(t_i) * p_body(t_i)
    const Eigen::Isometry3d map_from_world = map_from_body_end * interpolate(end_ns).inverse();
    output.header = input.header;
    output.header.frame_id = "map";
    output.is_dense = input.is_dense;
    output.resize(input.size());
    for (size_t i = 0; i < input.size(); ++i) {
        const auto& src = input[i];
        const auto pose = interpolate(pointTime(src.curvature));
        const Eigen::Vector3d world_point = pose * src.getVector3fMap().cast<double>();
        output[i].getVector3fMap() = (map_from_world * world_point).cast<float>();
        output[i].intensity = src.intensity;
    }
    return Result::Ok;
}
