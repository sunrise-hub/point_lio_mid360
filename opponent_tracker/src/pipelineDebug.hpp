#pragma once

#include <array>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include "vehicleTracker.hpp"

// 点云回调统计处理耗时和关联结果，定时器只报告本次外推触发的重置。
// 使用单调时钟计时，不改变传感器时间、滤波时间或决策消息。
class PipelineDebug {
public:
    using Clock = std::chrono::steady_clock;
    enum Stage { Transform, Diff, Roi, Geometry, VehicleCluster, Tracking, BlockCluster, Detection, Publish, Count };

    // 从节点读取 debug.* 开关和日志周期，所有开关只在启动时读取。
    explicit PipelineDebug(rclcpp::Node& node);

    // 传入转换开始时刻，记录本帧转换及运动补偿的耗时。
    void beginFrame(Clock::time_point start);
    // 在指定阶段结束时调用，累加从上一阶段结束到现在的毫秒数。
    void mark(Stage stage);
    // 结束本帧统计，输出耗时和关联诊断，返回本帧是否需要打印点云摘要。
    bool finishFrame(const TrackerDebug& info);

    // 输入发布时刻的诊断，仅在轨迹被清空时打印对应 ID 和原因。
    void logSnapshotResets(const TrackerDebug& info) const;

    const bool enabled, rviz, tracker, transfer, timing;

private:
    // 处理结果变化时立即输出对应 ID，周期到达时输出所有 ID。
    void logTracks(const TrackerDebug& info, bool periodic);

    rclcpp::Logger logger_;
    std::chrono::milliseconds interval_;
    Clock::time_point next_log_{}, start_{}, last_{};
    std::array<double, Count> sum_ms_{};
    std::size_t frames_ = 0;
    double peak_ms_ = 0;
    std::array<TrackStep, 3> previous_{};
};
