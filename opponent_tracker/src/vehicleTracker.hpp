#pragma once
#include "kalmanFIlter.hpp"
#include "cluster.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

// 暂存首次观测的位置，不复制簇内的点索引。
struct InitialCandidate {
    double x;
    double y;
};

// 每个固定 ID 独立维护一条轨迹，是否已初始化以 kf.isInitialized() 为准。
struct Tracker {
    KalmanFilter kf{};
    std::size_t missed_frames = 0;
    double last_update_s = 0.0;  // 最近一次有效观测的时间，纯预测不刷新它
    std::vector<InitialCandidate> tentative_candidates;
    double tentative_time_s = 0.0;
};

struct TrackedTarget {
    std::uint8_t id;
    double x;
    double y;
    double age_since_update;
};

// 单帧诊断与轨迹分开保存。初始化使用米制门限，已建立轨迹才计算马氏距离平方。
enum class TrackStep {
    Ignored, Waiting, First, InitTimeout, InitTooFar, Initialized,
    NoCandidate, PredictionFailed, InvalidDistance, Gated, UpdateFailed, Updated
};

struct TrackDebug {
    TrackStep step = TrackStep::Ignored;
    std::size_t candidates = 0, invalid = 0, passed = 0, missed = 0;
    std::optional<double> min_d2;
    std::optional<float> matched_mean_z;  // 仅本帧成功初始化或更新时提供给 RViz
    bool reset = false;
};

struct TrackerDebug {
    std::array<TrackDebug, 3> tracks{};
    double gate_d2 = 0;
    std::size_t unclassified = 0;
};

struct TrackerConfig {
    double tentative_gate_m = 0.50;         // 两次观测允许的最大位移 (m)
    double tentative_timeout_s = 0.50;      // 两次观测的最大时间间隔，允许中间漏检 (s)
    double position_variance = 0.15 * 0.15; // 初始位置方差 (m²)
    double velocity_variance = 2.0 * 2.0;   // 初始速度方差 ((m/s)²)
    double process_acceleration_std = 1.0;  // 过程噪声加速度标准差 (m/s²)
    double min_measurement_variance = 0.0025; // 量测方差下限 (m²)
    double max_measurement_variance = 0.04;   // 量测方差上限 (m²)
    double max_mahalanobis_distance = 5.991;  // 马氏距离平方门限，并非米
    std::size_t max_missed_frame = 30;        // 连续漏检达到该帧数时重置
    double cloud_hz = 10.0;                  // 点云标称帧率，用于断流时换算超时时间
};

// 输入 map 系候选簇，按固定 ID 独立完成两次观测确认、预测、关联和滤波。
// update 只由点云驱动；定时器使用 snapshot 读取指定时刻的预测位置，不改动滤波器。
class VehicleTracker {
public:
    // 校验跟踪参数，创建三条待初始化的轨迹。
    explicit VehicleTracker(TrackerConfig config = {});

    // 输入一帧候选（可以为空）及帧尾时间，更新轨迹；忽略重复或乱序帧。
    // 可选 debug 输出本帧各 ID 的处理结果，复用实际关联时算出的距离。
    void update(const std::vector<Cluster>& clusters, double pointcloud_time_s, TrackerDebug* debug = nullptr);

    // 返回查询时刻仍有效的目标及距上次观测的时间，未初始化或过期的目标不输出。
    std::vector<TrackedTarget> snapshot(double time_s) const;

    // ROS 时钟回退时丢弃旧时间线的轨迹，允许重新从较早的点云开始跟踪。
    void reset();

private:
    // 输入同一 ID 的候选和帧尾时间，暂存第一次观测或用匹配的第二次观测初始化。
    TrackStep initialize(Tracker& track, const std::vector<const Cluster*>& candidates, double time_s,
                         TrackDebug* debug);

    // 在上次和本次观测间寻找门限内最近的一对，返回当前候选，匹配失败返回空指针。
    const InitialCandidate* selectConsistentCandidate( const std::vector<InitialCandidate>& previous, const std::vector<InitialCandidate>& current) const;

    // 用已预测的滤波器筛选同 ID 候选，仅用最优候选更新一次，返回更新结果或失败原因。
    TrackStep associateAndUpdate(KalmanFilter& kf, const std::vector<const Cluster*>& candidates,
                                 TrackDebug* debug) const;

    // 判断轨迹在给定时刻是否超出允许的无观测时间，包括点云完全中断的情况。
    bool expired(const Tracker& track, double time_s) const;

    std::array<Tracker, 3> tracks_{};
    std::optional<double> last_frame_s_;
    TrackerConfig config_;
};
