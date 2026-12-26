#pragma once
#include "kalmanFIlter.hpp"
#include "candidateManager.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

// 暂存首次观测的位置，不复制簇内的点索引。
struct InitialCandidate {
    double x;
    double y;
    InitPriority priority;
    std::size_t index;
};

// 每个固定 ID 独立维护一条轨迹，是否已初始化以 kf.isInitialized() 为准。
struct Tracker {
    KalmanFilter kf{};
    CandidateManager history;
    std::size_t missed_frames = 0;
    double last_update_s = 0.0;  // 最近一次有效观测的时间，纯预测不刷新它
    std::vector<InitialCandidate> tentative_candidates;
    double tentative_time_s = 0.0;

    // 超时或越界时丢弃滤波器和两次确认记录，保留同 ID 候选的短期历史。
    void resetPrimary();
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
    NoCandidate, PredictionFailed, InvalidDistance, Gated, UpdateFailed, Updated,
    Recovered, ReplacedStatic, StaticRejected, InitStaticRejected
};

enum class TrackReset { Timeout, OutsideRegion };

struct TrackDebug {
    TrackStep step = TrackStep::Ignored;
    std::size_t candidates = 0, invalid = 0, passed = 0, missed = 0;
    bool has_moved = false, stationary = false;
    bool preferred_continuity = false;
    std::size_t static_rejected = 0;
    std::optional<double> min_d2;
    std::optional<float> matched_mean_z;  // 仅本帧成功初始化或更新时提供给 RViz
    std::optional<TrackReset> reset;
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
    double publish_timeout_s = 0.35;  // 超过发布时限就隐藏该 ID，保留内部关联能力
    double reset_timeout_s = 1.0;     // 从最后一次成功观测算起，达到时限清空轨迹
    CandidateConfig candidate;
};

// 输入 map 系候选簇，按固定 ID 独立完成两次观测确认、预测、关联和滤波。
// 点云驱动滤波更新。定时器不推进滤波时间，但和点云回调一样可清空超时或越界的轨迹。
class VehicleTracker {
public:
    // 节点传入场地分类函数，使 Tracker 无需依赖点云提取器或复制场地参数。
    using RegionLookup = std::function<int(double, double)>;
    explicit VehicleTracker(TrackerConfig config = {}, RegionLookup region = {});

    // 输入一帧候选（可以为空）及帧尾时间，更新轨迹；忽略重复或乱序帧。
    // 可选 debug 输出本帧各 ID 的处理结果，复用实际关联时算出的距离。
    void update(const std::vector<Cluster>& clusters, double pointcloud_time_s, TrackerDebug* debug = nullptr);

    // 返回发布时刻有效的目标。越界或重置超时会清空对应 ID，可选输出本次重置原因。
    std::vector<TrackedTarget> snapshot(double time_s, TrackerDebug* debug = nullptr);

    // ROS 时钟回退时丢弃旧时间线的轨迹，允许重新从较早的点云开始跟踪。
    void reset();

private:
    // 输入同一 ID 的候选和帧尾时间，暂存第一次观测或用匹配的第二次观测初始化。
    TrackStep initialize(Tracker& track, const std::vector<const Cluster*>& candidates, double time_s,
                         TrackDebug* debug);

    // 返回两次观测门限内优先级最高、距离最近的当前候选，无匹配返回空指针。
    const InitialCandidate* selectConsistentCandidate(const std::vector<InitialCandidate>& previous,
                                                     const std::vector<InitialCandidate>& current) const;

    // 对同 ID 候选做门控，再决定更新、接管或仅预测，返回处理结果。
    TrackStep associateAndUpdate(Tracker& track, const std::vector<const Cluster*>& candidates,
                                 TrackDebug* debug) const;

    // 按 ID 检查位置，越界只清空这条轨迹，不能改成另一个 ID。
    bool resetIfOutside(std::size_t id, double x, double y, TrackDebug* info);
    // 发布和点云更新都按最后一次观测的时间检查超时，点云断流时也能重置。
    void resetIfExpired(std::size_t id, double time_s, TrackDebug* info);

    std::array<Tracker, 3> tracks_{};
    std::optional<double> last_frame_s_;
    TrackerConfig config_;
    RegionLookup region_;
};
