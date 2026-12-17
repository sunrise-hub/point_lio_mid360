#pragma once
#include "kalmanFIlter.hpp"
#include "vehicleExtraction.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

// 初始化阶段只保存目标位置，不复制 Cluster 中的 point_indices。
struct InitialCandidate {
    double x;
    double y;
};

struct Tracker{
    Tracker() : id(-1), kf(), initialized(false) {}

    int id; // 该跟踪器的id
    KalmanFilter kf; // 该跟踪器的卡尔曼滤波
    bool initialized; // 是否已经初始化
    std::size_t missed_frames = 0; // 该跟踪器连续丢失的帧数
    double last_update_s = 0.0;    // 该跟踪器最后一次更新的时间戳
    
    std::vector<InitialCandidate> tentative_candidates; // 第一次看到候选时先不直接初始化，而把候选集合暂存下来 下一帧仍然看到同一目标后，才正式初始化卡尔曼滤波器。
    double tentative_time_s = 0.0; 
};

struct TrackedTarget {
    std::uint8_t id;
    double x;
    double y;
    double age_since_update;
};

// 参数集中放在这里
struct TrackerConfig {

    double tentative_gate_m = 0.50;         // 连续两帧候选允许的最大距离，单位 m
    double tentative_timeout_s = 0.50;      // 第一次候选的暂存最长时间，单位 s

    double position_variance = 0.15 * 0.15; // 初始位置方差，单位 m^2
    double velocity_variance = 2.0 * 2.0;   // 初始速度方差，单位 (m/s)^2
    double process_acceleration_std = 1.0 ; // 白噪声加速度标准差,与Q相关

    double max_mahalanobis_distance = 5.991; // 马氏距离平方的阈值 假设正常数据服从多元正态分布，其距离平方服从卡方分布，通常取95%置信区间作为阈值
    
    std::size_t max_missed_frame=1000;  // 先随便设一个值

};

class VehicleTracker{
public:
    explicit VehicleTracker(TrackerConfig config = {});

    // 设置 BR 是否已经进入 L1。对方目标只有进入 L1 后才允许初始化。
    void setInL1(bool value);

    // 尝试使用指定 ID 的候选簇初始化对应滤波器 第一次调用通常只记录 tentative，第二次连续有效观测才真正初始化。
    bool initialize(const std::vector<const Cluster*>& cluster_vec,int id,double pointcloud_time_s);

    void update(const std::vector<Cluster>& clusters,double pointcloud_time_s);

    std::vector<TrackedTarget> snapshot(double pointcloud_time_s) const;

private:
    // 从当前帧候选和上一帧 tentative 候选中，找到时间、空间最一致的配对。
    const InitialCandidate* selectConsistentCandidate( const std::vector<InitialCandidate>& tentative_candidates,const std::vector<InitialCandidate>& current_candidates) const;
    std::array<Tracker, 3> tracks_{};
    bool in_L1 = false; // 是否已经在L1,判断是否要初始化对方的两台机器
    TrackerConfig config_;
};
