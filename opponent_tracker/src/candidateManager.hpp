#pragma once

#include "cluster.hpp"
#include <cstddef>
#include <vector>

struct CandidateConfig {
    double motion_distance_m = 0.32;   // 连续观测的最小净位移
    double stationary_time_s = 2.0;    // 疑似固定物的最短观测时间
    double takeover_delay_s = 0.45;    // B 还需满足停发、连续漏检和空间约束
    double takeover_origin_m = 0.65;   // B 首次出现点距主轨末次观测的上限
};

// 仅影响两次确认时的选择顺序，独立干扰物不参与确认。
enum class InitPriority { Excluded, Stationary, Normal, Moving };

enum class Association { Normal, Recovery, ReplaceStatic };

// 每个车辆 ID 一份。输入逐帧簇统计量，分别记录连续运动和固定干扰，辅助初始化、关联及接管。
// 仅保存 map 平面坐标、方差和时间等统计量，不持有点云、帧内指针或额外的卡尔曼滤波器。
class CandidateManager {
public:
    // 输入本帧同 ID 的簇和时间，更新全部候选，空帧也会中断连续观测。
    void update(const std::vector<const Cluster*>& clusters, double time_s, const CandidateConfig& config);
    // 输入本帧主轨确认的簇下标，记录真实观测。接管时重新开始主轨历史。
    void accept(std::size_t index, Association mode, const CandidateConfig& config);
    // 主轨失效时清除它的观测记录，独立候选仍按各自的最后观测时间过期。
    void resetPrimary() { primary_ = {}; }
    // 输入当前簇下标，返回重新初始化时的优先级。
    InitPriority initPriority(std::size_t i, const CandidateConfig& config) const;
    // 输入当前簇下标，判断其历史是否连续对应主轨最近三次观测。
    bool continuesPrimary(std::size_t i) const;
    // 判断第 i 个簇是否为已与主轨分开观测的固定物。
    bool independentStatic(std::size_t i, const CandidateConfig& config) const;
    // 输入正常关联结果（无匹配时为候选数）和预测位置，返回唯一可接管的簇下标或候选数。
    std::size_t replacement(std::size_t matched, bool allow_recovery, double px, double py,
                            const CandidateConfig& config) const;
    // 返回本次主轨自建立以来是否有过可信运动，停车时保留。
    bool hasMoved() const { return primary_.moved; }
    // 返回主轨是否长期局限在小范围内且从未确认运动。
    bool stationary(const CandidateConfig& config) const { return primary_.stationary(config); }

private:
    struct Sample { double x, y, time; float variance_x, variance_y; };
    struct History {
        Sample first{}, anchor{}, last{};
        std::size_t hits = 0;
        bool moving_now = false;  // 短窗口满足接管的运动条件
        bool moved = false;       // 兼顾慢速移动，只有主轨会保留停车前的记录
        std::vector<Sample> recent;
        // 输入一个真实观测，更新连续运动窗口及静止参考位置。
        void add(Sample point, const CandidateConfig& config);
        // 检查当前连续窗口内的净位移、路径长度和方向一致性。
        bool moving(const CandidateConfig& config, double window_s = 0.9) const;
        // 输入运动窗口起点和主要位移轴，判断长薄面可见范围变化是否足以解释质心移动。
        bool slidingFace(std::vector<Sample>::const_iterator start, bool along_x) const;
        // 输入主轨和距离限制，检查短时共存的两簇是否近距离同向移动。
        bool coMovingWith(const History& primary, double max_distance) const;
        // 根据停留时间、观测次数和运动历史判断是否疑似固定物。
        bool stationary(const CandidateConfig& config) const;
    };
    // 同一位置的碎片可能反复断开。独立记录其与运动主轨同时出现的证据，不续接速度。
    struct StaticSpot {
        double x, y, first, last_seen, last_joint;
        std::size_t hits;
        bool confirmed;
        double joint_time = 0;
        // 输入当前观测，判断是否落在该固定物附近。
        bool contains(const Sample& p) const;
    };
    // 输入与运动主轨分开的观测，每帧每处最多累积一次静止证据。
    void observeSpot(const Sample& p, bool confirmed, const CandidateConfig& config);
    // 输入候选历史，返回它是否仍符合已确认的固定干扰记录。
    bool knownStatic(const History& h, bool initializing) const;
    std::vector<StaticSpot> spots_;
    // 前 count_ 项与本帧的簇一一对应，尾部暂存短时漏检的历史。
    std::vector<History> histories_;
    std::size_t count_ = 0;
    History primary_;
};
