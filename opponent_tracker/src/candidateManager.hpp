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

// 每个车辆 ID 一份。输入逐帧的簇均值，一对一续接短历史，再为主轨提供接管判断。
// 仅保存 map 平面坐标和时间，不持有点云、帧内指针或额外的卡尔曼滤波器。
class CandidateManager {
public:
    // 输入本帧同 ID 的簇和时间，更新全部候选，空帧也会中断连续观测。
    void update(const std::vector<const Cluster*>& clusters, double time_s, const CandidateConfig& config);
    // 输入本帧主轨确认的簇下标，记录真实观测。接管时重新开始主轨历史。
    void accept(std::size_t index, bool takeover, const CandidateConfig& config);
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
    struct Sample { double x, y, time; };
    struct History {
        Sample first{}, anchor{}, last{};
        std::size_t hits = 0;
        bool moved = false;
        std::vector<Sample> recent;
        // 输入一个真实观测，更新连续运动窗口及静止参考位置。
        void add(Sample point, const CandidateConfig& config);
        // 检查当前连续窗口内的净位移、路径长度和方向一致性。
        bool moving(const CandidateConfig& config, double window_s = 0.9) const;
        // 根据停留时间、观测次数和运动历史判断是否疑似固定物。
        bool stationary(const CandidateConfig& config) const;
    };
    // 前 count_ 项与本帧的簇一一对应，尾部暂存短时漏检的历史。
    std::vector<History> histories_;
    std::size_t count_ = 0;
    History primary_;
};
