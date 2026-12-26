#include "pipelineDebug.hpp"
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace {
constexpr const char* names[] = {"TR_SELF", "TR_OTHER", "BR_OTHER"};

const char* resetReason(TrackReset reason) {
    return reason == TrackReset::OutsideRegion ? "越界重置" : "超时重置";
}

const char* describe(TrackStep step) {
    switch (step) {
        case TrackStep::Ignored: return "时间戳无效或未递增";
        case TrackStep::Waiting: return "未初始化且无候选";
        case TrackStep::First: return "首次观测";
        case TrackStep::InitTimeout: return "初始化超时，重新暂存";
        case TrackStep::InitTooFar: return "初始化位移过大，重新暂存";
        case TrackStep::Initialized: return "初始化成功";
        case TrackStep::NoCandidate: return "无有效候选，仅预测";
        case TrackStep::PredictionFailed: return "预测失败";
        case TrackStep::InvalidDistance: return "协方差或距离无效";
        case TrackStep::Gated: return "马氏门控拒绝";
        case TrackStep::UpdateFailed: return "滤波更新失败";
        case TrackStep::Recovered: return "B 漏检接管，重建主轨";
        case TrackStep::ReplacedStatic: return "C 固定物让位，重建主轨";
        case TrackStep::InitStaticRejected: return "排除独立固定物，等待初始化";
        case TrackStep::StaticRejected: return "排除独立固定物，仅预测";
        case TrackStep::Updated: return "关联成功";
    }
    return "未知";
}
}  // namespace

PipelineDebug::PipelineDebug(rclcpp::Node& node)
    : enabled(node.declare_parameter<bool>("debug.enabled", true)),
      rviz(node.declare_parameter<bool>("debug.rviz", true) && enabled),
      tracker(node.declare_parameter<bool>("debug.tracker", true) && enabled),
      transfer(node.declare_parameter<bool>("debug.transfer", true) && enabled),
      timing(node.declare_parameter<bool>("debug.timing", true) && enabled),
      logger_(node.get_logger()), interval_(node.declare_parameter<int>("debug.log_interval_ms", 1000)) {
    if (interval_.count() <= 0) throw std::invalid_argument("debug.log_interval_ms 必须为正数");
}

void PipelineDebug::beginFrame(Clock::time_point start) {
    if (!timing) return;
    start_ = last_ = start;
    mark(Transform);
}

void PipelineDebug::mark(Stage stage) {
    if (!timing) return;
    const auto now = Clock::now();
    sum_ms_[stage] += std::chrono::duration<double, std::milli>(now - last_).count();
    last_ = now;
}

bool PipelineDebug::finishFrame(const TrackerDebug& info) {
    if (!enabled) return false;
    mark(Publish);
    const auto now = timing ? last_ : Clock::now();
    const bool periodic = now >= next_log_;
    if (periodic) next_log_ = now + interval_;
    if (tracker) logTracks(info, periodic);
    if (!timing) return periodic;

    ++frames_;
    const double elapsed = std::chrono::duration<double, std::milli>(last_ - start_).count();
    peak_ms_ = std::max(peak_ms_, elapsed);
    if (periodic) {
        double total = 0;
        for (auto& value : sum_ms_) {
            value /= frames_;
            total += value;
        }
        RCLCPP_INFO(logger_, "耗时(ms) %zu 帧均值 转换补偿=%.3f 差分=%.3f ROI=%.3f 几何=%.3f 车辆聚类分类=%.3f "
                    "Tracker=%.3f 块聚类=%.3f 块检测=%.3f 发布显示=%.3f 总计=%.3f 整帧峰值=%.3f",
                    frames_, sum_ms_[Transform], sum_ms_[Diff], sum_ms_[Roi], sum_ms_[Geometry], sum_ms_[VehicleCluster],
                    sum_ms_[Tracking], sum_ms_[BlockCluster], sum_ms_[Detection], sum_ms_[Publish], total, peak_ms_);
        sum_ms_.fill(0);
        frames_ = 0;
        peak_ms_ = 0;
    }
    return periodic;
}

void PipelineDebug::logSnapshotResets(const TrackerDebug& info) const {
    for (std::size_t id = 0; id < info.tracks.size(); ++id) {
        const auto reason = info.tracks[id].reset;
        if (reason) RCLCPP_INFO(logger_, "Tracker %s 定时器%s", names[id], resetReason(*reason));
    }
}

void PipelineDebug::logTracks(const TrackerDebug& info, bool periodic) {
    if (periodic && info.unclassified) RCLCPP_INFO(logger_, "Tracker 未分类簇=%zu", info.unclassified);
    for (std::size_t id = 0; id < info.tracks.size(); ++id) {
        const auto& t = info.tracks[id];
        if (!periodic && !t.reset && !t.preferred_continuity && previous_[id] == t.step) continue;
        previous_[id] = t.step;
        std::ostringstream text;
        text << names[id] << " " << describe(t.step) << " 候选=" << t.candidates;
        if (t.invalid) text << " 无效量测=" << t.invalid;
        if (t.min_d2) {
            text << std::fixed << std::setprecision(3) << " 最小d²=" << *t.min_d2
                 << " 门限=" << info.gate_d2 << " 通过=" << t.passed;
        }
        if (t.preferred_continuity) text << " 门内延续原簇";
        if (t.static_rejected) text << " 固定物排除=" << t.static_rejected;
        if (t.has_moved) text << " 曾运动";
        if (t.stationary) text << " 疑似固定物";
        if (t.missed) text << " 连续漏检=" << t.missed;
        if (t.reset) text << " " << resetReason(*t.reset);
        RCLCPP_INFO(logger_, "Tracker %s", text.str().c_str());
    }
}
