#include "vehicleTracker.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

// tracks_ 的下标就是接口约定的 ID，红蓝方映射只在提取器里处理。
static_assert(vehicle_ids::TR_SELF == 0 && vehicle_ids::TR_OTHER == 1 && vehicle_ids::BR_OTHER == 2);

VehicleTracker::VehicleTracker(TrackerConfig config, RegionLookup region)
    : config_(config), region_(std::move(region)) {
    // 参数检验
    for (double value : {config.position_variance, config.velocity_variance, config.tentative_gate_m,
                         config.tentative_timeout_s, config.process_acceleration_std,
                         config.min_measurement_variance, config.max_measurement_variance,
                         config.max_mahalanobis_distance, config.publish_timeout_s, config.reset_timeout_s}) {
        if (!std::isfinite(value) || value <= 0) {
            throw std::invalid_argument("跟踪参数必须为有限正数");
        }
    }
    if (config.publish_timeout_s > config.reset_timeout_s) {
        throw std::invalid_argument("tracker.publish_timeout_s 不能大于 tracker.reset_timeout_s");
    }
    if (config.min_measurement_variance > config.max_measurement_variance) {
        throw std::invalid_argument("检查 tracker 的量测方差上下限");
    }
}

void VehicleTracker::reset() {
    tracks_ = {};
    last_frame_s_.reset();
}

// 通过判断两次观测的距离 来判断
const InitialCandidate* VehicleTracker::selectConsistentCandidate(const std::vector<InitialCandidate>& previous, const std::vector<InitialCandidate>& current) const {
    const InitialCandidate* best = nullptr;
    double best_distance_squared = config_.tentative_gate_m * config_.tentative_gate_m;
    for (const auto& a : previous) {
        for (const auto& b : current) {
            const double dx = b.x - a.x;
            const double dy = b.y - a.y;
            const double distance_squared = dx * dx + dy * dy;
            if (distance_squared <= best_distance_squared) {
                best = &b;
                best_distance_squared = distance_squared;
            }
        }
    }
    return best;
}

// 初始化
TrackStep VehicleTracker::initialize(Tracker& track, const std::vector<const Cluster*>& candidates, double time_s,
                         TrackDebug* debug) {
    // 空帧不抹掉上次观测，但也不能延长它的有效期。
    if (candidates.empty()) return TrackStep::Waiting;
    std::vector<InitialCandidate> current;
    current.reserve(candidates.size());
    for (const auto* c : candidates) current.push_back({c->mean_x, c->mean_y});

    const InitialCandidate* match = nullptr;
    const bool first = track.tentative_candidates.empty();
    const bool in_time = time_s - track.tentative_time_s <= config_.tentative_timeout_s;
    if (!first && in_time) {
        match = selectConsistentCandidate(track.tentative_candidates, current);
    }
    if (!match) {
        track.tentative_candidates = std::move(current);
        track.tentative_time_s = time_s;
        if (first) return TrackStep::First;
        return in_time ? TrackStep::InitTooFar : TrackStep::InitTimeout;
    }
    track.kf.initialize(match->x, match->y, time_s, config_.position_variance,
                        config_.velocity_variance, config_.process_acceleration_std);
    track.last_update_s = time_s;
    // current 与 candidates 顺序相同，显示确认初始化的这一帧所选簇的高度。
    if (debug) debug->matched_mean_z = candidates[match - current.data()]->mean_z;
    track.tentative_candidates.clear();
    return TrackStep::Initialized;
}

// 关联与更新 
TrackStep VehicleTracker::associateAndUpdate(KalmanFilter& kf, const std::vector<const Cluster*>& candidates,
                                             TrackDebug* debug) const {
    if (candidates.empty()) return TrackStep::NoCandidate;
    struct Candidate {
        const Cluster* cluster;
        double rx, ry, d2;
    };
    std::vector<Candidate> filtered_clusters;
    filtered_clusters.reserve(candidates.size());
    bool valid_distance = false;
    for (const auto* c : candidates) {
        // 簇内点并非独立的车辆中心观测，不直接除以点数。单面点云某轴方差可以为零；
        // 下限避免过度相信该轴，上限避免很分散的噪声簇凭借过大的 R 轻易通过门控。
        const double rx = std::clamp<double>(c->variance_x, config_.min_measurement_variance,config_.max_measurement_variance);
        const double ry = std::clamp<double>(c->variance_y, config_.min_measurement_variance,config_.max_measurement_variance);
        // 马氏距离：用预测误差和量测误差共同衡量偏差。S 越小，同样的位移越可疑。
        const Eigen::Vector2d residual = Eigen::Vector2d(c->mean_x, c->mean_y) - kf.position();
        const Eigen::Matrix2d S = kf.predictedMeasurementCovariance(rx, ry);
        const Eigen::LDLT<Eigen::Matrix2d> solver(S);
        if (solver.info() != Eigen::Success || !solver.isPositive()) continue;
        const double d2 = residual.dot(solver.solve(residual));
        if (!std::isfinite(d2) || d2 < 0) continue;
        valid_distance = true;
        // 在门控之前记录最小值，所有候选被拒绝时也能看到离门限差多少。
        if (debug && (!debug->min_d2 || d2 < *debug->min_d2)) debug->min_d2 = d2;
        if (d2 <= config_.max_mahalanobis_distance) {
            filtered_clusters.push_back({c, rx, ry, d2});
        }
    }
    if (debug) debug->passed = filtered_clusters.size();
    if (filtered_clusters.empty()) return valid_distance ? TrackStep::Gated : TrackStep::InvalidDistance;
    // 只保存指向本帧簇的指针，不复制点索引。更新与门控必须使用相同的 R。
    const auto best = std::min_element(filtered_clusters.begin(), filtered_clusters.end(),
        [](const Candidate& a, const Candidate& b) { return a.d2 < b.d2; });
    const bool updated = kf.update(best->cluster->mean_x, best->cluster->mean_y, kf.timestamp_s(), best->rx, best->ry);
    if (updated && debug) debug->matched_mean_z = best->cluster->mean_z;
    return updated ? TrackStep::Updated : TrackStep::UpdateFailed;
}

void VehicleTracker::resetIfExpired(std::size_t id, double time_s, TrackDebug* info) {
    auto& track = tracks_[id];
    if (track.kf.isInitialized() && time_s >= track.last_update_s + config_.reset_timeout_s) {
        track = Tracker{};
        if (info) info->reset = TrackReset::Timeout;
    }
}

bool VehicleTracker::resetIfOutside(std::size_t id, double x, double y, TrackDebug* info) {
    if (!region_ || region_(x, y) == static_cast<int>(id)) return false;
    tracks_[id] = Tracker{};
    if (info) info->reset = TrackReset::OutsideRegion;
    return true;
}

void VehicleTracker::update(const std::vector<Cluster>& clusters, double time_s, TrackerDebug* debug) {
    if (debug) {
        *debug = {};
        debug->gate_d2 = config_.max_mahalanobis_distance;
    }
    // 一帧只处理一次：旧消息既不重复融合，也不增加漏检计数。
    if (!std::isfinite(time_s) || (last_frame_s_ && time_s <= *last_frame_s_)) return;
    last_frame_s_ = time_s;
    std::array<std::vector<const Cluster*>, 3> by_id;
    // 将簇按照id分类
    for (const auto& c : clusters) {
        if (c.id < 0 || static_cast<std::size_t>(c.id) >= tracks_.size()) {
            if (debug) ++debug->unclassified;
            continue;
        }
        if (!std::isfinite(c.mean_x) || !std::isfinite(c.mean_y) ||
            !std::isfinite(c.variance_x) || c.variance_x < 0 ||
            !std::isfinite(c.variance_y) || c.variance_y < 0) {
            if (debug) ++debug->tracks[c.id].invalid;
            continue;
        }
        by_id[c.id].push_back(&c);
    }

    for (std::size_t id = 0; id < tracks_.size(); ++id) {
        auto& track = tracks_[id];
        const auto& candidates = by_id[id];
        auto* info = debug ? &debug->tracks[id] : nullptr;
        if (info) info->candidates = candidates.size();
        resetIfExpired(id, time_s, info);
        if (track.kf.isInitialized()) {
            // 先检查帧尾预测，不能让新观测把已经越界的旧轨迹拉回来。
            if (!track.kf.predictTo(time_s)) {
                if (info) info->step = TrackStep::PredictionFailed;
                continue;
            }
            const auto pos = track.kf.position();
            resetIfOutside(id, pos.x(), pos.y(), info);
        }
        if (!track.kf.isInitialized()) {
            // 重置当帧的合法候选可作为第一次观测，仍需下一次确认。
            const auto step = initialize(track, candidates, time_s, info);
            if (info) info->step = step;
            continue;
        }

        const auto step = associateAndUpdate(track.kf, candidates, info);
        if (info) info->step = step;
        if (step == TrackStep::Updated) {
            // 地面区域绕过 L1，两个合法位置融合后也可能落入 L1。
            const auto pos = track.kf.position();
            if (resetIfOutside(id, pos.x(), pos.y(), info)) {
                if (info) info->matched_mean_z.reset();
                continue;
            }
            track.last_update_s = time_s;
            track.missed_frames = 0;
        } else {
            ++track.missed_frames;  // 仅用于诊断，重置不依赖点云帧率。
        }
        if (info) info->missed = track.missed_frames;
    }
}

std::vector<TrackedTarget> VehicleTracker::snapshot(double time_s, TrackerDebug* debug) {
    if (debug) *debug = {};
    std::vector<TrackedTarget> targets;
    if (!std::isfinite(time_s)) return targets;
    for (std::size_t id = 0; id < tracks_.size(); ++id) {
        auto* info = debug ? &debug->tracks[id] : nullptr;
        resetIfExpired(id, time_s, info);
        const auto& track = tracks_[id];
        if (!track.kf.isInitialized()) continue;
        // 只外推副本，避免 40 Hz 定时器把滤波时间推到下一帧点云之前。
        const auto estimate = track.kf.propagatedTo(time_s);
        if (!estimate) continue;
        const double x = estimate->state(0), y = estimate->state(1);
        // 即使已停止发布，保留期间的越界也要立即重置。
        if (resetIfOutside(id, x, y, info)) continue;
        if (time_s >= track.last_update_s + config_.publish_timeout_s) continue;
        targets.push_back({static_cast<std::uint8_t>(id), x, y, time_s - track.last_update_s});
    }
    return targets;
}
