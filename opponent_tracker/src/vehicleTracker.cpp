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
                         config.max_mahalanobis_distance, config.publish_timeout_s, config.reset_timeout_s,
                         config.candidate.motion_distance_m, config.candidate.stationary_time_s,
                         config.candidate.takeover_delay_s, config.candidate.takeover_origin_m}) {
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

void Tracker::resetPrimary() {
    kf = KalmanFilter{};
    missed_frames = 0;
    last_update_s = 0;
    tentative_candidates.clear();
    tentative_time_s = 0;
    history.resetPrimary();
}

const InitialCandidate* VehicleTracker::selectConsistentCandidate(
    const std::vector<InitialCandidate>& previous, const std::vector<InitialCandidate>& current) const {
    const InitialCandidate* best = nullptr;
    const double gate_squared = config_.tentative_gate_m * config_.tentative_gate_m;
    double best_distance_squared = gate_squared;
    for (const auto& a : previous) {
        for (const auto& b : current) {
            const double dx = b.x - a.x;
            const double dy = b.y - a.y;
            const double distance_squared = dx * dx + dy * dy;
            if (distance_squared > gate_squared) continue;
            if (!best || b.priority > best->priority ||
                (b.priority == best->priority && distance_squared <= best_distance_squared)) {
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
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto priority = track.history.initPriority(i, config_.candidate);
        if (priority == InitPriority::Excluded) {
            if (debug) ++debug->static_rejected;
            continue;
        }
        current.push_back({candidates[i]->mean_x, candidates[i]->mean_y, priority, i});
    }
    if (current.empty()) return TrackStep::InitStaticRejected;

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
    track.history.accept(match->index, Association::Normal, config_.candidate);
    if (debug) {
        debug->matched_mean_z = candidates[match->index]->mean_z;
        debug->has_moved = track.history.hasMoved();
    }
    track.tentative_candidates.clear();
    return TrackStep::Initialized;
}

// 关联与更新 
TrackStep VehicleTracker::associateAndUpdate(Tracker& track, const std::vector<const Cluster*>& candidates,
                                             TrackDebug* debug) const {
    if (candidates.empty()) return TrackStep::NoCandidate;
    auto& kf = track.kf;
    struct Candidate {
        std::size_t index;
        double rx, ry, d2;
    };
    std::vector<Candidate> filtered_clusters;
    filtered_clusters.reserve(candidates.size());
    bool valid_distance = false;
    std::size_t rejected = 0;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const auto* c = candidates[i];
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
            // 漏检后预测协方差会增大，不能顺势把旁边长期独立的固定物接到旧速度上。
            if (track.history.independentStatic(i, config_.candidate)) ++rejected;
            else filtered_clusters.push_back({i, rx, ry, d2});
        }
    }
    if (debug) {
        debug->passed = filtered_clusters.size() + rejected;
        debug->static_rejected = rejected;
    }
    // A 默认沿用最小 d² 关联。先决定是否接管，再更新一次滤波器。
    auto best = std::min_element(filtered_clusters.begin(), filtered_clusters.end(),
        [](const Candidate& a, const Candidate& b) { return a.d2 < b.d2; });
    // 只在门内且分数接近时保护持续关联，避免分裂出的新簇因一次小优势抢走主轨。
    constexpr double continuity_margin_d2 = 1.4;
    if (filtered_clusters.size() > 1 && !track.history.continuesPrimary(best->index)) {
        for (auto it = filtered_clusters.begin(); it != filtered_clusters.end(); ++it) {
            if (it->d2 <= best->d2 + continuity_margin_d2 && track.history.continuesPrimary(it->index)) {
                best = it;
                if (debug) debug->preferred_continuity = true;
                break;
            }
        }
    }
    const bool missed = best == filtered_clusters.end();
    const double now = kf.timestamp_s();
    const bool recover = missed && valid_distance && track.missed_frames + 1 >= 5 &&
        now >= track.last_update_s + std::max(config_.publish_timeout_s, config_.candidate.takeover_delay_s);
    const auto pos = kf.position();
    const auto next = track.history.replacement(missed ? candidates.size() : best->index, recover,
                                                pos.x(), pos.y(), config_.candidate);
    if (next < candidates.size()) {
        const auto* c = candidates[next];
        // B/C 均用新簇重建，旧主轨的速度和协方差不能带过去。
        kf.initialize(c->mean_x, c->mean_y, now, config_.position_variance,
                      config_.velocity_variance, config_.process_acceleration_std);
        track.history.accept(next, missed ? Association::Recovery : Association::ReplaceStatic, config_.candidate);
        if (debug) debug->matched_mean_z = c->mean_z;
        return missed ? TrackStep::Recovered : TrackStep::ReplacedStatic;
    }
    if (missed) {
        if (rejected) return TrackStep::StaticRejected;
        return valid_distance ? TrackStep::Gated : TrackStep::InvalidDistance;
    }
    const auto* c = candidates[best->index];
    if (!kf.update(c->mean_x, c->mean_y, now, best->rx, best->ry)) return TrackStep::UpdateFailed;
    track.history.accept(best->index, Association::Normal, config_.candidate);
    if (debug) debug->matched_mean_z = c->mean_z;
    return TrackStep::Updated;
}

void VehicleTracker::resetIfExpired(std::size_t id, double time_s, TrackDebug* info) {
    auto& track = tracks_[id];
    if (track.kf.isInitialized() && time_s >= track.last_update_s + config_.reset_timeout_s) {
        track.resetPrimary();
        if (info) info->reset = TrackReset::Timeout;
    }
}

bool VehicleTracker::resetIfOutside(std::size_t id, double x, double y, TrackDebug* info) {
    if (!region_ || region_(x, y) == static_cast<int>(id)) return false;
    tracks_[id].resetPrimary();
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
        track.history.update(candidates, time_s, config_.candidate);
        if (!track.kf.isInitialized()) {
            // 重置当帧的合法候选可作为第一次观测，仍需下一次确认。
            const auto step = initialize(track, candidates, time_s, info);
            if (info) info->step = step;
            continue;
        }

        const auto step = associateAndUpdate(track, candidates, info);
        if (info) info->step = step;
        if (step == TrackStep::Updated || step == TrackStep::Recovered || step == TrackStep::ReplacedStatic) {
            // 地面区域绕过 L1，两个合法位置融合后也可能落入 L1。
            const auto pos = track.kf.position();
            if (resetIfOutside(id, pos.x(), pos.y(), info)) {
                if (info) info->matched_mean_z.reset();
                continue;
            }
            track.last_update_s = time_s;
            track.missed_frames = 0;
        } else {
            ++track.missed_frames;  // B 需要连续漏检，超时重置仍只看时间。
        }
        if (info) {
            info->missed = track.missed_frames;
            info->has_moved = track.history.hasMoved();
            info->stationary = track.history.stationary(config_.candidate);
        }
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
