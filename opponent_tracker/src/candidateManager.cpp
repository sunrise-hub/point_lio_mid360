#include "candidateManager.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace {
constexpr double history_timeout_s = 0.35;  // 短时漏检保留起点和静止历史
constexpr double recovery_limit_m = 1.15;  // B 需同时接近末次观测和当前预测
constexpr double separation_m = 0.65;      // C 与固定主轨的最小间距
constexpr double max_gap_s = 0.16;        // 约 10 Hz，漏掉一帧就重新积累运动证据
constexpr double max_step_m = 0.24;       // 防止一次跳簇被算作运动
constexpr double static_radius_m = 0.35;  // 允许墙面、单面观测中心有一定抖动
}

void CandidateManager::History::add(Sample point, const CandidateConfig& config) {
    if (!hits) first = point;
    if (!hits || std::hypot(point.x - anchor.x, point.y - anchor.y) > static_radius_m) {
        anchor = point;
        hits = 0;
    }
    ++hits;
    if (point.time - last.time > max_gap_s || std::hypot(point.x - last.x, point.y - last.y) > max_step_m)
        recent.clear();
    recent.erase(recent.begin(), std::find_if(recent.begin(), recent.end(), [&](const Sample& p) {
        return point.time - p.time <= 2.0;
    }));
    recent.push_back(point);
    last = point;
    // 停车保护兼顾缓慢移动。主动接管只使用较短的连续窗口。
    moved = moved || moving(config) || (last.time - recent.front().time > 0.9 && moving(config, 2.0));
}

bool CandidateManager::History::moving(const CandidateConfig& config, double window_s) const {
    const auto start = std::find_if(recent.begin(), recent.end(), [&](const Sample& p) {
        return last.time - p.time <= window_s;
    });
    if (recent.end() - start < 7 || last.time - start->time < 0.55) return false;
    const double dx = last.x - start->x, dy = last.y - start->y;
    const double distance = std::hypot(dx, dy);
    if (distance < config.motion_distance_m) return false;
    double path = 0;
    int forward = 0;
    for (auto it = start + 1; it != recent.end(); ++it) {
        const double x = it->x - (it - 1)->x, y = it->y - (it - 1)->y;
        path += std::hypot(x, y);
        if (x * dx + y * dy > 0.012 * distance) ++forward;
    }
    // 来回抖动的总路程很长，但净位移小。还需至少三步明显向前。
    return distance >= 0.85 * path && forward >= 3;
}

bool CandidateManager::History::stationary(const CandidateConfig& config) const {
    return !moved && hits >= 10 && last.time - anchor.time >= config.stationary_time_s;
}

void CandidateManager::update(const std::vector<const Cluster*>& clusters, double time_s,
                              const CandidateConfig& config) {
    struct Pair { double distance; std::size_t current, previous; };
    std::vector<Pair> pairs;
    count_ = clusters.size();
    for (std::size_t j = 0; j < histories_.size(); ++j) {
        const auto& last = histories_[j].last;
        if (time_s - last.time > history_timeout_s) continue;
        for (std::size_t i = 0; i < count_; ++i) {
            const auto* c = clusters[i];
            const double d = std::hypot(c->mean_x - last.x, c->mean_y - last.y);
            if (d <= max_step_m) pairs.push_back({d, i, j});
        }
    }
    std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.distance < b.distance; });
    std::vector<History> next(count_);
    std::vector<bool> used(histories_.size());
    for (const auto& pair : pairs) {
        if (used[pair.previous] || next[pair.current].hits) continue;
        next[pair.current] = std::move(histories_[pair.previous]);
        used[pair.previous] = true;
    }
    for (std::size_t i = 0; i < count_; ++i)
        next[i].add({clusters[i]->mean_x, clusters[i]->mean_y, time_s}, config);
    for (std::size_t j = 0; j < histories_.size(); ++j) {
        if (used[j] || time_s - histories_[j].last.time > history_timeout_s) continue;
        histories_[j].recent.clear();
        next.push_back(std::move(histories_[j]));
    }
    histories_ = std::move(next);
}

void CandidateManager::accept(std::size_t index, bool takeover, const CandidateConfig& config) {
    if (takeover) primary_ = {};
    primary_.add(histories_[index].last, config);
    if (takeover || histories_[index].moving(config)) primary_.moved = true;
}

bool CandidateManager::independentStatic(std::size_t i, const CandidateConfig& config) const {
    const auto& h = histories_[i];
    const auto& p = primary_.last;
    return h.first.time < p.time && h.stationary(config) &&
           std::hypot(h.last.x - p.x, h.last.y - p.y) > static_radius_m;
}

std::size_t CandidateManager::replacement(std::size_t matched, bool allow_recovery, double px, double py,
                                           const CandidateConfig& config) const {
    const auto& p = primary_.last;
    // C 只在主轨仍关联到固定物时生效。漏检一律走约束更严的 B。
    const bool fixed = matched < count_ && stationary(config) && !histories_[matched].moving(config) &&
                       std::hypot(histories_[matched].last.x - primary_.anchor.x,
                                  histories_[matched].last.y - primary_.anchor.y) <= static_radius_m;
    if (!fixed && !allow_recovery) return count_;
    std::size_t chosen = count_;
    for (std::size_t i = 0; i < count_; ++i) {
        const auto& h = histories_[i];
        if (i == matched || !h.moving(config)) continue;
        if (fixed) {
            // 不把固定目标近旁的小幅分裂当作另一辆车。
            if (std::hypot(h.last.x - p.x, h.last.y - p.y) <= separation_m) continue;
        } else {
            // B 允许最后一次观测时刚分裂出的簇，拒绝此前已独立存在的候选。
            if (h.first.time < p.time || std::hypot(h.first.x - p.x, h.first.y - p.y) > config.takeover_origin_m ||
                std::hypot(h.last.x - p.x, h.last.y - p.y) > recovery_limit_m ||
                std::hypot(h.last.x - px, h.last.y - py) > recovery_limit_m) continue;
        }
        if (chosen != count_) return count_;  // 两条都像，先不切
        chosen = i;
    }
    return chosen;
}
