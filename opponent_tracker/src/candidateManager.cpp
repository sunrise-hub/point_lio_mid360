#include "candidateManager.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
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
    moving_now = moving(config);
    moved = moving_now || (last.time - recent.front().time > 0.9 && moving(config, 2.0));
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
    if (distance < 0.85 * path || forward < 3) return false;

    return !slidingFace(start, std::abs(dx) > std::abs(dy));
}

bool CandidateManager::History::slidingFace(std::vector<Sample>::const_iterator start, bool along_x) const {
    // 只检查沿场地轴线的长薄面，法向也发生移动时保留运动证据。
    double min_along = std::numeric_limits<double>::infinity(), max_along = 0;
    int thin = 0;
    for (auto it = start; it != recent.end(); ++it) {
        const double along = along_x ? it->variance_x : it->variance_y;
        const double across = along_x ? it->variance_y : it->variance_x;
        const double offset = along_x ? it->y - start->y : it->x - start->x;
        if (std::abs(offset) > 0.06) return false;
        if (along > 16 * across) {
            ++thin;
            min_along = std::min(min_along, along);
            max_along = std::max(max_along, along);
        }
    }
    // 直行车辆也可能只露出一个面。沿运动方向的点云宽度稳定时仍认可运动。
    return thin * 4 >= (recent.end() - start) * 3 && std::sqrt(max_along) - std::sqrt(min_along) >= 0.05;
}

bool CandidateManager::History::coMovingWith(const History& primary, double max_distance) const {
    // 共存只放行短时间内分裂出的两部分，首尾均需有成对观测。
    if (recent.empty() || primary.last.time - first.time > 0.5 || recent.front().time != first.time) return false;
    auto a = std::find_if(primary.recent.begin(), primary.recent.end(), [&](const Sample& s) {
        return s.time == first.time;
    });
    if (primary.recent.end() - a < 3) return false;
    auto b = recent.begin();
    const double ox = first.x - a->x, oy = first.y - a->y;
    for (auto it = a; it != primary.recent.end(); ++it, ++b) {
        if (b == recent.end() || b->time != it->time || std::hypot(b->x - it->x, b->y - it->y) > max_distance ||
            std::hypot(b->x - it->x - ox, b->y - it->y - oy) > 0.20) return false;
    }
    const double ax = primary.last.x - a->x, ay = primary.last.y - a->y;
    const double bx = (b - 1)->x - first.x, by = (b - 1)->y - first.y;
    // 用位移向量夹角的余弦判断同向，两簇都需有足够的实际位移。
    const double da = std::hypot(ax, ay), db = std::hypot(bx, by);
    return da >= 0.08 && db >= 0.08 && ax * bx + ay * by >= 0.8 * da * db;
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
        next[i].add({clusters[i]->mean_x, clusters[i]->mean_y, time_s,
                     clusters[i]->variance_x, clusters[i]->variance_y}, config);
    for (std::size_t j = 0; j < histories_.size(); ++j) {
        if (used[j] || time_s - histories_[j].last.time > history_timeout_s) continue;
        histories_[j].recent.clear();
        next.push_back(std::move(histories_[j]));
    }
    histories_ = std::move(next);

    // 只用本帧观测刷新固定物。与主轨独立共存越久，允许的遮挡越久，最多 8 秒。
    spots_.erase(std::remove_if(spots_.begin(), spots_.end(), [&](const StaticSpot& spot) {
        const double keep_s = spot.confirmed ? std::clamp(spot.joint_time * 0.25, 1.0, 8.0) : 1.0;
        return time_s - spot.last_seen > keep_s;
    }), spots_.end());
    for (auto& spot : spots_) {
        if (!spot.confirmed) continue;
        for (std::size_t i = 0; i < count_; ++i) {
            const auto& h = histories_[i];
            if (!h.moved && spot.contains(h.last)) {
                spot.last_seen = time_s;
                break;
            }
        }
    }
}

bool CandidateManager::StaticSpot::contains(const Sample& p) const {
    return std::hypot(x - p.x, y - p.y) <= static_radius_m;
}

void CandidateManager::observeSpot(const Sample& p, bool confirmed, const CandidateConfig& config) {
    auto it = std::find_if(spots_.begin(), spots_.end(), [&](const StaticSpot& s) { return s.contains(p); });
    if (it == spots_.end()) {
        spots_.push_back({p.x, p.y, p.time, p.time, p.time, 1, confirmed});
        return;
    }
    auto& s = *it;
    if (p.time > s.last_joint) {
        // 间断期间不累计共存时长。确认后锁定中心，避免跟着经过的车移动。
        s.joint_time += std::min(max_gap_s, p.time - s.last_joint);
        s.last_joint = s.last_seen = p.time;
        ++s.hits;
        if (!s.confirmed) {
            s.x += (p.x - s.x) / s.hits;
            s.y += (p.y - s.y) / s.hits;
        }
    }
    s.confirmed = s.confirmed || confirmed || (s.hits >= 10 && p.time - s.first >= config.stationary_time_s);
}

bool CandidateManager::knownStatic(const History& h, bool initializing) const {
    return !h.moved && std::any_of(spots_.begin(), spots_.end(), [&](const StaticSpot& s) {
        if (!s.confirmed) return false;
        // 长期共存的固定物边缘容易断成小簇。只在重建时留出余量，已有主轨仍用原范围。
        if (initializing && s.joint_time >= 8.0) return std::hypot(h.last.x - s.x, h.last.y - s.y) <= 0.50;
        return s.contains(h.last);
    });
}

void CandidateManager::accept(std::size_t index, Association mode, const CandidateConfig& config) {
    // C 已证实旧主轨与运动候选同时存在。B 漏检时无法作此判断。
    if (mode == Association::ReplaceStatic) observeSpot(primary_.last, true, config);
    const bool takeover = mode != Association::Normal;
    if (takeover) primary_ = {};
    // 只有已选中的主轨需要记住停车前的运动，备选只看最近窗口。
    const bool keep_motion = primary_.moved;
    primary_.add(histories_[index].last, config);
    primary_.moved = keep_motion || primary_.moved || takeover || histories_[index].moving_now;
    if (!primary_.moved) return;
    for (std::size_t i = 0; i < count_; ++i) {
        const auto& h = histories_[i];
        if (h.moved || std::hypot(h.last.x - primary_.last.x, h.last.y - primary_.last.y) <= separation_m) continue;
        observeSpot(h.last, h.stationary(config), config);
    }
}

InitPriority CandidateManager::initPriority(std::size_t i, const CandidateConfig& config) const {
    const auto& h = histories_[i];
    if (h.moving_now) return InitPriority::Moving;
    if (knownStatic(h, true)) return InitPriority::Excluded;
    return h.stationary(config) ? InitPriority::Stationary : InitPriority::Normal;
}

bool CandidateManager::continuesPrimary(std::size_t i) const {
    const auto& samples = histories_[i].recent;
    const auto& accepted = primary_.recent;
    if (!primary_.moved || samples.size() < 4 || accepted.size() < 3) return false;
    // 两边都保留原始观测，跳过候选的当前帧后逐帧对照，无需浮点容差。
    for (std::size_t k = 1; k <= 3; ++k) {
        const auto& a = samples[samples.size() - 1 - k];
        const auto& b = accepted[accepted.size() - k];
        if (a.time != b.time || a.x != b.x || a.y != b.y) return false;
    }
    return true;
}

bool CandidateManager::independentStatic(std::size_t i, const CandidateConfig& config) const {
    const auto& h = histories_[i];
    const auto& p = primary_.last;
    if (std::hypot(h.last.x - p.x, h.last.y - p.y) <= static_radius_m) return false;
    return knownStatic(h, false) || (h.first.time < p.time && h.stationary(config));
}

std::size_t CandidateManager::replacement(std::size_t matched, bool allow_recovery, double px, double py,
                                           const CandidateConfig& config) const {
    const auto& p = primary_.last;
    // C 只在主轨仍关联到固定物时生效。漏检一律走约束更严的 B。
    const bool fixed = matched < count_ && stationary(config) && !histories_[matched].moving_now &&
                       std::hypot(histories_[matched].last.x - primary_.anchor.x,
                                  histories_[matched].last.y - primary_.anchor.y) <= static_radius_m;
    if (!fixed && !allow_recovery) return count_;
    std::size_t chosen = count_;
    for (std::size_t i = 0; i < count_; ++i) {
        const auto& h = histories_[i];
        if (i == matched || !h.moving_now) continue;
        if (fixed) {
            // 不把固定目标近旁的小幅分裂当作另一辆车。
            if (std::hypot(h.last.x - p.x, h.last.y - p.y) <= separation_m) continue;
        } else {
            // B 同帧或之后出现的候选沿用原门限，提前出现的还须证明共存时同向。
            if ((h.first.time < p.time && !h.coMovingWith(primary_, config.takeover_origin_m)) ||
                std::hypot(h.first.x - p.x, h.first.y - p.y) > config.takeover_origin_m ||
                std::hypot(h.last.x - p.x, h.last.y - p.y) > recovery_limit_m ||
                std::hypot(h.last.x - px, h.last.y - py) > recovery_limit_m) continue;
        }
        if (chosen != count_) return count_;  // 两条都像，先不切
        chosen = i;
    }
    return chosen;
}
