#include "blockDetector.hpp"

#include <stdexcept>

BlockDetector::BlockDetector(Rect zone, double surface_z, BlockDetectorConfig config)
    : zone_(zone), config_(config), min_point_z_(surface_z + config.min_height), surface_low_(surface_z - config.surface_tolerance), surface_high_(surface_z + config.surface_tolerance) {
    if (!std::isfinite(min_point_z_) || !std::isfinite(surface_low_) || !std::isfinite(surface_high_) ||
        !(config.surface_tolerance >= 0 && min_point_z_ > surface_high_) ||
        !(config.min_visible_ratio > 0 && config.min_visible_ratio <= 1) ||
        !std::isfinite(config.surface_grid_size) || config.surface_grid_size <= 0) {
        throw std::invalid_argument("传递区参数无效，请检查高度范围是否重叠、栅格边长和可见比例");
    }
    const double w = std::ceil((zone.max_x - zone.min_x) / config.surface_grid_size);
    const double h = std::ceil((zone.max_y - zone.min_y) / config.surface_grid_size);
    if (!(w > 0 && h > 0 && w * h <= std::numeric_limits<int>::max())) {
        throw std::invalid_argument("传递区台面栅格数超出索引范围");
    }
    width_ = static_cast<int>(w);
    height_ = static_cast<int>(h);
}

BlockResult BlockDetector::detect(const CloudT& map_cloud, const std::vector<Cluster>& clusters,
                                  SurfaceCoverage* coverage) const {
    BlockResult result;
    // 调试关闭时有簇便跳过台面检查，无簇时达到阈值就可以结束扫描。
    const bool visible = (clusters.empty() || coverage) && isSurfaceVisible(map_cloud, coverage);
    if (clusters.empty()) {
        // 台面通常已被背景差分去掉，需要检查原始点云。看不清时不能判空。
        if (visible) result.state = BlockState::EMPTY;
        return result;
    }
    result.state = BlockState::OCCUPIED;
    result.positions.reserve(clusters.size());
    for (const auto& cluster : clusters) {
        result.positions.push_back({cluster.mean_x, cluster.mean_y});
    }
    return result;
}

bool BlockDetector::isSurfaceVisible(const CloudT& map_cloud, SurfaceCoverage* coverage) const {
    std::vector<bool> seen(width_ * height_, false);
    int visible = 0;
    for (const auto& point : map_cloud) {
        if (!(point.z >= surface_low_ && point.z <= surface_high_ && zone_.contains(point.x, point.y))) continue;
        // 区域包含上边界，边界点归入最后一格。同一格即使有很多回波也只计一次。
        const int x = std::min(width_ - 1, static_cast<int>((point.x - zone_.min_x) / config_.surface_grid_size));
        const int y = std::min(height_ - 1, static_cast<int>((point.y - zone_.min_y) / config_.surface_grid_size));
        const int index = y * width_ + x;
        if (seen[index]) continue;
        seen[index] = true;
        ++visible;
        if (!coverage && static_cast<double>(visible) / seen.size() >= config_.min_visible_ratio) return true;
    }
    if (coverage) *coverage = {visible, width_ * height_, config_.min_visible_ratio};
    return static_cast<double>(visible) / seen.size() >= config_.min_visible_ratio;
}
