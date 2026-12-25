#include "fieldRegions.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"
#include <pcl/common/point_tests.h>
#include <stdexcept>

FieldRegions::FieldRegions(const FieldConfig& config, bool isRed)
    : config_(config), isRed_(isRed) {
    if (!(config.bounds.min_x < config.bounds.max_x && config.bounds.min_y < config.bounds.max_y &&
          config.z_min < config.z_max && std::isfinite(config.z_min) && std::isfinite(config.z_max) &&
          std::isfinite(config.transfer_surface_z))) {
        throw std::invalid_argument("场地范围或传递区台面高度无效");
    }
}

Rect FieldRegions::towerExclusion(const Rect& tower, double margin) {
    if (!std::isfinite(margin) || margin < 0)
        throw std::invalid_argument("extraction.tower_exclusion_margin 必须为非负有限数");
    return Rect(tower.min_x - margin, tower.min_y - margin, tower.max_x + margin, tower.max_y + margin);
}

RoiClouds FieldRegions::roiProcess(const CloudT& input, float block_min_z) const {
    RoiClouds roi;
    roi.vehicles->reserve(input.size());
    roi.vehicles->header = roi.transfer->header = input.header;
    const auto& field = bounds();
    const auto& own = ownTransfer();
    const auto& other = isRed_ ? config_.transfer_blue : config_.transfer_red;
    for (const auto& point : input) {
        if (!pcl::isFinite(point) || point.x < field.min_x || point.x >= field.max_x ||
            point.y < field.min_y || point.y >= field.max_y) continue;

        // 两侧传递区含边界，均不参与车辆聚类。块分支只看己方台面以上的点。
        if (own.contains(point.x, point.y)) {
            if (point.z >= block_min_z) roi.transfer->push_back(point);
            continue;
        }
        if (other.contains(point.x, point.y) || point.z < config_.z_min || point.z > config_.z_max) continue;
        const bool excluded = std::any_of(config_.exclude.begin(), config_.exclude.end(),
            [&](const Rect& rect) { return rect.contains(point.x, point.y); });
        if (!excluded) roi.vehicles->push_back(point);
    }
    return roi;
}

// 观测和预测共用区域规则。剔除区只在点云 ROI 阶段使用，不是车辆活动边界。
int FieldRegions::vehicleIdAt(double x, double y) const {
    if (!bounds().contains(x, y)) return -1;
    if (config_.total_l1.contains(x, y)) return vehicle_ids::BR_OTHER;
    const bool red = config_.ground_red.contains(x, y);
    const bool blue = config_.ground_blue.contains(x, y);
    if (red == blue) return -1;  // 地面中线或未覆盖的区域无法唯一判定阵营。
    return red == isRed_ ? vehicle_ids::TR_SELF : vehicle_ids::TR_OTHER;
}

void FieldRegions::setClusterId(std::vector<Cluster>& clusters) const {
    for (auto& cluster : clusters) cluster.id = vehicleIdAt(cluster.mean_x, cluster.mean_y);
}
