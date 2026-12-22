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

// 这里的判断逻辑很简单，只要在L1区域就认为是对方的BR，其他情况根据是否在自家地面区域来判断是自家TR还是对方TR。有一个情况没有覆盖到，就是一开始Br是在地面的，这样子无法得到br的正确id.（不过这种情况下，决策应该也不需要吧）
void FieldRegions::setClusterId(std::vector<Cluster>& clusters) const {
    for (auto& cluster : clusters) {
        const float x = cluster.mean_x, y = cluster.mean_y;
        if (config_.total_l1.contains(x, y)) {
            cluster.id = vehicle_ids::BR_OTHER;
            continue;
        }
        const bool red = config_.ground_red.contains(x, y);
        const bool blue = config_.ground_blue.contains(x, y);
        // 中线或未覆盖的区域无法唯一判定阵营。
        if (red == blue) cluster.id = -1;
        else cluster.id = (red == isRed_) ? vehicle_ids::TR_SELF : vehicle_ids::TR_OTHER;
    }
}
