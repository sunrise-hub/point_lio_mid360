#pragma once

#include "../cloudExtraction.hpp"
#include <array>

// 试验参数。距离单位 m，角度单位 °，缺少新参数的旧录包默认走原流程。
struct GeometryConfig {
    bool enabled = false;
    double l1_z = 0.60, l2_z = 0.90, l2_half_size = 1.50;
    double floor_search = 0.18, floor_tolerance = 0.035, max_tilt_deg = 3.0;
    double wall_search = 0.60, wall_tolerance = 0.045, max_yaw_deg = 7.0;
    double min_wall_span = 1.20;
};

struct GeometryStats {
    int floors = 0, walls = 0;
    std::size_t floor_points = 0, wall_points = 0;
    double max_height_error = 0, max_wall_shift = 0, max_yaw_deg = 0;
};

// 对差分前的 map 点云做局部配准：每个水平面只估计倾斜和高度，每面墙只估计
// 法向平移和偏航。将先验面移到观测位置，仅清理车辆 ROI，不改 TF 或目标坐标。
class FieldGeometry {
public:
    // 用场地边界和 L1 范围构造三级台面及两层有限侧壁，检查配置。
    FieldGeometry(const GeometryConfig& config, Rect bounds, Rect l1);
    // 用完整观测拟合背景，在车辆 ROI 中原地去掉残留，返回统计及可选的被删点云。
    GeometryStats filter(const CloudT& current, CloudT& vehicles, CloudT* removed = nullptr) const;

private:
    GeometryConfig config_;
    std::array<Rect, 3> bounds_;
    std::array<double, 3> heights_;
};
