#pragma once

#include "cloudExtraction.hpp"

struct BlockDetectorConfig {
    double min_height = 0.05;          // 聚类点相对台面的最小高度 (m)
    double surface_tolerance = 0.03;   // 台面点允许的高度误差 (m)
    double surface_grid_size = 0.10;   // 独立于聚类的台面观测栅格边长 (m)
    double min_visible_ratio = 0.60;
};

enum class BlockState { UNKNOWN, EMPTY, OCCUPIED };

// 仅供现场调试，分子是本帧看到台面的不同格数，同格重复回波只算一次。
struct SurfaceCoverage {
    int visible = 0, total = 0;
    double threshold = 0;
    double ratio() const { return total ? static_cast<double>(visible) / total : 0.0; }
};

struct BlockPosition {
    float x, y;
};

struct BlockResult {
    BlockState state = BlockState::UNKNOWN;
    std::vector<BlockPosition> positions;  // 每个连通域给一个观测位置，不代表物理块数量
};

// 己方传递区单帧识别。差分点按高度筛选后复用通用 BFS，有簇就报告位置；
// 无簇时检查差分前的 map 点云能否看到台面。历史库存由决策维护。
class BlockDetector {
public:
    // 根据传递区边界、台面标高和检测参数确定高度范围及台面栅格尺寸。
    BlockDetector(Rect zone, double surface_z, BlockDetectorConfig config);

    // 返回给 ROI 使用的最低 map 系 Z 坐标，在聚类前剔除台面残差。
    float minPointZ() const { return min_point_z_; }

    // 输入当前帧原始 map 点云和己方传递区的候选簇，输出三态和各簇的 XY 均值。
    // 传入 coverage 时额外统计完整台面覆盖率，包括有块的帧。
    BlockResult detect(const CloudT& map_cloud, const std::vector<Cluster>& clusters,
                       SurfaceCoverage* coverage = nullptr) const;

private:
    // 只统计本帧命中台面高度的不同栅格，返回覆盖率是否达标。
    bool isSurfaceVisible(const CloudT& map_cloud, SurfaceCoverage* coverage) const;

    Rect zone_;
    BlockDetectorConfig config_;
    float min_point_z_, surface_low_, surface_high_;
    int width_, height_;
};
