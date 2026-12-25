#pragma once

#include "common_types.hpp"
#include "cluster.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>
#include <stdexcept>
#include <Eigen/Geometry>

/*
    将原本的而vehicleExtraction 拆分为了两个类：fieldRegion 和 cloudExtraction
    这样子，现在的cloudEXtraction类的职责就比较清晰，可以视为一个工具类，只负责点云的处理，不需要考虑是否是红蓝方，还是是识别块还是车
    这个类主要负责：背景差分、栅格化、BFS 聚类（这个被 车辆和块 共同使用）、簇特征计算
*/

struct Rect{
    float min_x{}, max_x{}, min_y{}, max_y{};
    Rect()=default;
    Rect(float x1, float y1, float x2, float y2)
        : min_x(std::min(x1, x2)), max_x(std::max(x1, x2)),
          min_y(std::min(y1, y2)), max_y(std::max(y1, y2)) {}

    bool contains(double x, double y) const { // 判断一个点是否在矩形框里面
        return x >= min_x && x <= max_x && y >= min_y && y <= max_y;
    }

};

// 车辆和块共用聚类实现，每次调用传入各自的栅格和密度参数。
struct ClusterConfig {
    double grid_size{};  // 二维聚类栅格边长，单位 m
    int min_grid_points = 5;
    int min_grid_nums = 3;
    int min_cluster_points = 1;  // 连通后整簇的点数下限，旧配置默认不额外过滤

    // 非法栅格尺寸或密度门限会抛出异常。
    void validate() const;
};

// 一个栅格
struct GridCell {
    int x_index = -1;
    int y_index = -1;
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    float z_sum = 0.f;
    float x_sum = 0.f;
    float y_sum = 0.f;
    std::vector<int> point_indices;
    bool empty() const { return point_indices.empty(); }
};

// 通用点云算法。初始化时索引先验地图，每帧差分一次，各 ROI 分别执行同一套栅格聚类。
// 不依赖阵营、车辆 ID 或块的判定规则。
class cloudExtraction {
public:
    // 先验按整格向三轴膨胀，半径为 0 时只剔除同格点。
    cloudExtraction(const CloudT::ConstPtr& prior_cloud_ptr, double voxel_size, int dilation = 0);

    // 按采样时的 body 点判断是否落在底盘内，在一一对应的输出云中原地删除车身点。
    template<class PointT>
    static void removeSelf(const pcl::PointCloud<PointT>& body, CloudT& output,
                           const Eigen::Isometry3d& base_from_body, const Rect& footprint) {
        if (body.size() != output.size()) throw std::invalid_argument("车身过滤要求输入输出逐点对应");
        const Eigen::Isometry3f to_base = base_from_body.cast<float>();
        std::size_t kept = 0;
        for (std::size_t i = 0; i < body.size(); ++i) {
            const Eigen::Vector3f base = to_base * body[i].getVector3fMap();
            if (footprint.contains(base.x(), base.y())) continue;
            if (kept != i) output[kept] = output[i];
            ++kept;
        }
        output.resize(kept);
    }

    // 返回车辆和块共用的差分点。可选输出全部背景点和其中仅因膨胀而剔除的点。
    CloudT::Ptr bgDiff(const CloudT::ConstPtr& current_cloud, CloudT* background = nullptr,
                       CloudT* dilation_removed = nullptr) const;

    // 在给定矩形内对单帧点云做八邻域聚类，返回各簇及其在输入中的点索引。
    std::vector<Cluster> clustering(const CloudT::Ptr& input, const Rect& bounds,
                                    const ClusterConfig& config) const;

private:
    const double voxel_size_;
    enum class VoxelKind { Prior, Dilated };
    std::unordered_map<int64_t, VoxelKind> prior_voxels_;

    // 去重后只从原始先验格向外扩展，建好索引后每帧只读。
    void initSet(const CloudT& prior_cloud, int dilation);
};
