#pragma once

#include "common_types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

struct Rect{
    float min_x{}, max_x{}, min_y{}, max_y{};
    Rect()=default;
    Rect(float x1, float y1, float x2, float y2)
        : min_x(std::min(x1, x2)), max_x(std::max(x1, x2)),
          min_y(std::min(y1, y2)), max_y(std::max(y1, y2)) {}

    bool contains(float x, float y) const { // 判断一个点是否在矩形框里面
        return x >= min_x && x <= max_x && y >= min_y && y <= max_y;
    }

};

// 将这个类的固定配置封装起来 以便调用和初始化
struct ExtractionConfig {
    double voxel_size{}; // 三维背景差分体素边长，单位 m
    double grid_size{};  // 二维聚类栅格边长，单位 m
    int min_grid_points = 5;
    int min_grid_nums = 3;
    float x_min{}, x_max{}, y_min{}, y_max{}, z_min{}, z_max{};
    std::array<Rect, 14> exclude{};
    Rect ground_red, ground_blue, total_l1;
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

struct Cluster {
    int id = -1; // 该簇的id
    int grid_count = 0; // 该簇包含的格子数量
    int min_gx = std::numeric_limits<int>::max();
    int max_gx = std::numeric_limits<int>::lowest();
    int min_gy = std::numeric_limits<int>::max();       
    int max_gy = std::numeric_limits<int>::lowest();
    float mean_x = 0 ; // 该簇的坐标x平均 
    float mean_y = 0 ; // 该簇的坐标y平均
    float variance_x = 0; // 该簇所有点在x方向的方差
    float variance_y = 0; // 该簇所有点在y方向的方差
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    std::vector<int> point_indices; // 存储属于该簇的点的索引
};


// 这个类输出三个区域的多个点云簇
class vehicleExtraction{
public:
    vehicleExtraction(const CloudT::ConstPtr& prior_cloud_ptr,
                      const ExtractionConfig& config, bool isRed);

    // background 可选，输出本帧命中先验体素而被剔除的点。
    CloudT::Ptr bgDiff(const CloudT::ConstPtr& current_cloud, CloudT* background = nullptr) const;

    CloudT::Ptr roiProcess(const CloudT::Ptr& input); // 用bgDiff的输出作为输入

    std::vector<Cluster> clustering(const CloudT::Ptr& input); // 点云聚类

    void setClusterId (std::vector<Cluster>& clusters) ;

private:
    const ExtractionConfig config_;
    const bool isRed_; // 红方为 true，对应 y > 0
    std::unordered_set<int64_t> prior_voxels_set_;

    void initSet(const CloudT& prior_cloud);
    int64_t getVoxelKey(const pcl::PointXYZI& point) const;
};
