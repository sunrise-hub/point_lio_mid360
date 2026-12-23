#pragma once

#include <limits>
#include <vector>

// 公共的点云簇的数据结构

// 单帧连通域的统计量。索引只对应这次聚类的输入点云，车辆分类后才写入 id。
struct Cluster {
    int id = -1; // 该簇的id
    int grid_count = 0; // 该簇包含的格子数量
    int min_gx = std::numeric_limits<int>::max();
    int max_gx = std::numeric_limits<int>::lowest();
    int min_gy = std::numeric_limits<int>::max();
    int max_gy = std::numeric_limits<int>::lowest();
    float mean_x = 0 ; // 该簇的坐标x平均
    float mean_y = 0 ; // 该簇的坐标y平均
    float mean_z = 0; // 所有入簇点的平均高度，仅用于 RViz 显示
    float variance_x = 0; // 该簇所有点在x方向的方差
    float variance_y = 0; // 该簇所有点在y方向的方差
    float z_min = std::numeric_limits<float>::max();
    float z_max = std::numeric_limits<float>::lowest();
    std::vector<int> point_indices; // 存储属于该簇的点的索引
};
