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
    float min_x,max_x,min_y,max_y; 
    Rect()=default;
    Rect(float x1, float y1, float x2, float y2)
        : min_x(std::min(x1, x2)), max_x(std::max(x1, x2)),
          min_y(std::min(y1, y2)), max_y(std::max(y1, y2)) {}

    bool contains(float x, float y) const { // 判断一个点是否在矩形框里面
        return x >= min_x && x <= max_x && y >= min_y && y <= max_y;
    }

};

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
    double voxel_size_; // 体素大小
    int min_grid_points_=5; // 栅格内最小点数，主要是为了排除一些噪声点
    int min_grid_nums_=3;// 连通域最小栅格数，同上

    explicit vehicleExtraction(const CloudT::Ptr& prior_cloud_ptr,double voxel_size,bool isRed); // explicit 防止隐式转换

    void initSet(); // 初始化set 只用一次就行

    CloudT::Ptr bgDiff(const CloudT::ConstPtr& current_cloud) const; // 点云差分

    CloudT::Ptr roiProcess(const CloudT::Ptr& input); // 用bgDiff的输出作为输入

    std::vector<Cluster> clustering(const CloudT::Ptr& input); // 点云聚类

    void setClusterId (std::vector<Cluster>& clusters) ;

private:
    CloudT::ConstPtr prior_cloud_ptr_;  // constPtr 类型 只能改变指针朝向 不能改变指针所指的对象的数据
    std::unordered_set<int64_t> prior_voxels_set_ ;
    // roi 参数 这些参数 可以在main里面 设定默认值 如果没有手动设定某些值的话 就用默认的
    // 这个是场地的参数 裁剪出场地 zmin的话可以稍微高一点点 滤掉地面的点云 xmin就-5.5m y也是 这两个都要稍微多个十来cm？
    float x_min_,x_max_;
    float y_min_,y_max_;
    float z_min_,z_max_;
    // 各个存放快的地区 14个
    Rect self_store,other_store;  // 自己的存储区 对方的存储区
    Rect ground_ball,sky_store; // 球的区域 天快的区域
    Rect L1_1,L1_2,L1_3,L1_4 ;  // L1的四个角落的建塔处
    Rect L1_share_1,L1_share_2;  // L1的两个公共区
    Rect L2_1,L2_2,L2_3,L2_4;    // L2的四个区域
    Rect groud_red,ground_blue; // 红方的地面 蓝方的地面
    Rect total_L1;             // L1的总区域 
    bool isRed_; // 红方为false 对应y坐标>0 

    int64_t getVoxelKey(const pcl::PointXYZI& point) const;
};
