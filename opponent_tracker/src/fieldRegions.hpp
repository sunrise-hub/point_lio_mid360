#pragma once

#include "cloudExtraction.hpp"
#include <array>

/*
    将原本的而vehicleExtraction 拆分为了两个类：fieldRegion 和 cloudExtraction
    这个类主要负责：场地几何管理（各个区域的坐标等） 、ROI 分流（即根据任务要求，识别车还是块，来执行对应的roi）、车辆 ID 分类
*/

struct FieldConfig {
    Rect bounds;
    float z_min{}, z_max{};
    std::array<Rect, 14> exclude{};
    Rect ground_red, ground_blue, total_l1;
    Rect transfer_red, transfer_blue;
    double transfer_surface_z{};
};

struct RoiClouds {
    CloudT::Ptr vehicles = std::make_shared<CloudT>();
    CloudT::Ptr transfer = std::make_shared<CloudT>();  // 仅己方传递区
};

// 集中管理 map 系场地规则。差分点按区域分流，只有车辆分支的簇参与区域 ID 分类。
class FieldRegions {
public:
    // 根据比赛阵营选定己方传递区，红蓝双方使用同一份场地坐标。
    FieldRegions(const FieldConfig& config, bool isRed);

    // 输入建塔区和单侧定位余量，返回仅供车辆 ROI 使用的剔除矩形。
    static Rect towerExclusion(const Rect& tower, double margin);

    // 分流差分点云，己方传递区仅保留达到块最低绝对高度的点，车辆始终排除两侧传递区。
    RoiClouds roiProcess(const CloudT& input, float block_min_z) const;

    // 返回传递区台面在 map 系下的高度 (m)。
    double transferSurfaceZ() const { return config_.transfer_surface_z; }

    // 按 map 平面位置返回所属车辆 ID。场外或无法区分阵营时返回 -1，L1 包含双方。
    int vehicleIdAt(double x, double y) const;

    // 根据簇均值和阵营填写车辆 ID，L1 优先。
    void setClusterId(std::vector<Cluster>& clusters) const;

    // 返回车辆聚类使用的全场范围。
    const Rect& bounds() const { return config_.bounds; }

    // 返回总 L1 边界，台面模型与车辆区域分类共用此范围。
    const Rect& l1Bounds() const { return config_.total_l1; }

    // 返回己方传递区范围，用于建立局部栅格。
    const Rect& ownTransfer() const { return isRed_ ? config_.transfer_red : config_.transfer_blue; }

private:
    const FieldConfig config_;
    const bool isRed_;
};
