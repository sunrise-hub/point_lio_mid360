#pragma once

#include <array>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "vehicleTracker.hpp"
#include "common_types.hpp"
#include "blockDetector.hpp"
#include "fieldRegions.hpp"
#include "vehicle_tracking_interfaces/msg/tracked_vehicles.hpp"

// 展示点云差分 roi 聚类后的结果

// 显示先验地图和当前帧的中间结果，不参与提取或跟踪。
class ExtractionDisplay {
public:
    explicit ExtractionDisplay(rclcpp::Node& node);
    // 从只读先验生成 RViz 点云，返回发布点数。体素边长为 0 时显示原图。
    std::size_t publishPrior(const CloudT::ConstPtr& prior, double voxel_size);
    bool showBackground() const;
    // 仅在有订阅者时收集被膨胀额外剔除的点。
    bool showDilationRemoved() const;
    // 查询几何剔除图层是否有人订阅，按需收集并发布本帧被删除的车辆点。
    bool showGeometryRemoved() const;
    void publishGeometryRemoved(const std_msgs::msg::Header& header, const CloudT& removed);
    // 用发布给决策的同一份快照，按固定 ID 显示滤波位置和观测年龄。
    void publishTracks(const vehicle_tracking_interfaces::msg::TrackedVehicles& tracks);
    // 输入己方传递区的 ROI 和对应簇，显示台面范围、观测位置、三态和覆盖率。
    void publishTransfer(const std_msgs::msg::Header& header, const FieldRegions& field,
                         const CloudT& roi, const std::vector<Cluster>& clusters,
                         BlockState state, const SurfaceCoverage& coverage);
    // 发布本帧点云与候选簇，按 ID 缓存成功关联的簇平均高度，供发布追踪标记时使用。
    void publish(const std_msgs::msg::Header& header, const CloudT& current, const CloudT& diff,
                 const CloudT& background, const CloudT& dilation_removed, const CloudT& roi,
                 const std::vector<Cluster>& clusters, const TrackerDebug& info);

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr prior_pub_, current_pub_, background_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dilation_pub_, diff_pub_, geometry_pub_, roi_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr clusters_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr tracks_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr transfer_roi_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr transfer_pub_;
    std::array<float, 3> track_heights_{};  // 仅用于显示，纯预测帧沿用上次观测高度
    std::size_t previous_count_ = 0;
    std::size_t previous_transfer_count_ = 0;
};
