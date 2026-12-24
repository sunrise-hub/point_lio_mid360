#include "extractionDisplay.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

namespace {
using CloudMsg = sensor_msgs::msg::PointCloud2;
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;

const char* candidateName(int id) {
    switch (id) {
        case vehicle_ids::TR_SELF: return "TR_SELF";
        case vehicle_ids::TR_OTHER: return "TR_OTHER";
        case vehicle_ids::BR_OTHER: return "BR_OTHER";
        default: return "UNKNOWN";
    }
}

void publishCloud(const rclcpp::Publisher<CloudMsg>::SharedPtr& pub,
                  const std_msgs::msg::Header& header, const CloudT& cloud) {
    if (pub->get_subscription_count() == 0) return;
    CloudMsg msg;
    pcl::toROSMsg(cloud, msg);
    msg.header = header;  // 保留输入帧的纳秒时间戳，避免 PCL 时间戳转换丢失精度。
    pub->publish(msg);
}
}  // namespace

ExtractionDisplay::ExtractionDisplay(rclcpp::Node& node) {
    const rclcpp::QoS qos(1);
    prior_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/prior_map",
                                                rclcpp::QoS(1).transient_local());
    current_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/current", qos);
    background_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/background", qos);
    dilation_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/dilation_removed", qos);
    diff_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/bg_diff", qos);
    geometry_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/geometry_removed", qos);
    roi_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/roi", qos);
    clusters_pub_ = node.create_publisher<MarkerArray>("opponent_tracker/clusters", qos);
    tracks_pub_ = node.create_publisher<MarkerArray>("opponent_tracker/tracks", qos);
    transfer_roi_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/transfer_roi", qos);
    transfer_pub_ = node.create_publisher<MarkerArray>("opponent_tracker/transfer", qos);
}

void ExtractionDisplay::publishTracks(const vehicle_tracking_interfaces::msg::TrackedVehicles& tracks) {
    if (tracks_pub_->get_subscription_count() == 0) return;
    MarkerArray markers;
    for (int id : {vehicle_ids::TR_SELF, vehicle_ids::TR_OTHER, vehicle_ids::BR_OTHER}) {
        const auto it = std::find_if(tracks.vehicles.begin(), tracks.vehicles.end(),
            [id](const auto& v) { return v.id == id; });
        Marker dot;
        dot.header = tracks.header;
        dot.ns = "track_positions";
        dot.id = id;
        dot.type = Marker::SPHERE;
        dot.pose.orientation.w = 1.0;
        dot.lifetime = rclcpp::Duration::from_seconds(0.5);
        dot.action = it == tracks.vehicles.end() ? Marker::DELETE : Marker::ADD;
        if (dot.action == Marker::ADD) {
            dot.pose.position.x = it->x;
            dot.pose.position.y = it->y;
            dot.pose.position.z = track_heights_[id];
            dot.scale.x = dot.scale.y = dot.scale.z = 0.20;
            dot.color.r = 1.0f;
            dot.color.b = 0.85f;
            dot.color.a = 1.0f;
        }
        Marker label = dot;
        label.ns = "track_labels";
        label.type = Marker::TEXT_VIEW_FACING;
        label.pose.position.z = dot.pose.position.z + 0.35;
        label.scale.z = 0.16;
        if (label.action == Marker::ADD) {
            label.text = std::string(candidateName(id)) + "  " +
                         std::to_string(std::lround(it->age_since_update * 1000)) + " ms";
        }
        markers.markers.push_back(std::move(dot));
        markers.markers.push_back(std::move(label));
    }
    tracks_pub_->publish(markers);
}

std::size_t ExtractionDisplay::publishPrior(const CloudT::ConstPtr& prior, double voxel_size) {
    // 只在启动时对显示副本降采样。差分索引仍由完整先验构建。
    const float leaf = static_cast<float>(voxel_size);
    if (!std::isfinite(leaf) || leaf < 0 || (voxel_size != 0 && leaf == 0)) {
        throw std::invalid_argument("debug.prior_voxel_size 必须为有限非负数 (m)");
    }
    CloudMsg msg;
    if (leaf > 0) {
        pcl::VoxelGrid<CloudT::PointType> filter;
        filter.setInputCloud(prior);
        filter.setLeafSize(leaf, leaf, leaf);
        CloudT preview;
        filter.filter(preview);
        pcl::toROSMsg(preview, msg);
    } else {
        // 一次性发布加载的原始先验图，后启动的 RViz 也能收到。
        pcl::toROSMsg(*prior, msg);
    }
    msg.header.frame_id = "map";
    prior_pub_->publish(msg);
    return static_cast<std::size_t>(msg.width) * msg.height;
}

bool ExtractionDisplay::showDilationRemoved() const {
    return dilation_pub_->get_subscription_count() != 0;
}

bool ExtractionDisplay::showGeometryRemoved() const {
    return geometry_pub_->get_subscription_count() != 0;
}

void ExtractionDisplay::publishGeometryRemoved(const std_msgs::msg::Header& header, const CloudT& removed) {
    publishCloud(geometry_pub_, header, removed);
}

bool ExtractionDisplay::showBackground() const {
    return background_pub_->get_subscription_count() != 0;
}

namespace {
// 两条分支共用簇着色和清理逻辑，索引和上一帧簇数始终取自各自的分支。
void appendClusters(MarkerArray& output, const std_msgs::msg::Header& header, const CloudT& roi,
                    const std::vector<Cluster>& clusters, std::size_t& previous_count, bool transfer) {
    // 按本帧簇序号分色。同一车辆 ID 可能有多个候选，不能用车辆 ID 作为 Marker ID。
    static constexpr float palette[][3] = {
        {1.0f, 0.62f, 0.12f}, {0.45f, 1.0f, 0.35f}, {1.0f, 0.35f, 0.66f},
        {0.68f, 0.52f, 1.0f}, {1.0f, 0.91f, 0.24f}, {0.24f, 1.0f, 0.78f}
    };
    const auto count = std::max(previous_count, clusters.size());
    output.markers.reserve(output.markers.size() + (transfer ? 3 : 2) * count);
    for (std::size_t i = 0; i < count; ++i) {
        Marker points;
        points.header = header;
        points.id = static_cast<int>(i);
        points.ns = "points";
        points.type = Marker::POINTS;
        points.pose.orientation.w = 1.0;
        points.lifetime = rclcpp::Duration::from_seconds(0.5);
        Marker label = points;
        label.ns = "labels";
        label.type = Marker::TEXT_VIEW_FACING;
        if (i >= clusters.size()) {
            // 簇数量减少时立即清理上一帧多出的点和文字，包括整帧无簇的情况。
            points.action = label.action = Marker::DELETE;
        } else {
            const auto& cluster = clusters[i];
            const auto& rgb = palette[i % std::size(palette)];
            points.color.r = rgb[0];
            points.color.g = rgb[1];
            points.color.b = rgb[2];
            points.color.a = 1.0f;
            points.scale.x = points.scale.y = transfer ? 0.035 : 0.075;
            points.points.reserve(cluster.point_indices.size());
            for (int index : cluster.point_indices) {
                const auto& p = roi[index];  // 聚类索引对应 ROI 点云
                geometry_msgs::msg::Point point;
                point.x = p.x;
                point.y = p.y;
                point.z = p.z;
                points.points.push_back(point);
            }
            label.color = points.color;
            label.scale.z = 0.19;
            label.pose.position.x = cluster.mean_x;
            label.pose.position.y = cluster.mean_y;
            label.pose.position.z = cluster.z_max + 0.22;
            if (transfer) {
                label.scale.z = 0.09;
                std::ostringstream text;
                text << std::fixed << std::setprecision(2) << "(" << cluster.mean_x << ", " << cluster.mean_y << ")";
                label.text = text.str();
            } else {
                label.text = "#" + std::to_string(i) + " " + candidateName(cluster.id) +
                             " (" + std::to_string(cluster.point_indices.size()) + ")";
            }
        }
        if (transfer) {
            // 只估计 XY，圆点放在簇顶上方方便观察。簇消失时继承标签的 DELETE。
            Marker dot = label;
            dot.ns = "positions";
            dot.type = Marker::SPHERE;
            dot.text.clear();
            dot.scale.x = dot.scale.y = dot.scale.z = 0.085;
            dot.pose.position.z -= 0.14;
            output.markers.push_back(std::move(dot));
        }
        output.markers.push_back(std::move(points));
        output.markers.push_back(std::move(label));
    }
    previous_count = clusters.size();
}
}  // namespace

void ExtractionDisplay::publish(const std_msgs::msg::Header& header, const CloudT& current,
                                const CloudT& diff, const CloudT& background, const CloudT& dilation_removed,
                                const CloudT& roi, const std::vector<Cluster>& clusters,
                                const TrackerDebug& info) {
    // 即使 RViz 只打开 07 跟踪标记，也要在每次有效观测时更新高度。
    for (std::size_t id = 0; id < info.tracks.size(); ++id) {
        const auto& track = info.tracks[id];
        if (track.reset) track_heights_[id] = 0;
        if (track.matched_mean_z) track_heights_[id] = *track.matched_mean_z;
    }
    publishCloud(current_pub_, header, current);
    publishCloud(background_pub_, header, background);
    publishCloud(dilation_pub_, header, dilation_removed);
    publishCloud(diff_pub_, header, diff);
    publishCloud(roi_pub_, header, roi);
    if (clusters_pub_->get_subscription_count() == 0) return;
    MarkerArray output;
    appendClusters(output, header, roi, clusters, previous_count_, false);
    clusters_pub_->publish(output);
}

void ExtractionDisplay::publishTransfer(const std_msgs::msg::Header& header, const FieldRegions& field,
                                        const CloudT& roi, const std::vector<Cluster>& clusters,
                                        BlockState state, const SurfaceCoverage& coverage) {
    publishCloud(transfer_roi_pub_, header, roi);
    if (transfer_pub_->get_subscription_count() == 0) return;
    MarkerArray output;
    const auto& zone = field.ownTransfer();
    Marker outline;
    outline.header = header;
    outline.ns = "surface";
    outline.type = Marker::LINE_STRIP;
    outline.pose.orientation.w = 1;
    outline.lifetime = rclcpp::Duration::from_seconds(0.5);
    outline.scale.x = 0.025;
    outline.color.a = 1;
    outline.color.r = state == BlockState::EMPTY ? 0.1f : 1.0f;
    outline.color.g = state == BlockState::OCCUPIED ? 0.25f : 0.95f;
    outline.color.b = 0.15f;
    const auto corner = [&](double x, double y) {
        auto& p = outline.points.emplace_back();
        p.x = x;
        p.y = y;
        p.z = field.transferSurfaceZ();
    };
    corner(zone.min_x, zone.min_y);
    corner(zone.max_x, zone.min_y);
    corner(zone.max_x, zone.max_y);
    corner(zone.min_x, zone.max_y);
    corner(zone.min_x, zone.min_y);
    Marker label;
    label.header = header;
    label.ns = "state";
    label.type = Marker::TEXT_VIEW_FACING;
    label.pose.orientation.w = 1;
    label.lifetime = outline.lifetime;
    label.color = outline.color;
    label.scale.z = 0.12;
    label.pose.position.x = (zone.min_x + zone.max_x) / 2;
    label.pose.position.y = zone.max_y + 0.18;
    label.pose.position.z = field.transferSurfaceZ() + 0.12;
    std::ostringstream text;
    text << (state == BlockState::OCCUPIED ? "OCCUPIED" : state == BlockState::EMPTY ? "EMPTY" : "UNKNOWN")
         << "  surface " << std::fixed << std::setprecision(1) << coverage.ratio() * 100 << "%";
    label.text = text.str();
    output.markers.push_back(std::move(outline));
    output.markers.push_back(std::move(label));
    appendClusters(output, header, roi, clusters, previous_transfer_count_, true);
    transfer_pub_->publish(output);
}
