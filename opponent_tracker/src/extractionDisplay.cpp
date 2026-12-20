#include "extractionDisplay.hpp"
#include <algorithm>
#include <cmath>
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
    diff_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/bg_diff", qos);
    roi_pub_ = node.create_publisher<CloudMsg>("opponent_tracker/roi", qos);
    clusters_pub_ = node.create_publisher<MarkerArray>("opponent_tracker/clusters", qos);
    tracks_pub_ = node.create_publisher<MarkerArray>("opponent_tracker/tracks", qos);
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
            dot.pose.position.z = 0.15;  // 仅用于显示，跟踪器只估计平面位置。
            dot.scale.x = dot.scale.y = dot.scale.z = 0.20;
            dot.color.r = 1.0f;
            dot.color.b = 0.85f;
            dot.color.a = 1.0f;
        }
        Marker label = dot;
        label.ns = "track_labels";
        label.type = Marker::TEXT_VIEW_FACING;
        label.pose.position.z = 0.50;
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

void ExtractionDisplay::publishPrior(const CloudT& prior) {
    // 一次性发布加载的原始先验图，后启动的 RViz 也能收到。
    CloudMsg msg;
    pcl::toROSMsg(prior, msg);
    msg.header.frame_id = "map";
    prior_pub_->publish(msg);
}

bool ExtractionDisplay::showBackground() const {
    return background_pub_->get_subscription_count() != 0;
}

void ExtractionDisplay::publish(const std_msgs::msg::Header& header, const CloudT& current,
                                const CloudT& diff, const CloudT& background,
                                const CloudT& roi, const std::vector<Cluster>& clusters) {
    publishCloud(current_pub_, header, current);
    publishCloud(background_pub_, header, background);
    publishCloud(diff_pub_, header, diff);
    publishCloud(roi_pub_, header, roi);
    if (clusters_pub_->get_subscription_count() == 0) return;

    // 按本帧簇序号分色。同一车辆 ID 可能有多个候选，不能用车辆 ID 作为 Marker ID。
    static constexpr float palette[][3] = {
        {1.0f, 0.62f, 0.12f}, {0.45f, 1.0f, 0.35f}, {1.0f, 0.35f, 0.66f},
        {0.68f, 0.52f, 1.0f}, {1.0f, 0.91f, 0.24f}, {0.24f, 1.0f, 0.78f}
    };
    MarkerArray output;
    output.markers.reserve(2 * std::max(previous_count_, clusters.size()));
    for (std::size_t i = 0; i < std::max(previous_count_, clusters.size()); ++i) {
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
            points.scale.x = points.scale.y = 0.075;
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
            label.text = "#" + std::to_string(i) + " " + candidateName(cluster.id) +
                         " (" + std::to_string(cluster.point_indices.size()) + ")";
        }
        output.markers.push_back(std::move(points));
        output.markers.push_back(std::move(label));
    }
    previous_count_ = clusters.size();
    clusters_pub_->publish(output);
}
