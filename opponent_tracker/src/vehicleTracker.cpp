#include "vehicleTracker.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"
#include <cmath>
#include <stdexcept>
#include <utility>
#include <Eigen/Core>


VehicleTracker::VehicleTracker(TrackerConfig config) : config_(config) {
    if (!std::isfinite(config_.position_variance) ||
        config_.position_variance <= 0.0 ||
        !std::isfinite(config_.velocity_variance) ||
        config_.velocity_variance <= 0.0 ||
        !std::isfinite(config_.tentative_gate_m) ||
        config_.tentative_gate_m <= 0.0 ||
        !std::isfinite(config_.tentative_timeout_s) ||
        config_.tentative_timeout_s <= 0.0 ||
        !std::isfinite(config_.process_acceleration_std) ||
        config_.process_acceleration_std <= 0.0 ||
        !std::isfinite(config_.max_mahalanobis_distance) ||
        config_.max_mahalanobis_distance <= 0.0 ||
        config_.max_missed_frame == 0) {
        throw std::invalid_argument("tracker initialization config is invalid");
    }
    
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
        tracks_[i].id = static_cast<int>(i);
    }
}

void VehicleTracker::setInL1(bool value) {
    in_L1 = value;
}

const InitialCandidate* VehicleTracker::selectConsistentCandidate(const std::vector<InitialCandidate>& tentative_candidates,const std::vector<InitialCandidate>& current_candidates) const {
    const InitialCandidate* best = nullptr;
    double best_distance_squared = config_.tentative_gate_m * config_.tentative_gate_m;
    for (const auto& previous : tentative_candidates) {
        for (const auto& current : current_candidates) {
            const double dx = current.x - previous.x;
            const double dy = current.y - previous.y;
            const double distance_squared = dx * dx + dy * dy;
            if (distance_squared <= best_distance_squared) {
                best = &current;
                best_distance_squared = distance_squared;
            }
        }
    }
    return best;
}


bool VehicleTracker::initialize(const std::vector<const Cluster*>& cluster_vec,int id,double pointcloud_time_s) {
    if (cluster_vec.empty()) {
        return false;
    }
    if (id < 0 || id >= static_cast<int>(tracks_.size()) || !std::isfinite(pointcloud_time_s)) {
        return false;
    }
    // BR 进入 L1 之前，对方目标即使偶有误检测也不允许进入初始化流程。
    if (id != vehicle_ids::TR_SELF && !in_L1) {
        return false;
    }
    Tracker& track = tracks_[id];
    if (track.initialized) {
        return false;
    }
    std::vector<InitialCandidate> current_candidates;
    current_candidates.reserve(cluster_vec.size());
    for (const Cluster* cluster : cluster_vec) {
        current_candidates.push_back({static_cast<double>(cluster->mean_x),static_cast<double>(cluster->mean_y)});
    }
    if (track.tentative_candidates.empty()) {
        track.tentative_candidates = current_candidates;
        track.tentative_time_s = pointcloud_time_s;
        return false;
    }
    const double dt = pointcloud_time_s - track.tentative_time_s;
    if (dt <= 0.0) {
        return false;
    }
    // 间隔过长说明不能把两次观测视为同一目标，从当前帧重新开始确认。
    if (dt > config_.tentative_timeout_s) {
        track.tentative_candidates = current_candidates;
        track.tentative_time_s = pointcloud_time_s;
        return false;
    }
    // 当前帧和上一帧可能各有多块碎片，只在门限内寻找空间上最连续的一对。
    const InitialCandidate* candidate = selectConsistentCandidate(track.tentative_candidates, current_candidates);
    if (candidate == nullptr) {
        track.tentative_candidates = current_candidates;
        track.tentative_time_s = pointcloud_time_s;
        return false;
    }
    // 初始化滤波器
    track.kf.initialize(candidate->x,
                        candidate->y,
                        pointcloud_time_s,
                        config_.position_variance,
                        config_.velocity_variance,
                        config_.process_acceleration_std);
    track.initialized = true;
    track.last_update_s = pointcloud_time_s;
    track.missed_frames = 0;
    track.tentative_candidates.clear();
    return true;
}



// ==========================================================================

void VehicleTracker::update(const std::vector<Cluster>& clusters,double pointcloud_time_s) {
    if (!std::isfinite(pointcloud_time_s)) {
        return;
    }

    // 将clusters分好类
    std::vector<const Cluster*> self_tr;
    std::vector<const Cluster*> other_tr;
    std::vector<const Cluster*> other_br;
    for (const auto& cluster : clusters) {
        if (cluster.id == -1) {
            continue;
        }
        if (cluster.id == vehicle_ids::TR_SELF) {
            self_tr.emplace_back(&cluster);
        } else if (cluster.id == vehicle_ids::TR_OTHER) {
            other_tr.emplace_back(&cluster);
        } else if (cluster.id == vehicle_ids::BR_OTHER) {
            other_br.emplace_back(&cluster);
        }
    }

    // 尝试初始化。已经初始化的轨迹留给后续的数据关联和 update 部分处理。
    for (auto& track : tracks_) {
        if(track.missed_frames>=config_.max_missed_frame){ // 如果丢失帧过多，重零开始，再尝试初始化（这个点有待斟酌 是否要reset kf）
            track.initialized=false;
            track.kf.reset();
            track.missed_frames=0;
            track.last_update_s=0.0;
            track.tentative_candidates.clear();
            track.tentative_time_s=0.0;
        }
        if (track.initialized) {
            continue;
        }
        if (track.id == vehicle_ids::TR_SELF) {
            initialize(self_tr, track.id, pointcloud_time_s);
        } else if (track.id == vehicle_ids::TR_OTHER) {
            initialize(other_tr, track.id, pointcloud_time_s);
        } else if (track.id == vehicle_ids::BR_OTHER) {
            initialize(other_br, track.id, pointcloud_time_s);
        }
    }

    // 筛选簇 后 更新
    for (auto& track : tracks_){
        std::vector<const Cluster*>* cur_cluster_vec = nullptr;
        if(track.id==vehicle_ids::TR_SELF) cur_cluster_vec=&self_tr;
        else if(track.id==vehicle_ids::TR_OTHER) cur_cluster_vec=&other_tr;
        else if(track.id==vehicle_ids::BR_OTHER) cur_cluster_vec=&other_br;
        
        if(!track.initialized) continue;

        if(cur_cluster_vec == nullptr) {
            track.missed_frames++;
            continue; // 未知id 前面也有处理了
        }
        if(cur_cluster_vec->empty()) {
            track.missed_frames++;
            continue;
        }
        if (!track.kf.predictTo(pointcloud_time_s)) {
            track.missed_frames++;
            continue;
        }
        
        Eigen::Matrix<double, 2, 1> predictedMeasure = track.kf.get_H() * track.kf.state(); // H_ * X_
        std::vector<const Cluster*> filtered_clusters;
        filtered_clusters.reserve(cur_cluster_vec->size());
        const Cluster* best_cluster = nullptr;
        double min_distance = INFINITY;
        // 挨个计算马氏距离
        for (const Cluster* cluster : *cur_cluster_vec){
            if (!std::isfinite(cluster->variance_x) || cluster->variance_x <= 0.0F ||
                !std::isfinite(cluster->variance_y) || cluster->variance_y <= 0.0F) {
                continue;
            }
            Eigen::Matrix<double, 2, 2> S = track.kf.predictedMeasurementCovariance(cluster->variance_x,cluster->variance_y); // 这边传入的是当前簇的x y方差
            Eigen::Matrix<double, 2, 1> innovation(
                cluster->mean_x - predictedMeasure(0),
                cluster->mean_y - predictedMeasure(1));

            Eigen::LDLT<Eigen::Matrix<double, 2, 2>> solver(S);
            if (solver.info() != Eigen::Success) continue;

            Eigen::Matrix<double, 2, 1> solved_innovation = solver.solve(innovation);
            double mahalanobis_distance_squared = innovation.dot(solved_innovation);
            if (std::isfinite(mahalanobis_distance_squared) && mahalanobis_distance_squared <= config_.max_mahalanobis_distance) {
                filtered_clusters.push_back(cluster);
                if (best_cluster == nullptr || mahalanobis_distance_squared < min_distance) {
                    min_distance = mahalanobis_distance_squared;
                    best_cluster = cluster;
                }
            }
        }
        if (best_cluster == nullptr) {
            track.missed_frames++;
            continue;
        }

        // 移动 filtered_clusters 会让 best_cluster 失效，所以先复制选中的簇。
        const Cluster selected_cluster = *best_cluster;
        *cur_cluster_vec = std::move(filtered_clusters);
        
        // 执行 kf update
        if (track.kf.update(selected_cluster.mean_x,selected_cluster.mean_y,pointcloud_time_s,selected_cluster.variance_x,selected_cluster.variance_y)) {
            track.last_update_s = pointcloud_time_s;
            track.missed_frames = 0;
        } else {
            track.missed_frames++;
        }
    }
}

std::vector<TrackedTarget> VehicleTracker::snapshot(double pointcloud_time_s) const {
    std::vector<TrackedTarget> target_vec ; 
    for (const auto& track : tracks_){
        if (!track.initialized) continue;

        TrackedTarget cur_target;
        const auto& estimate = track.kf.propagatedTo(pointcloud_time_s);
        if (!estimate.has_value()) continue;

        cur_target.id=static_cast<std::uint8_t>(track.id);
        cur_target.age_since_update = pointcloud_time_s - track.last_update_s ; 
        cur_target.x=estimate->state(0);
        cur_target.y=estimate->state(1);
        // Eigen::Matrix<double, 4, 1> state = estimate->state ; 
        // Eigen::Matrix<double, 4, 4> covariance = estimate->covariance ;   
        target_vec.emplace_back(cur_target);
    }
    
    return target_vec;
}
