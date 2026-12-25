/*
第一版方案：
    1 先订阅/cloud_registered_body话题,获取当前帧的点云信息

    2 由安装外参计算 body 到 base_link 的变换，结合 map -> base_link 动态 TF 转到 map 系

    3 背景差分、做ROI(刚刚了解到这个ROI是叫做region of interest)、聚类
      
        背景差分:两种方法 体素/Kdtree 现在先考虑体素方法（速度会快一点 现在每一轮都只有40ms时间,给后面留点余量） 现在好像有点粗糙 比如要是实际图和静态图没有对上 偏了一点 出现一些点没有消除掉 后续要怎么处理呢
      
        ROI:就是直接去掉那些矩形框里面的
      
        聚类：待我好好学习 突然想到 既然我只需要输出xy（z坐标的话 其实可以根据xy坐标以及小车的id推断出来 而且在决策模块中 这个坐标大概是用处不大的）既然如此 那我就可以直接投影下来（要处理好地面的点云 防止污染）
           有很多种方法：比如欧式距离聚类、DBSCAN、Kmeans、MeanShift、基于图的聚类、超体素聚类。
           现在的思路是：转化成栅格后,每一个栅格维护点集、count、z_min、z_max、z_mean等信息,（点云的z轴信息也可以作为一个过滤标准）
                       设置一个栅格密度阈值,低于这个阈值的栅格去掉
                       然后寻找连通域（这个思路和之前leetcode上的一道题思路差不多 bfs应该就可以）
                       再设定一个连通域栅格数下限,低于这个阈值的连通域去掉（主要是为了去除小噪点） 保守一点 设置小一点 后续还有处理
                       下面这两个先不搞
                     -  然后面积也设置一个阈值 连通域面积下限(算2d包围盒)（看车子实际情况确定,还需要考虑上小车夹取块时候的情况）
                     -  再搞一个置信度（考虑）

                       --- 会不会参数过多(?)


            
    4 简单车辆筛选（硬编码） 在哪块区域是自家的车 哪块是别人的车 再根据高度信息来确定Br 
    
    5 车辆跟踪（卡尔曼滤波等）

    点云回调负责提取和跟踪更新，定时器只读取预测快照并发布，频率由 publish_hz 配置。
    可能会有的问题：现在是单线程串行处理,如果订阅回调耗时超过timer发布间隔,timer就会积压,可能会导致一下发布间隔不定和一下发布多条的问题。
                先看看现在处理耗时,再决定要不要加上多线程（这时候,卡尔曼滤波部分要加锁）
*/

/*
滴当前的包名字：opponent_tracker 
可执行文件名字：opponent_tracker
当前节点的名字：vehicle_tracker_node
订阅的话题名字：/cloud_registered_body、/aft_mapped_to_init（运动补偿开启时）
发布的话题名字：/tracked_vehicles、/transfer_zone
*/

#include <rclcpp/rclcpp.hpp>
#include "bodyCloudTransform.hpp"
#include <functional> // for std::bind, std::placeholders
#include <iomanip>
#include <sstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include "vehicle_tracking_interfaces/msg/tracked_vehicles.hpp"
#include "vehicle_tracking_interfaces/msg/tracked_vehicle.hpp"
#include "vehicle_tracking_interfaces/msg/transfer_zone.hpp"
#include "blockDetector.hpp"
#include "priorMap.hpp"
#include "cloudExtraction.hpp"
#include "fieldRegions.hpp"
#include "geometry/fieldGeometry.hpp"
#include "vehicleTracker.hpp"
#include "extractionDisplay.hpp"
#include "pipelineDebug.hpp"

class VehicleTrackingNode : public rclcpp::Node {
public:
    VehicleTrackingNode() : Node("vehicle_tracker_node"),
        debug_(*this), is_red_(declare_parameter<bool>("isRed")), field_(readFieldConfig(), is_red_),
        tracker_(readTrackerConfig(), [this](double x, double y) { return field_.vehicleIdAt(x, y); }),
        geometry_(readGeometryConfig(), field_.bounds(), field_.l1Bounds()),
        block_detector_(field_.ownTransfer(), field_.transferSurfaceZ(), readBlockConfig()) {
        //声明参数并存到成员
        publish_hz_=this->declare_parameter<double>("publish_hz",40.0);
        prior_map_path_=this->declare_parameter<std::string>("prior_map_path","map.pcd") ;
        if (!std::isfinite(publish_hz_) || publish_hz_ <= 0) {
            throw std::invalid_argument("publish_hz 必须为正数");
        }
        const double voxel_size = declare_parameter<double>("extraction.voxel_size");
        const int dilation = declare_parameter<int>("extraction.background_dilation", 0);
        const double prior_voxel_size = declare_parameter<double>("debug.prior_voxel_size", 0.05);
        // 兼容旧 YAML 的共用聚类参数，两个分支显式配置的值优先。
        ClusterConfig defaults;
        defaults.grid_size = declare_parameter<double>("extraction.grid_size", voxel_size);
        defaults.min_grid_points = declare_parameter<int>("extraction.min_grid_points", defaults.min_grid_points);
        defaults.min_grid_nums = declare_parameter<int>("extraction.min_grid_nums", defaults.min_grid_nums);
        vehicle_cluster_ = readClusterConfig("extraction.vehicle_cluster", defaults);
        block_cluster_ = readClusterConfig("extraction.block_cluster", defaults);

        // 初始化地图
        prior_map_stage_.loadPriorMap(prior_map_path_);

        // 先验地图只建一次体素索引,后续所有点云帧共用。
        extractor_ = std::make_unique<cloudExtraction>(prior_map_stage_.getPriorMap(), voxel_size, dilation);
        if (debug_.rviz) {
            display_.emplace(*this);
            const auto& prior = prior_map_stage_.getPriorMap();
            const auto displayed = display_->publishPrior(prior, prior_voxel_size);
            RCLCPP_INFO(get_logger(), "RViz 先验地图 %zu → %zu 点，显示体素 %.3f m",
                        prior->size(), displayed, prior_voxel_size);
        }
        RCLCPP_INFO(get_logger(), "点云提取器已初始化，己方%s，差分体素 %.3f m，背景膨胀 %d 格，车辆栅格 %.3f m，块栅格 %.3f m",
            is_red_ ? "红方" : "蓝方", voxel_size, dilation, vehicle_cluster_.grid_size, block_cluster_.grid_size);

        RCLCPP_INFO(get_logger(), "车辆聚类：每格至少 %d 点，至少 %d 个连通格，整簇至少 %d 点",
                    vehicle_cluster_.min_grid_points, vehicle_cluster_.min_grid_nums, vehicle_cluster_.min_cluster_points);

        // body 点云 + 局部里程计 + 帧尾 TF → 运动补偿并转到 map → 差分 → ROI → 聚类。
        std::optional<Rect> footprint;
        if (declare_parameter<bool>("extraction.self_filter.enabled", false)) {
            footprint = readRect("extraction.self_filter.footprint");
            RCLCPP_INFO(get_logger(), "车身剔除 base_link x=[%.3f, %.3f] y=[%.3f, %.3f] m",
                        footprint->min_x, footprint->max_x, footprint->min_y, footprint->max_y);
        }
        body_transform_ = std::make_unique<BodyCloudTransform>(*this,
            std::bind(&VehicleTrackingNode::processMapCloud, this, std::placeholders::_1,
                      std::placeholders::_2, std::placeholders::_3, std::placeholders::_4), footprint);
        // 创建timer
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0/publish_hz_),
            std::bind(&VehicleTrackingNode::timerCallback,this)
        );
        // 创建发布者
        publisher_ = this->create_publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>(
            "/tracked_vehicles", 
            10  // 队列深度 发数据,但订阅者处理得太慢,来不及接收,ROS 2 会在内存中开辟一个缓冲区,最多10条消息
        );
        transfer_pub_ = create_publisher<TransferMsg>("/transfer_zone", 1);
    }

private:
    using TransferMsg = vehicle_tracking_interfaces::msg::TransferZone;
    rclcpp::Publisher<TransferMsg>::SharedPtr transfer_pub_;
    PipelineDebug debug_;
    std::optional<ExtractionDisplay> display_;
    const bool is_red_;
    const FieldRegions field_;
    VehicleTracker tracker_;
    const FieldGeometry geometry_;
    const BlockDetector block_detector_;
    ClusterConfig vehicle_cluster_, block_cluster_;
    std::optional<rclcpp::Time> last_node_time_;
    rclcpp::Publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    PriorMapStage prior_map_stage_;
    std::unique_ptr<cloudExtraction> extractor_;
    std::unique_ptr<BodyCloudTransform> body_transform_;
    std::string prior_map_path_;
    double publish_hz_ ;

    // 两个时限都从最近一次成功观测的帧尾起算，单位为秒。
    TrackerConfig readTrackerConfig() {
        TrackerConfig config;
        config.tentative_gate_m = declare_parameter<double>("tracker.tentative_gate_m", config.tentative_gate_m);
        config.tentative_timeout_s = declare_parameter<double>("tracker.tentative_timeout_s", config.tentative_timeout_s);
        config.position_variance = declare_parameter<double>("tracker.position_variance", config.position_variance);
        config.velocity_variance = declare_parameter<double>("tracker.velocity_variance", config.velocity_variance);
        config.process_acceleration_std = declare_parameter<double>("tracker.process_acceleration_std", config.process_acceleration_std);
        config.min_measurement_variance = declare_parameter<double>("tracker.min_measurement_variance", config.min_measurement_variance);
        config.max_measurement_variance = declare_parameter<double>("tracker.max_measurement_variance", config.max_measurement_variance);
        config.max_mahalanobis_distance = declare_parameter<double>("tracker.max_mahalanobis_distance", config.max_mahalanobis_distance);
        config.publish_timeout_s = declare_parameter("tracker.publish_timeout_s", config.publish_timeout_s);
        config.reset_timeout_s = declare_parameter("tracker.reset_timeout_s", config.reset_timeout_s);
        auto& c = config.candidate;
        c.motion_distance_m = declare_parameter("tracker.motion_distance_m", c.motion_distance_m);
        c.stationary_time_s = declare_parameter("tracker.stationary_time_s", c.stationary_time_s);
        c.takeover_delay_s = declare_parameter("tracker.takeover_delay_s", c.takeover_delay_s);
        c.takeover_origin_m = declare_parameter("tracker.takeover_origin_m", c.takeover_origin_m);
        RCLCPP_INFO(get_logger(), "Tracker 停发 %.3f s，重置 %.3f s，越界立即重置，运动 %.2f m，"
                    "静止 %.2f s，漏检接管等待 %.2f s，起点距离上限 %.2f m",
                    config.publish_timeout_s, config.reset_timeout_s, c.motion_distance_m,
                    c.stationary_time_s, c.takeover_delay_s, c.takeover_origin_m);
        return config;
    }

    // 只有 ROS 时钟本身倒退（如回放重启）才清空轨迹，单条乱序点云由 Tracker 忽略。
    rclcpp::Time trackingNow() {
        const auto stamp = now();
        if (last_node_time_ && stamp < *last_node_time_) {
            tracker_.reset();
            RCLCPP_WARN(get_logger(), "ROS 时钟回退，重新等待两次观测确认");
        }
        last_node_time_ = stamp;
        return stamp;
    }

    // 读取矩形块
    Rect readRect(const std::string& name) {
        const auto coords = declare_parameter<std::vector<double>>(name);
        if (coords.size() != 4) {
            throw std::invalid_argument(name + " 需要 [x1, y1, x2, y2]");
        }
        const Rect rect(coords[0], coords[1], coords[2], coords[3]);
        if (!std::all_of(coords.begin(), coords.end(), [](double v) { return std::isfinite(v); }) ||
            !(rect.min_x < rect.max_x && rect.min_y < rect.max_y)) {
            throw std::invalid_argument(name + " 坐标必须有限,且矩形面积必须大于零");
        }
        return rect;
    }

    // 按分支名读取栅格及连通域参数，启动时检查参数是否合法。
    ClusterConfig readClusterConfig(const std::string& prefix, ClusterConfig config) {
        config.grid_size = declare_parameter<double>(prefix + ".grid_size", config.grid_size);
        config.min_grid_points = declare_parameter<int>(prefix + ".min_grid_points", config.min_grid_points);
        config.min_grid_nums = declare_parameter<int>(prefix + ".min_grid_nums", config.min_grid_nums);
        config.min_cluster_points = declare_parameter<int>(prefix + ".min_cluster_points", config.min_cluster_points);
        config.validate();
        return config;
    }

    // 几何门限相互独立，搜索范围只决定去哪里拟合，不直接决定删点宽度。
    GeometryConfig readGeometryConfig() {
        GeometryConfig c;
        c.enabled = declare_parameter("extraction.geometry.enabled", c.enabled);
        c.l1_z = declare_parameter("extraction.geometry.l1_z", c.l1_z);
        c.l2_z = declare_parameter("extraction.geometry.l2_z", c.l2_z);
        c.l2_half_size = declare_parameter("extraction.geometry.l2_half_size", c.l2_half_size);
        c.floor_search = declare_parameter("extraction.geometry.floor_search", c.floor_search);
        c.floor_tolerance = declare_parameter("extraction.geometry.floor_tolerance", c.floor_tolerance);
        c.max_tilt_deg = declare_parameter("extraction.geometry.max_tilt_deg", c.max_tilt_deg);
        c.wall_search = declare_parameter("extraction.geometry.wall_search", c.wall_search);
        c.wall_tolerance = declare_parameter("extraction.geometry.wall_tolerance", c.wall_tolerance);
        c.max_yaw_deg = declare_parameter("extraction.geometry.max_yaw_deg", c.max_yaw_deg);
        c.min_wall_span = declare_parameter("extraction.geometry.min_wall_span", c.min_wall_span);
        RCLCPP_INFO(get_logger(), "车辆局部几何配准%s，台面/侧壁容差 %.3f/%.3f m",
                    c.enabled ? "开启" : "关闭", c.floor_tolerance, c.wall_tolerance);
        return c;
    }

    // 读取块高度门限和台面可见性参数，单位为米和比例。
    BlockDetectorConfig readBlockConfig() {
        BlockDetectorConfig config;
        config.min_height = declare_parameter<double>("block_detector.min_height", config.min_height);
        config.surface_tolerance = declare_parameter<double>("block_detector.surface_tolerance", config.surface_tolerance);
        config.surface_grid_size = declare_parameter<double>("block_detector.surface_grid_size", config.surface_grid_size);
        config.min_visible_ratio = declare_parameter<double>("block_detector.min_visible_ratio", config.min_visible_ratio);
        return config;
    }

    // 场地几何独立于聚类参数，车辆分类和己方传递区共用同一个阵营设置。
    FieldConfig readFieldConfig() {
        FieldConfig config;
        config.bounds.min_x = declare_parameter<double>("extraction.roi.x_min");
        config.bounds.max_x = declare_parameter<double>("extraction.roi.x_max");
        config.bounds.min_y = declare_parameter<double>("extraction.roi.y_min");
        config.bounds.max_y = declare_parameter<double>("extraction.roi.y_max");
        config.z_min = declare_parameter<double>("extraction.roi.z_min");
        config.z_max = declare_parameter<double>("extraction.roi.z_max");
        config.transfer_red = readRect("extraction.transfer.red");
        config.transfer_blue = readRect("extraction.transfer.blue");
        config.transfer_surface_z = declare_parameter<double>("extraction.transfer.surface_z");
        const double margin = declare_parameter("extraction.tower_exclusion_margin", 0.0);
        RCLCPP_INFO(get_logger(), "车辆 ROI 建塔区剔除余量 %.3f m", margin);
        const char* names[] = {
            "red_store", "blue_store", "north_public", "south_public", "l1_share_1", "l1_share_2"
        };
        const char* towers[] = {"l1_1", "l1_2", "l1_3", "l1_4", "l2_1", "l2_2", "l2_3", "l2_4"};
        static_assert(std::size(names) + std::size(towers) == config.exclude.size());
        std::size_t index = 0;
        for (const auto* name : names)
            config.exclude[index++] = readRect(std::string("extraction.exclude.") + name);
        for (const auto* name : towers)
            config.exclude[index++] = FieldRegions::towerExclusion(readRect(std::string("extraction.exclude.") + name), margin);
        config.ground_red = readRect("extraction.regions.ground_red");
        config.ground_blue = readRect("extraction.regions.ground_blue");
        config.total_l1 = readRect("extraction.regions.total_l1");
        return config;
    }

    void processMapCloud(const std_msgs::msg::Header& map_header, const CloudT::Ptr& cloud_ptr,
                         PipelineDebug::Clock::time_point transform_start, std::size_t self_points) {
        debug_.beginFrame(transform_start);
        // 每帧只差分一次。车辆和传递区的簇索引分别对应各自的 ROI 点云。
        CloudT background, dilation_removed;
        const bool show_background = display_ && display_->showBackground();
        const bool show_dilation = display_ && display_->showDilationRemoved();
        const auto diff_cloud = extractor_->bgDiff(cloud_ptr, show_background ? &background : nullptr,
                                                   show_dilation ? &dilation_removed : nullptr);
        debug_.mark(PipelineDebug::Diff);
        const auto roi = field_.roiProcess(*diff_cloud, block_detector_.minPointZ());
        debug_.mark(PipelineDebug::Roi);
        // 用差分前的充分观测拟合，只删除车辆分支的残留。传递区和原始 map 坐标不变。
        CloudT removed;
        const bool show_geometry = display_ && display_->showGeometryRemoved();
        const auto geometry = geometry_.filter(*cloud_ptr, *roi.vehicles, show_geometry ? &removed : nullptr);
        debug_.mark(PipelineDebug::Geometry);
        // 全场车辆只聚类一次，连通域确定后再按簇中心划分区域和 ID。
        auto clusters = extractor_->clustering(roi.vehicles, field_.bounds(), vehicle_cluster_);
        field_.setClusterId(clusters);
        debug_.mark(PipelineDebug::VehicleCluster);
        // 更新使用帧尾采样时间而非回调到达时间；空帧也要驱动所有已初始化目标预测。
        trackingNow();
        TrackerDebug info;
        tracker_.update(clusters, rclcpp::Time(map_header.stamp).seconds(), (debug_.tracker || display_) ? &info : nullptr);
        debug_.mark(PipelineDebug::Tracking);
        // 每个成功转换的点云帧只发布一次传递区状态，沿用 map 系帧尾时间戳。
        const auto blocks = extractor_->clustering(roi.transfer, field_.ownTransfer(), block_cluster_);
        debug_.mark(PipelineDebug::BlockCluster);
        SurfaceCoverage coverage;
        const auto result = block_detector_.detect(*cloud_ptr, blocks, debug_.transfer ? &coverage : nullptr);
        debug_.mark(PipelineDebug::Detection);
        publishTransfer(map_header, result);
        if (display_) {
            if (show_geometry) display_->publishGeometryRemoved(map_header, removed);
            display_->publish(map_header, *cloud_ptr, *diff_cloud, background, dilation_removed,
                              *roi.vehicles, clusters, info);
            if (debug_.transfer) {
                display_->publishTransfer(map_header, field_, *roi.transfer, blocks, result.state, coverage);
            }
        }
        if (!debug_.finishFrame(info)) return;
        RCLCPP_INFO(get_logger(),
            "局部配准 台面=%d 删除=%zu 最大高度差=%.3f m 侧壁段=%d 删除=%zu 最大截距差=%.3f m 最大偏角=%.2f°",
            geometry.floors, geometry.floor_points, geometry.max_height_error, geometry.walls,
            geometry.wall_points, geometry.max_wall_shift, geometry.max_yaw_deg);
        RCLCPP_INFO(get_logger(),
            "车身剔除 %zu,当前帧 %zu,差分保留 %zu,车辆 ROI %zu,车辆候选簇 %zu,己方传递区 %zu 点,%s",
            self_points, cloud_ptr->size(), diff_cloud->size(), roi.vehicles->size(), clusters.size(),
            roi.transfer->size(), describeTransfer(result.state, blocks).c_str());
        if (debug_.transfer) {
            RCLCPP_INFO(get_logger(), "台面覆盖率 %d/%d (%.1f%%)，无簇判空门限 %.1f%%",
                        coverage.visible, coverage.total, 100 * coverage.ratio(), 100 * coverage.threshold);
        }
    }

    // 仅在节流日志输出时拼接候选簇坐标和最高点，便于现场核对高度门限。
    static std::string describeTransfer(BlockState state, const std::vector<Cluster>& blocks) {
        if (state == BlockState::UNKNOWN) return "UNKNOWN";
        if (state == BlockState::EMPTY) return "EMPTY";
        std::ostringstream text;
        text << "OCCUPIED,块候选簇 " << blocks.size() << std::fixed << std::setprecision(2);
        for (const auto& block : blocks) {
            text << " (" << block.mean_x << ", " << block.mean_y << ", z_max=" << block.z_max << ")";
        }
        return text.str();
    }

    // 将单帧状态和各簇的平面观测位置转为独立消息，空区和未知都不填占位坐标。
    void publishTransfer(const std_msgs::msg::Header& header, const BlockResult& result) {
        TransferMsg msg;
        msg.header = header;
        switch (result.state) {
            case BlockState::UNKNOWN: msg.state = TransferMsg::UNKNOWN; break;
            case BlockState::EMPTY: msg.state = TransferMsg::EMPTY; break;
            case BlockState::OCCUPIED: msg.state = TransferMsg::OCCUPIED; break;
        }
        msg.positions.reserve(result.positions.size());
        for (const auto& pos : result.positions) {
            auto& point = msg.positions.emplace_back();
            point.x = pos.x;
            point.y = pos.y;
        }
        transfer_pub_->publish(msg);
    }

    void timerCallback() {
        const auto stamp = trackingNow();
        vehicle_tracking_interfaces::msg::TrackedVehicles msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = "map";
        TrackerDebug info;
        for (const auto& target : tracker_.snapshot(stamp.seconds(), debug_.tracker ? &info : nullptr)) {
            auto& vehicle = msg.vehicles.emplace_back();
            vehicle.header = msg.header;
            vehicle.id = target.id;
            vehicle.x = target.x;
            vehicle.y = target.y;
            vehicle.age_since_update = target.age_since_update;
        }
        if (debug_.tracker) debug_.logSnapshotResets(info);
        // 无有效目标时也发布空数组，避免下游继续使用上一次的位置。
        publisher_->publish(msg);
        if (display_) display_->publishTracks(msg);
    }
};


int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<VehicleTrackingNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("vehicle_tracker_node"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}


/*
第二版（暂定）：
    1 原始点云过滤掉太多,不直接用这个话题的数据 （finished）

    2 担心一个点：先验图与比赛实际的场地区别有点大,所以考虑要不要融合已经建好的地图进行处理（前提：那边要有一定能够的动态污染的处理）  （应该是不用了）

    3 传递区怎么处理呢：

    4.簇的方差作为量测噪声是否合理
       
        目前使用：

        R(0,0) = cluster.variance_x;
        R(1,1) = cluster.variance_y;

        这里计算的是簇内所有点的空间分布方差。

        但是卡尔曼滤波器中的 R 描述的是目标位置观测误差的协方差。

        这两个量有一定关联，却存在区别。

        举个例子：

        簇A：   ●●●

        簇B：   ● ● ● ● ● ● ● ● ● ●

        簇 B 的空间方差通常更大，因此按照当前逻辑，滤波器会更不相信它的中心坐标。

        但是簇 B 可能拥有更多有效的点，中心坐标反而更加稳定。

        还有一个问题与马氏距离有关：

        d²=(z-Hx)^{T}(HPH^{T}+R)⁻¹(z-Hx)

        当一个簇的方差特别大时，在其他条件相同的情况下，马氏距离反而会变小。

        因此一个范围很大的噪声簇，有可能比一个位置更接近预测值的小簇更容易被选中。
*/
