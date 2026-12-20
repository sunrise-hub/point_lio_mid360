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
发布的话题名字：/tracked_vehicles
*/

#include <rclcpp/rclcpp.hpp>
#include "bodyCloudTransform.hpp"
#include <functional> // for std::bind, std::placeholders
#include <memory>
#include <optional>
#include <stdexcept>
#include "vehicle_tracking_interfaces/msg/tracked_vehicles.hpp"
#include "vehicle_tracking_interfaces/msg/tracked_vehicle.hpp"
#include "priorMap.hpp"
#include "vehicleExtraction.hpp"
#include "vehicleTracker.hpp"
#include "extractionDisplay.hpp"

class VehicleTrackingNode : public rclcpp::Node {
public:
    VehicleTrackingNode() : Node("vehicle_tracker_node"),
        display_(*this), tracker_(readTrackerConfig()) {
        //声明参数并存到成员
        publish_hz_=this->declare_parameter<double>("publish_hz",40.0);
        prior_map_path_=this->declare_parameter<std::string>("prior_map_path","map.pcd") ;
        if (!std::isfinite(publish_hz_) || publish_hz_ <= 0) {
            throw std::invalid_argument("publish_hz 必须为正数");
        }
        const bool isRed = this->declare_parameter<bool>("isRed");
        const auto config = readExtractionConfig();

        // 初始化地图
        prior_map_stage_.loadPriorMap(prior_map_path_);

        // 先验地图只建一次体素索引,后续所有点云帧共用。
        extractor_ = std::make_unique<vehicleExtraction>(
            prior_map_stage_.getPriorMap(), config, isRed);
        display_.publishPrior(*prior_map_stage_.getPriorMap());
        RCLCPP_INFO(get_logger(), "车辆提取器已初始化，己方%s，差分体素 %.3f m，聚类栅格 %.3f m",
            isRed ? "红方" : "蓝方", config.voxel_size, config.grid_size);

        // body 点云 + 局部里程计 + 帧尾 TF → 运动补偿并转到 map → 差分 → ROI → 聚类。
        body_transform_ = std::make_unique<BodyCloudTransform>(*this,
            std::bind(&VehicleTrackingNode::processMapCloud, this, std::placeholders::_1, std::placeholders::_2));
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
    }

private:
    ExtractionDisplay display_;
    VehicleTracker tracker_;
    std::optional<rclcpp::Time> last_node_time_;
    rclcpp::Publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    PriorMapStage prior_map_stage_;
    std::unique_ptr<vehicleExtraction> extractor_;
    std::unique_ptr<BodyCloudTransform> body_transform_;
    std::string prior_map_path_;
    double publish_hz_ ;

    // 从 YAML 读取跟踪参数；丢帧数先按有符号整数校验，避免负值转为巨大的 size_t。
    TrackerConfig readTrackerConfig() {
        TrackerConfig config;
        config.tentative_gate_m = declare_parameter<double>("tracker.tentative_gate_m", config.tentative_gate_m);
        config.tentative_timeout_s = declare_parameter<double>("tracker.tentative_timeout_s", config.tentative_timeout_s);
        config.position_variance = declare_parameter<double>("tracker.position_variance", config.position_variance);
        config.velocity_variance = declare_parameter<double>("tracker.velocity_variance", config.velocity_variance);
        config.process_acceleration_std = declare_parameter<double>(
            "tracker.process_acceleration_std", config.process_acceleration_std);
        config.min_measurement_variance = declare_parameter<double>(
            "tracker.min_measurement_variance", config.min_measurement_variance);
        config.max_measurement_variance = declare_parameter<double>(
            "tracker.max_measurement_variance", config.max_measurement_variance);
        config.max_mahalanobis_distance = declare_parameter<double>(
            "tracker.max_mahalanobis_distance", config.max_mahalanobis_distance);
        const int missed = declare_parameter<int>("tracker.max_missed_frame", config.max_missed_frame);
        if (missed <= 0) throw std::invalid_argument("tracker.max_missed_frame 必须为正整数");
        config.max_missed_frame = missed;
        config.cloud_hz = declare_parameter<double>("tracker.cloud_hz", config.cloud_hz);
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

    // 读取和加载提取器的配置
    ExtractionConfig readExtractionConfig() {
        ExtractionConfig config;
        config.voxel_size = declare_parameter<double>("extraction.voxel_size");
        // 兼容旧配置，未指定聚类栅格尺寸时沿用体素尺寸。
        config.grid_size = declare_parameter<double>("extraction.grid_size", config.voxel_size);
        config.min_grid_points = declare_parameter<int>("extraction.min_grid_points", config.min_grid_points);
        config.min_grid_nums = declare_parameter<int>("extraction.min_grid_nums", config.min_grid_nums);
        config.x_min = declare_parameter<double>("extraction.roi.x_min");
        config.x_max = declare_parameter<double>("extraction.roi.x_max");
        config.y_min = declare_parameter<double>("extraction.roi.y_min");
        config.y_max = declare_parameter<double>("extraction.roi.y_max");
        config.z_min = declare_parameter<double>("extraction.roi.z_min");
        config.z_max = declare_parameter<double>("extraction.roi.z_max");
        const char* names[] = {
            "red_store", "blue_store", "north_public", "south_public",
            "l1_1", "l1_2", "l1_3", "l1_4", "l1_share_1", "l1_share_2",
            "l2_1", "l2_2", "l2_3", "l2_4"
        };
        static_assert(std::size(names) == config.exclude.size());
        for (std::size_t i = 0; i < config.exclude.size(); ++i) {
            config.exclude[i] = readRect(std::string("extraction.exclude.") + names[i]);
        }
        config.ground_red = readRect("extraction.regions.ground_red");
        config.ground_blue = readRect("extraction.regions.ground_blue");
        config.total_l1 = readRect("extraction.regions.total_l1");
        return config;
    }

    void processMapCloud(const std_msgs::msg::Header& map_header, const CloudT::Ptr& cloud_ptr) {
        // 差分结果保留传递区点云,后续可在车辆 ROI 过滤前单独识别块。
        CloudT background;
        const bool show_background = display_.showBackground();
        const auto diff_cloud = extractor_->bgDiff(cloud_ptr, show_background ? &background : nullptr);
        const auto roi_cloud = extractor_->roiProcess(diff_cloud);
        auto clusters = extractor_->clustering(roi_cloud);
        extractor_->setClusterId(clusters);
        // 更新使用帧尾采样时间而非回调到达时间；空帧也要驱动所有已初始化目标预测。
        trackingNow();
        tracker_.update(clusters, rclcpp::Time(map_header.stamp).seconds());
        display_.publish(map_header, *cloud_ptr, *diff_cloud, background, *roi_cloud, clusters);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "当前帧 %zu,差分保留 %zu,ROI %zu,候选簇 %zu",
            cloud_ptr->size(), diff_cloud->size(), roi_cloud->size(), clusters.size());
    }
    void timerCallback() {
        const auto stamp = trackingNow();
        vehicle_tracking_interfaces::msg::TrackedVehicles msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = "map";
        for (const auto& target : tracker_.snapshot(stamp.seconds())) {
            auto& vehicle = msg.vehicles.emplace_back();
            vehicle.header = msg.header;
            vehicle.id = target.id;
            vehicle.x = target.x;
            vehicle.y = target.y;
            vehicle.age_since_update = target.age_since_update;
        }
        // 无有效目标时也发布空数组，避免下游继续使用上一次的位置。
        publisher_->publish(msg);
        display_.publishTracks(msg);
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
    1 原始点云过滤掉太多,不直接用这个话题的数据

    2 担心一个点：先验图与比赛实际的场地区别有点大,所以考虑要不要融合已经建好的地图进行处理（前提：那边要有一定能够的动态污染的处理）

    3 后续再说
*/
