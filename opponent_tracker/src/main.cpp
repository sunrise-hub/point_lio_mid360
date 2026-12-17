/*
第一版方案：
    1 先订阅/cloud_registered话题,获取当前帧的点云信息

    2 使用 tr_dt35_pointlio 发布的 map -> camera_init 静态 TF,把当前帧点云转换到 map 系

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

    思路：订阅回调组里面负责上面的1-4和5的update,预测（kalman的predict）和 发布话题 统一交给timer,现在暂定25Hz吧
    可能会有的问题：现在是单线程串行处理,如果订阅回调耗时超过timer发布间隔,timer就会积压,可能会导致一下发布间隔不定和一下发布多条的问题。
                先看看现在处理耗时,再决定要不要加上多线程（这时候,卡尔曼滤波部分要加锁）
*/

/*
滴当前的包名字：opponent_tracker 
可执行文件名字：opponent_tracker
当前节点的名字：vehicle_tracker_node
订阅的话题名字：/cloud_registered
发布的话题名字：/tracked_vehicles
*/

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <functional> // for std::bind, std::placeholders
#include <memory>
#include <stdexcept>
#include "vehicle_tracking_interfaces/msg/tracked_vehicles.hpp"
#include "vehicle_tracking_interfaces/msg/tracked_vehicle.hpp"
#include "priorMap.hpp"
#include "vehicleExtraction.hpp"
#include "extractionDisplay.hpp"

class VehicleTrackingNode : public rclcpp::Node {
public:
    VehicleTrackingNode() : Node("vehicle_tracker_node"),
        tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_, this, false), display_(*this) {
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

        // 创建订阅者
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered",          // 话题名
            rclcpp::SensorDataQoS(),      // QoS（点云常用）
            std::bind(&VehicleTrackingNode::cloudCallback, this, std::placeholders::_1)
        );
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
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    ExtractionDisplay display_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    PriorMapStage prior_map_stage_;
    std::unique_ptr<vehicleExtraction> extractor_;
    std::string prior_map_path_;
    double publish_hz_ ;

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

    void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        // Point-LIO 默认输出 camera_init 系点云。逐帧查询,以便重锚后使用新的静态 TF。
        Eigen::Matrix4f map_from_cloud;
        try {
            const auto tf = tf_buffer_.lookupTransform(
                "map", msg->header.frame_id, tf2_ros::fromMsg(msg->header.stamp));
            map_from_cloud = tf2::transformToEigen(tf).matrix().cast<float>();
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                "无法将点云从 %s 转到 map,跳过当前帧:%s", msg->header.frame_id.c_str(), e.what());
            return;
        }

        CloudT::Ptr cloud_ptr = std::make_shared<CloudT>();
        pcl::fromROSMsg(*msg, *cloud_ptr); //fromROSMsg 会做完整拷贝 
        // 将当前帧点云转到map系下
        pcl::transformPointCloud(*cloud_ptr, *cloud_ptr, map_from_cloud);
        cloud_ptr->header.frame_id = "map";

        // 差分结果保留传递区点云,后续可在车辆 ROI 过滤前单独识别块。
        CloudT background;
        const bool show_background = display_.showBackground();
        const auto diff_cloud = extractor_->bgDiff(cloud_ptr, show_background ? &background : nullptr);
        const auto roi_cloud = extractor_->roiProcess(diff_cloud);
        auto clusters = extractor_->clustering(roi_cloud);
        extractor_->setClusterId(clusters);
        auto map_header = msg->header;
        map_header.frame_id = cloud_ptr->header.frame_id;
        display_.publish(map_header, *cloud_ptr, *diff_cloud, background, *roi_cloud, clusters);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "当前帧 %zu,差分保留 %zu,ROI %zu,候选簇 %zu",
            cloud_ptr->size(), diff_cloud->size(), roi_cloud->size(), clusters.size());
    }
    void timerCallback(){
        /*
        predict和发布
        */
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
