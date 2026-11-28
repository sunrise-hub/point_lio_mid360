/*
第一版方案：
    1 先订阅/cloud_registered话题，获取当前帧的点云信息

    2 先只用先验图进行处理

    3 做ROI、背景差分、聚类

    4 简单车辆筛选（硬编码）认为只有在特定区域内的点云簇才是块
    
    5 车辆跟踪（卡尔曼滤波等）

    思路：订阅回调组里面负责上面的1-4和5的update,预测（kalman的predict）和 发布话题 统一交给timer，现在暂定25Hz吧
    可能会有的问题：现在是单线程串行处理，如果订阅回调耗时超过timer发布间隔，timer就会积压，可能会导致一下发布间隔不定和一下发布多条的问题。
                先看看现在处理耗时，再决定要不要加上多线程（这时候，卡尔曼滤波部分要加锁）
*/



#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <functional> // for std::bind, std::placeholders
#include "vehicle_tracking_interfaces/msg/tracked_vehicles.hpp"
#include "vehicle_tracking_interfaces/msg/tracked_vehicle.hpp"

class VehicleTrackingNode : public rclcpp::Node {
public:
    VehicleTrackingNode() : Node("vehicle_tracker_node") {
        //声明参数并存到成员
        pushlish_hz_=this->declare_parameter<double>("pushlish_hz_",40.0);
        // 创建订阅者
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cloud_registered",          // 话题名
            rclcpp::SensorDataQoS(),      // QoS（点云常用）
            std::bind(&VehicleTrackingNode::cloudCallback, this, std::placeholders::_1)
        );
        // 创建timer
        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0/pushlish_hz_),
            std::bind(&VehicleTrackingNode::timerCallback,this)
        );
        // 创建发布者
        publisher_ = this->create_publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>(
            "/tracked_vehicles", 
            10  // 队列深度 发数据，但订阅者处理得太慢，来不及接收,ROS 2 会在内存中开辟一个缓冲区,最多10条消息
        );   
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<vehicle_tracking_interfaces::msg::TrackedVehicles>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    double pushlish_hz_ ;
    
    void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        pcl::PointCloud<pcl::PointXYZI> cloud;
        pcl::fromROSMsg(*msg, cloud); //fromROSMsg 会做完整拷贝 

        RCLCPP_INFO(this->get_logger(), "收到点云: %zu 个点", cloud.size());
        
        /*
        这里放2-4步的处理和第五步的update
        */
    }
    void timerCallback(){

    }
};


int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VehicleTrackingNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


/*
第二版（暂定）：
    1 原始点云过滤掉太多，不直接用这个话题的数据

    2 担心一个点：先验图与比赛实际的场地区别有点大，所以考虑要不要融合已经建好的地图进行处理（前提：那边要有一定能够的动态污染的处理）

    3 后续再说
*/
