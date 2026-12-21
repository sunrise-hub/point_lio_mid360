#pragma once
/*
    放这种公共类型头文件 后续要用的就直接引用这个头文件 
*/

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

using CloudT = pcl::PointCloud<pcl::PointXYZI>;
