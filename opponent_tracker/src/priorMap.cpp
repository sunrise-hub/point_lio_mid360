#include "priorMap.hpp"
#include <pcl/io/pcd_io.h>
#include <stdexcept>


const CloudT::Ptr& PriorMapStage::getPriorMap() const { // 第二个const 表示这个函数不修改类成员
    return prior_map_;
}


void PriorMapStage::loadPriorMap(const std::string& file_path){ 
    prior_map_.reset(new CloudT);              // 先建一个空点云，让指针指向它
    if (pcl::io::loadPCDFile<CloudT::PointType>(file_path, *prior_map_) == -1) {
        prior_map_.reset();                    // 读失败就释放，保持"空"的语义
        throw std::runtime_error("load prior map failed: " + file_path);
    }
    if (prior_map_->empty()) {                 // 文件能开但没点，也算坏
        prior_map_.reset();
        throw std::runtime_error("prior map empty: " + file_path);
    }
}
