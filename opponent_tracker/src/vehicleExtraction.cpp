#include "vehicleExtraction.hpp"
#include <pcl/common/point_tests.h>
#include <queue>
#include <stdexcept>
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

vehicleExtraction::vehicleExtraction(const CloudT::ConstPtr& prior_cloud_ptr,
                                     const ExtractionConfig& config, bool isRed)
    : config_(config), isRed_(isRed)
{
    if (!prior_cloud_ptr || prior_cloud_ptr->empty()) {
        throw std::invalid_argument("先验地图为空");
    }
    if (!std::isfinite(config.voxel_size) || config.voxel_size <= 0 ||
        !std::isfinite(config.grid_size) || config.grid_size <= 0 ||
        config.min_grid_points <= 0 || config.min_grid_nums <= 0) {
        throw std::invalid_argument("体素尺寸、栅格尺寸、栅格点数和连通域栅格数必须为正");
    }
    if (!(config.x_min < config.x_max && config.y_min < config.y_max &&
          config.z_min < config.z_max && std::isfinite(config.z_min) && std::isfinite(config.z_max))) {
        throw std::invalid_argument("ROI 各轴下限必须小于上限");
    }
    const double width = std::ceil((config.x_max - config.x_min) / config.grid_size);
    const double height = std::ceil((config.y_max - config.y_min) / config.grid_size);
    if (width * height > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("ROI 栅格数超出索引范围");
    }
    initSet(*prior_cloud_ptr); // 实例初始化的时候就把先验地图转为体素地图了
}

void vehicleExtraction::initSet(const CloudT& prior_cloud) {
    prior_voxels_set_.reserve(prior_cloud.size());
    for (const auto& point : prior_cloud) {
        if (pcl::isFinite(point)) prior_voxels_set_.insert(getVoxelKey(point));
    }
}

CloudT::Ptr vehicleExtraction::bgDiff(const CloudT::ConstPtr& current_cloud, CloudT* background) const {
    auto output_cloud_ptr=std::make_shared<CloudT>();
    output_cloud_ptr->header = current_cloud->header;
    output_cloud_ptr->reserve(current_cloud->size());
    if (background) {
        background->clear();
        background->header = current_cloud->header;
        background->reserve(current_cloud->size());
    }
    for(const auto& point:*current_cloud){ // 如果一个对象被声明为 const，那么在这个对象内部，只能调用那些同样被声明为 const 的成员函数
        if (!pcl::isFinite(point)) continue;
        if(prior_voxels_set_.find(getVoxelKey(point))==prior_voxels_set_.end()){
            output_cloud_ptr->push_back(point);
        } else if (background) {
            background->push_back(point);
        }
    }
    return output_cloud_ptr ;
}

CloudT::Ptr vehicleExtraction::roiProcess(const CloudT::Ptr& input){ // 用bgDiff的输出作为输入
    auto output_ptr = std::make_shared<CloudT>();
    output_ptr->reserve(input->size());
    output_ptr->header = input->header;
    // 在roi区域的都去掉
    for (const auto& point : *input) {
        // XY 上界与栅格索引一致，避免边界点落到下一行或列。
        if (!pcl::isFinite(point) || point.x < config_.x_min || point.x >= config_.x_max ||
            point.y < config_.y_min || point.y >= config_.y_max ||
            point.z < config_.z_min || point.z > config_.z_max) continue;
        const bool excluded = std::any_of(config_.exclude.begin(), config_.exclude.end(),
            [&](const Rect& rect) { return rect.contains(point.x, point.y); });
        if (!excluded) output_ptr->push_back(point);
    }
    return output_ptr;
}

std::vector<Cluster> vehicleExtraction::clustering(const CloudT::Ptr& input) { // 点云聚类
    if (input->empty()) return {};

    int W = static_cast<int>(std::ceil((config_.x_max - config_.x_min) / config_.grid_size));
    int H = static_cast<int>(std::ceil((config_.y_max - config_.y_min) / config_.grid_size));
    // 展平数组
    std::vector<GridCell> cells(W * H);
    // 建格子：遍历点云，落到对应格子
    for (std::size_t i=0;i<input->size();++i){
        const auto& point = input->points[i];
        int gx = static_cast<int>((point.x - config_.x_min) / config_.grid_size);
        int gy = static_cast<int>((point.y - config_.y_min) / config_.grid_size);
        if (gx < 0 || gx >= W || gy < 0 || gy >= H) continue;  // 越界丢弃
        GridCell& c = cells[gy * W + gx];   // 展平索引
        // 更新格子信息
        c.x_index = gx;
        c.y_index = gy;
        c.point_indices.push_back(i);
        c.z_min = std::min(c.z_min, static_cast<float>(point.z));
        c.z_max = std::max(c.z_max, static_cast<float>(point.z));
        c.z_sum += static_cast<float>(point.z);
        c.x_sum += static_cast<float>(point.x);
        c.y_sum += static_cast<float>(point.y);
    }
    // 下面是bfs搜索
    int cur_label_num=-1;
    std::vector<Cluster> clusters;  // 存储处理后的点云簇
    std::vector<int> labels(cells.size(), -1); // -1表示未标记
    for(int k=0;k<W*H;++k){
        if(labels[k]!=-1) continue; // 已经标记过了
        const auto& cell=cells[k];
        if(cell.empty()||(cell.point_indices.size()<static_cast<std::size_t>(config_.min_grid_points))){ // 这边过滤掉噪声点
            labels[k]=-2;
            continue;
        }
        cur_label_num++;
        std::queue<int> q;   // bfs搜索用的队列
        std::vector<int> v;  // 存储当前簇的格子索引
        q.push(k);
        v.push_back(k);
        labels[k]=cur_label_num;
        while(!q.empty()){
            int idx=q.front();
            q.pop();
            int gy=idx/W;
            int gx=idx%W;
            // 遍历8邻域
            for(int di=-1;di<=1;di++){
                for(int dj=-1;dj<=1;dj++){
                    int nx = gx + di;
                    int ny = gy + dj;
                    if (nx < 0 || nx >= W || ny < 0 || ny >= H) continue; // 越界
                    int index=(gy+dj)*W+(gx+di);
                    const GridCell& nb = cells[index];
                    if(labels[index]!=-1) continue; // 已经标记过了
                    if(nb.empty()||(nb.point_indices.size()<static_cast<std::size_t>(config_.min_grid_points))){ // 这边过滤掉噪声点
                        labels[index]=-2;
                        continue;
                    }
                    q.push(index);
                    v.push_back(index);
                    labels[index]=cur_label_num;
                }
            }
        }
        // 到这里处理完了一个簇 v里面是这一个簇的所有格子索引
        if(v.size()>=static_cast<std::size_t>(config_.min_grid_nums)){ // 过滤掉小簇
            Cluster cluster;
            cluster.grid_count=v.size();
            float sum_x=0.f,sum_y=0.f;
            for(int idx:v){
                const auto& nb=cells[idx];
                cluster.min_gx = std::min(cluster.min_gx, nb.x_index);
                cluster.max_gx = std::max(cluster.max_gx, nb.x_index);
                cluster.min_gy = std::min(cluster.min_gy, nb.y_index);
                cluster.max_gy = std::max(cluster.max_gy, nb.y_index);
                cluster.z_min = std::min(cluster.z_min, nb.z_min);
                cluster.z_max = std::max(cluster.z_max, nb.z_max);
                cluster.point_indices.insert(cluster.point_indices.end(),nb.point_indices.begin(),nb.point_indices.end());
                sum_x += nb.x_sum;
                sum_y += nb.y_sum;
            }
            cluster.mean_x = sum_x / cluster.point_indices.size();
            cluster.mean_y = sum_y / cluster.point_indices.size();
            double squared_sum_x = 0.0;
            double squared_sum_y = 0.0;
            for (int point_index : cluster.point_indices) {
                const auto& point = input->points[point_index];
                const double dx = point.x - cluster.mean_x;
                const double dy = point.y - cluster.mean_y;
                squared_sum_x += dx * dx;
                squared_sum_y += dy * dy;
            }
            cluster.variance_x = squared_sum_x / cluster.point_indices.size();
            cluster.variance_y = squared_sum_y / cluster.point_indices.size();
            clusters.push_back(std::move(cluster));
        }
    }
    return clusters;
}

// 这里的判断逻辑很简单，只要在L1区域就认为是对方的BR，其他情况根据是否在自家地面区域来判断是自家TR还是对方TR。有一个情况没有覆盖到，就是一开始Br是在地面的，这样子无法得到br的正确id.（不过这种情况下，决策应该也不需要吧）
void vehicleExtraction::setClusterId (std::vector<Cluster>& clusters) {
    for (auto& cluster : clusters) {
        const float x = cluster.mean_x, y = cluster.mean_y;
        if (config_.total_l1.contains(x, y)) {
            cluster.id = vehicle_ids::BR_OTHER;
            continue;
        }
        const bool red = config_.ground_red.contains(x, y);
        const bool blue = config_.ground_blue.contains(x, y);
        // 中线或未覆盖的区域无法唯一判定阵营。
        if (red == blue) cluster.id = -1;
        else cluster.id = (red == isRed_) ? vehicle_ids::TR_SELF : vehicle_ids::TR_OTHER;
    }
}

int64_t vehicleExtraction::getVoxelKey(const pcl::PointXYZI& point) const{
    int index_x=std::floor(point.x/config_.voxel_size); // 不加floor -0.1/0.2 会被截为0 而原本0.1/0.2也是截为0 会冲突 这里floor是-1
    int index_y=std::floor(point.y/config_.voxel_size);
    int index_z=std::floor(point.z/config_.voxel_size);
    // 现在这样处理 负数是以补码形式存的 前面那些会被截掉 比如-1 会变成21个1 转成十进制是两百多万 这里直接这样子写 是因为几乎不可能会出现体素坐标为两百多万的
    int64_t key = (static_cast<int64_t>(index_x) & 0x1FFFFF) << 42  // 0x1FFFFF二进制是21个1，将高于21位的数据全都去掉，左移到42-62
                | (static_cast<int64_t>(index_y) & 0x1FFFFF) << 21  // 21-41
                | (static_cast<int64_t>(index_z) & 0x1FFFFF);       //  0-20  最高为是符号位为0

    return key;
}
