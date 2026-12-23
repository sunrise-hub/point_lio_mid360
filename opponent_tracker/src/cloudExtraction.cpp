#include "cloudExtraction.hpp"
#include <pcl/common/point_tests.h>
#include <queue>
#include <stdexcept>

void ClusterConfig::validate() const {
    if (!std::isfinite(grid_size) || grid_size <= 0 || min_grid_points <= 0 || min_grid_nums <= 0) {
        throw std::invalid_argument("栅格尺寸、栅格点数和连通域栅格数必须为正");
    }
}

cloudExtraction::cloudExtraction(const CloudT::ConstPtr& prior_cloud_ptr, double voxel_size)
    : voxel_size_(voxel_size) {
    if (!prior_cloud_ptr || prior_cloud_ptr->empty()) {
        throw std::invalid_argument("先验地图为空");
    }
    if (!std::isfinite(voxel_size_) || voxel_size_ <= 0) {
        throw std::invalid_argument("差分体素尺寸必须为有限正数");
    }
    initSet(*prior_cloud_ptr); // 实例初始化的时候就把先验地图转为体素地图了
}

void cloudExtraction::initSet(const CloudT& prior_cloud) {
    prior_voxels_set_.reserve(prior_cloud.size());
    for (const auto& point : prior_cloud) {
        if (pcl::isFinite(point)) prior_voxels_set_.insert(getVoxelKey(point));
    }
}

CloudT::Ptr cloudExtraction::bgDiff(const CloudT::ConstPtr& current_cloud, CloudT* background) const {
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

std::vector<Cluster> cloudExtraction::clustering(const CloudT::Ptr& input, const Rect& bounds,const ClusterConfig& config) const {
    config.validate();
    if (input->empty()) return {};

    const double width = std::ceil((bounds.max_x - bounds.min_x) / config.grid_size);
    const double height = std::ceil((bounds.max_y - bounds.min_y) / config.grid_size);
    if (!(width > 0 && height > 0 && width * height <= std::numeric_limits<int>::max())) {
        throw std::invalid_argument("ROI 栅格数超出索引范围");
    }
    const int W = static_cast<int>(width);
    const int H = static_cast<int>(height);
    // 展平数组
    std::vector<GridCell> cells(W * H);
    // 建格子：遍历点云，落到对应格子
    for (std::size_t i=0;i<input->size();++i){
        const auto& point = input->points[i];
        if (!bounds.contains(point.x, point.y)) continue;
        // 传递区含上边界，恰好落在边缘的点归入最后一格。
        int gx = std::min(W - 1, static_cast<int>((point.x - bounds.min_x) / config.grid_size));
        int gy = std::min(H - 1, static_cast<int>((point.y - bounds.min_y) / config.grid_size));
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
        if(cell.empty()||(cell.point_indices.size()<static_cast<std::size_t>(config.min_grid_points))){ // 这边过滤掉噪声点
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
                    if(nb.empty()||(nb.point_indices.size()<static_cast<std::size_t>(config.min_grid_points))){ // 这边过滤掉噪声点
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
        if(v.size()>=static_cast<std::size_t>(config.min_grid_nums)){ // 过滤掉小簇
            Cluster cluster;
            cluster.grid_count=v.size();
            float sum_x=0.f,sum_y=0.f,sum_z=0.f;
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
                sum_z += nb.z_sum;
            }
            cluster.mean_x = sum_x / cluster.point_indices.size();
            cluster.mean_y = sum_y / cluster.point_indices.size();
            cluster.mean_z = sum_z / cluster.point_indices.size();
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

int64_t cloudExtraction::getVoxelKey(const pcl::PointXYZI& point) const{
    int index_x=std::floor(point.x/voxel_size_); // 不加floor -0.1/0.2 会被截为0 而原本0.1/0.2也是截为0 会冲突 这里floor是-1
    int index_y=std::floor(point.y/voxel_size_);
    int index_z=std::floor(point.z/voxel_size_);
    // 现在这样处理 负数是以补码形式存的 前面那些会被截掉 比如-1 会变成21个1 转成十进制是两百多万 这里直接这样子写 是因为几乎不可能会出现体素坐标为两百多万的
    int64_t key = (static_cast<int64_t>(index_x) & 0x1FFFFF) << 42  // 0x1FFFFF二进制是21个1，将高于21位的数据全都去掉，左移到42-62
                | (static_cast<int64_t>(index_y) & 0x1FFFFF) << 21  // 21-41
                | (static_cast<int64_t>(index_z) & 0x1FFFFF);       //  0-20  最高为是符号位为0

    return key;
}
