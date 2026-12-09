#include "vehicleExtraction.hpp"
#include "common_types.hpp"
#include <unordered_set>
#include <array>
#include <queue>
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

vehicleExtraction::vehicleExtraction(const CloudT::Ptr& prior_cloud_ptr,double voxel_size,bool isRed)  // explicit 防止隐式转换
    : voxel_size_(voxel_size),prior_cloud_ptr_(prior_cloud_ptr),isRed_(isRed) // 从引用 拷贝 到值成员
{}

void vehicleExtraction::initSet(){ // 初始化set 只用一次就行
    this->prior_voxels_set_.clear();
    this->prior_voxels_set_.reserve(prior_cloud_ptr_->size()); // 预先分配空间，防止多次rehash
    for(const auto& point:*prior_cloud_ptr_){
        prior_voxels_set_.insert(getVoxelKey(point));
    }
}

CloudT::Ptr vehicleExtraction::bgDiff(const CloudT::ConstPtr& current_cloud) const{ // 点云差分
    auto output_cloud_ptr=std::make_shared<CloudT>();
    output_cloud_ptr->reserve(current_cloud->size());
    for(const auto& point:*current_cloud){ // 如果一个对象被声明为 const，那么在这个对象内部，只能调用那些同样被声明为 const 的成员函数
        if(prior_voxels_set_.find(getVoxelKey(point))==prior_voxels_set_.end()){
            output_cloud_ptr->push_back(point);
        }
    }
    return output_cloud_ptr ;
}

CloudT::Ptr vehicleExtraction::roiProcess(const CloudT::Ptr& input){ // 用bgDiff的输出作为输入
    auto output_ptr = std::make_shared<CloudT>();
    output_ptr->reserve(input->size());
    const std::array<const Rect*,14> rects={ &self_store, &other_store, &ground_ball, &sky_store, &L1_1, &L1_2, &L1_3, &L1_4, &L1_share_1, &L1_share_2, &L2_1, &L2_2, &L2_3, &L2_4};
    for (const auto& point:*input){
        if( (point.z<z_min_) || (point.z>z_max_) ) continue;
        for(const Rect* r : rects){
            if(r->contains(point.x,point.y)){
                output_ptr->push_back(point);
                break; // 找到了就赶紧终止 省点时间
            }
        }
    }
    return output_ptr;
}

std::vector<Cluster> vehicleExtraction::clustering(const CloudT::Ptr& input) { // 点云聚类

    int W = static_cast<int>(std::ceil((x_max_ - x_min_) / voxel_size_));
    int H = static_cast<int>(std::ceil((y_max_ - y_min_) / voxel_size_));
    // 展平数组
    std::vector<GridCell> cells(W * H);
    // 建格子：遍历点云，落到对应格子
    for (int i=0;i<input->size();++i){
        const auto& point = input->points[i];
        int gx = static_cast<int>((point.x - x_min_) / voxel_size_);
        int gy = static_cast<int>((point.y - y_min_) / voxel_size_);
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
    for(int k=0;k<cells.size();++k){
        if(labels[k]!=-1) continue; // 已经标记过了
        const auto& cell=cells[k];
        if(cell.empty()||(cell.point_indices.size()<min_grid_points_)){ // 这边过滤掉噪声点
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
                    if(nb.empty()||(nb.point_indices.size()<min_grid_points_)){ // 这边过滤掉噪声点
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
        if(v.size()>=min_grid_nums_){ // 过滤掉小簇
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
            clusters.push_back(cluster);
        }
    }
    return clusters;
}

// 这里的判断逻辑很简单，只要在L1区域就认为是对方的BR，其他情况根据是否在自家地面区域来判断是自家TR还是对方TR。有一个情况没有覆盖到，就是一开始Br是在地面的，这样子无法得到br的正确id.（不过这种情况下，决策应该也不需要吧）
void vehicleExtraction::setClusterId (std::vector<Cluster>& clusters) {
    for (auto& cluster:clusters){
        if (isRed_) { // 自家是红色区域
            bool in_red_zone = this->groud_red.contains(cluster.mean_x, cluster.mean_y); // 判断是否在红方地面区域 这里其实也可以简化成判断y的正负的
            bool in_L1_zone = this->total_L1.contains(cluster.mean_x, cluster.mean_y); // 判断是否在L1区域
            if (in_L1_zone){
                cluster.id=vehicle_ids::BR_OTHER; 
            }
            else if (in_red_zone && !in_L1_zone) {
                cluster.id = vehicle_ids::TR_SELF;
            } 
            else if (!in_red_zone && !in_L1_zone) {
                cluster.id = vehicle_ids::TR_OTHER;
            } 
            else {
                cluster.id = -1; // 其他情况，未定义
            }
        }
        else { // 自家区域是蓝色
            bool in_blue_zone = this->ground_blue.contains(cluster.mean_x, cluster.mean_y); // 判断是否在蓝方地面区域
            bool in_L1_zone = this->total_L1.contains(cluster.mean_x, cluster.mean_y); // 判断是否在L1区域
            if (in_L1_zone){
                cluster.id=vehicle_ids::BR_OTHER; 
            }
            else if (in_blue_zone && !in_L1_zone) {
                cluster.id = vehicle_ids::TR_SELF;
            } 
            else if (!in_blue_zone && !in_L1_zone) {
                cluster.id = vehicle_ids::TR_OTHER;
            } 
            else {
                cluster.id = -1; // 其他情况，未定义
            }
        }
    }
}

int64_t vehicleExtraction::getVoxelKey(const pcl::PointXYZI& point) const{
    int index_x=std::floor(point.x/this->voxel_size_); // 不加floor -0.1/0.2 会被截为0 而原本0.1/0.2也是截为0 会冲突 这里floor是-1
    int index_y=std::floor(point.y/this->voxel_size_);
    int index_z=std::floor(point.z/this->voxel_size_);
    // 现在这样处理 负数是以补码形式存的 前面那些会被截掉 比如-1 会变成21个1 转成十进制是两百多万 这里直接这样子写 是因为几乎不可能会出现体素坐标为两百多万的
    int64_t key = (static_cast<int64_t>(index_x) & 0x1FFFFF) << 42  // 0x1FFFFF二进制是21个1，将高于21位的数据全都去掉，左移到42-62
                | (static_cast<int64_t>(index_y) & 0x1FFFFF) << 21  // 21-41
                | (static_cast<int64_t>(index_z) & 0x1FFFFF);       //  0-20  最高为是符号位为0

    return key;
}
