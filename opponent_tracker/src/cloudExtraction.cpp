#include "cloudExtraction.hpp"
#include <pcl/common/point_tests.h>
#include <queue>
#include <stdexcept>

namespace {
struct VoxelIndex {
    int x, y, z;
};

// 负坐标也要向下取整，避免原点两侧被划进同一格。
VoxelIndex voxelIndex(const pcl::PointXYZI& point, double size) {
    return {static_cast<int>(std::floor(point.x / size)),
            static_cast<int>(std::floor(point.y / size)),
            static_cast<int>(std::floor(point.z / size))};
}

// 每轴取低 21 位，先在各轴上加偏移再编码，避免跨轴进位。
int64_t voxelKey(VoxelIndex index) {
    return ((static_cast<int64_t>(index.x) & 0x1FFFFF) << 42) |
           ((static_cast<int64_t>(index.y) & 0x1FFFFF) << 21) |
            (static_cast<int64_t>(index.z) & 0x1FFFFF);
}
}  // namespace

void ClusterConfig::validate() const {
    if (!std::isfinite(grid_size) || grid_size <= 0 || min_grid_points <= 0 || min_grid_nums <= 0 ||
        min_cluster_points <= 0) {
        throw std::invalid_argument("栅格尺寸、单格点数、连通格数和整簇点数下限必须为正");
    }
}

cloudExtraction::cloudExtraction(const CloudT::ConstPtr& prior_cloud_ptr, double voxel_size, int dilation)
    : voxel_size_(voxel_size) {
    if (!prior_cloud_ptr || prior_cloud_ptr->empty()) {
        throw std::invalid_argument("先验地图为空");
    }
    if (!std::isfinite(voxel_size_) || voxel_size_ <= 0) {
        throw std::invalid_argument("差分体素尺寸必须为有限正数");
    }
    if (dilation < 0 || dilation > 2) {
        throw std::invalid_argument("extraction.background_dilation 只支持 0、1、2 格");
    }
    initSet(*prior_cloud_ptr, dilation);
}

void cloudExtraction::initSet(const CloudT& prior_cloud, int dilation) {
    std::vector<VoxelIndex> seeds;
    prior_voxels_.reserve(prior_cloud.size());
    for (const auto& point : prior_cloud) {
        if (!pcl::isFinite(point)) continue;
        const auto index = voxelIndex(point, voxel_size_);
        const bool inserted = prior_voxels_.try_emplace(voxelKey(index), VoxelKind::Prior).second;
        if (inserted && dilation > 0) seeds.push_back(index);
    }
    // 只扩展去重后的原始格。重叠时保留 Prior 标记，便于区分额外剔除的点。
    for (const auto& seed : seeds) {
        for (int dx = -dilation; dx <= dilation; ++dx) {
            for (int dy = -dilation; dy <= dilation; ++dy) {
                for (int dz = -dilation; dz <= dilation; ++dz) {
                    const auto key = voxelKey({seed.x + dx, seed.y + dy, seed.z + dz});
                    prior_voxels_.try_emplace(key, VoxelKind::Dilated);
                }
            }
        }
    }
}

CloudT::Ptr cloudExtraction::bgDiff(const CloudT::ConstPtr& current_cloud, CloudT* background,
                                   CloudT* dilation_removed) const {
    auto diff = std::make_shared<CloudT>();
    for (auto* output : {diff.get(), background, dilation_removed}) {
        if (!output) continue;
        output->clear();
        output->header = current_cloud->header;
        output->reserve(current_cloud->size());
    }
    for (const auto& point : *current_cloud) {
        if (!pcl::isFinite(point)) continue;
        const auto it = prior_voxels_.find(voxelKey(voxelIndex(point, voxel_size_)));
        if (it == prior_voxels_.end()) {
            diff->push_back(point);
            continue;
        }
        if (background) background->push_back(point);
        if (dilation_removed && it->second == VoxelKind::Dilated) dilation_removed->push_back(point);
    }
    return diff;
}

std::vector<Cluster> cloudExtraction::clustering(const CloudT::Ptr& input, const Rect& bounds,const ClusterConfig& config) const {
    config.validate();
    if (input->size() < static_cast<std::size_t>(config.min_cluster_points)) return {};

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
        // 允许稀疏格连接相邻回波，等整个连通域搜索完再判断总点数。
        std::size_t point_count = 0;
        while(!q.empty()){
            int idx=q.front();
            q.pop();
            point_count += cells[idx].point_indices.size();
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
        if (v.size() >= static_cast<std::size_t>(config.min_grid_nums) &&
            point_count >= static_cast<std::size_t>(config.min_cluster_points)) {
            Cluster cluster;
            cluster.point_indices.reserve(point_count);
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
