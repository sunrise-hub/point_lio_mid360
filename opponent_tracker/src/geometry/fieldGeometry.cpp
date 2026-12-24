#include "fieldGeometry.hpp"
#include <pcl/common/point_tests.h>
#include <Eigen/Cholesky>
#include <random>

namespace {
using Point = CloudT::PointType;
constexpr double rad = M_PI / 180.;
using Samples = std::vector<Eigen::Vector3d>;

// 每个模型都带有观测范围，避免把短墙无限延长，或把局部拟合的台面外推到远处。
struct Surface {
    Eigen::Vector3d normal;
    double intercept;
    Rect area;
    double z_min, z_max;
    int level;
    bool wall;

    // 比较点到配准后先验面的法向距离，法向量已归一化。
    bool matches(const Point& p, const GeometryConfig& cfg) const {
        if (!area.contains(p.x, p.y) || p.z < z_min || p.z > z_max) return false;
        const double distance = normal.dot(p.getVector3fMap().cast<double>()) - intercept;
        return std::abs(distance) <= (wall ? cfg.wall_tolerance : cfg.floor_tolerance);
    }
};

// 在台面内部取样，不把台阶交界处、场地边沿或另一层的回波拿来当水平面。
bool interior(const Rect& area, double x, double y, double margin) {
    return x > area.min_x + margin && x < area.max_x - margin &&
           y > area.min_y + margin && y < area.max_y - margin;
}

// 拟合 z = ax + by + c。先用固定种子的 RANSAC 排除车辆、坡道，再用内点精修。
void fitFloor(const Samples& points, int level, double height, const GeometryConfig& cfg,
              std::vector<Surface>& surfaces, GeometryStats& stats) {
    constexpr std::size_t min_points = 24;
    if (points.size() < min_points) return;
    const double slope = std::tan(cfg.max_tilt_deg * rad);
    const double tol = cfg.floor_tolerance;
    std::mt19937 rng(42);
    std::uniform_int_distribution<std::size_t> pick(0, points.size() - 1);
    Eigen::Vector3d best = Eigen::Vector3d::Zero();
    std::size_t votes = 0;
    for (int i = 0; i < 80; ++i) {
        const auto& p = points[pick(rng)];
        const auto& q = points[pick(rng)];
        const auto& r = points[pick(rng)];
        Eigen::Vector3d n = (q-p).cross(r-p);
        if (std::abs(n.z()) < 0.04 || n.head<2>().norm() > slope * std::abs(n.z())) continue;
        const double nz = n.z();
        n /= nz;
        const double d = n.dot(p);
        std::size_t count = 0;
        for (const auto& v : points) count += std::abs(n.dot(v) - d) < tol;
        if (count > votes) {
            votes = count;
            best << -n.x(), -n.y(), d;
        }
    }
    if (votes < min_points || votes * 2 < points.size()) return;
    Eigen::Matrix3d sum = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    Eigen::Vector3d low = points.front(), high = low;
    std::size_t count = 0;
    for (const auto& p : points) {
        const Eigen::Vector3d row(p.x(), p.y(), 1);
        if (std::abs(row.dot(best) - p.z()) > tol) continue;
        sum += row * row.transpose();
        rhs += row * p.z();
        if (count == 0) low = high = p;
        ++count;
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    if (count < min_points) return;
    // 投影至少要有二维面积，拒绝细线和小块车顶（最小主轴标准差 18 cm）。
    const auto mean = (sum.topRightCorner<2,1>() / count).eval();
    const Eigen::Matrix2d cov = sum.topLeftCorner<2,2>() / count - mean * mean.transpose();
    const Eigen::Matrix2d spread = cov - 0.18 * 0.18 * Eigen::Matrix2d::Identity();
    if (spread(0,0) <= 0 || spread.determinant() <= 0 || (high-low).head<2>().maxCoeff() < 1.0) return;
    const Eigen::Vector3d fit = sum.ldlt().solve(rhs);
    if (!fit.allFinite() || fit.head<2>().norm() > slope) return;
    const double delta = fit.head<2>().dot(mean) + fit.z() - height;
    if (std::abs(delta) > cfg.floor_search) return;
    const Eigen::Vector3d n(-fit.x(), -fit.y(), 1);
    surfaces.push_back({n.normalized(), fit.z()/n.norm(), {float(low.x()), float(low.y()),
                        float(high.x()), float(high.y())}, height-cfg.floor_search, height+cfg.floor_search, level, false});
    ++stats.floors;
    stats.max_height_error = std::max(stats.max_height_error, std::abs(delta));
}

// 令 u 沿墙、v 垂直于墙。配准只求 v = k*u + b，不猜测沿墙平移。
// 有限角度内搜索截距峰值，随后用近邻点最小二乘精修。车身小平面不能单独通过跨度检查。
void fitWall(const Samples& points, int level, bool x_wall, double expected, const GeometryConfig& cfg,
             std::vector<Surface>& surfaces, GeometryStats& stats) {
    constexpr int min_points = 24;
    if (points.size() < min_points) return;
    const double tol = cfg.wall_tolerance;
    const double slope = std::tan(cfg.max_yaw_deg * rad);
    double k = 0, b = expected;
    int best = 0;
    std::vector<int> bins(1 + static_cast<int>(std::ceil(2*cfg.wall_search / tol)));
    for (int i = -14; i <= 14; ++i) {
        const double trial = slope * i / 14;
        std::fill(bins.begin(), bins.end(), 0);
        for (const auto& p : points) {
            const double offset = p.y() - trial*p.x() - expected;
            if (std::abs(offset) > cfg.wall_search) continue;
            const int bin = std::lround((offset + cfg.wall_search) / tol);
            if (++bins[bin] > best) {
                best = bins[bin];
                b = expected - cfg.wall_search + bin*tol;
                k = trial;
            }
        }
    }
    if (best < min_points/2) return;
    for (int pass = 0; pass < 2; ++pass) {
        double su = 0, sv = 0, suu = 0, suv = 0;
        int n = 0;
        for (const auto& p : points) {
            if (std::abs(p.y() - k*p.x() - b) > tol) continue;
            su += p.x(); sv += p.y(); suu += p.x()*p.x(); suv += p.x()*p.y(); ++n;
        }
        if (n < min_points || n*suu - su*su < 1e-6) return;
        k = (n*suv - su*sv)/(n*suu - su*su);
        b = (sv - k*su)/n;
    }
    if (std::abs(k) > slope || std::abs(b - expected) > cfg.wall_search) return;
    // 只接受沿墙连续分布、且在多个位置同时有高低回波的立面，拒绝地面边线。
    std::vector<Eigen::Vector2d> inliers;
    for (const auto& p : points) {
        if (std::abs(p.y() - k*p.x() - b) < tol) inliers.emplace_back(p.x(), p.z());
    }
    std::sort(inliers.begin(), inliers.end(), [](const auto& a, const auto& c) {return a.x() < c.x();});
    for (std::size_t start = 0, end; start < inliers.size(); start = end) {
        end = start + 1;
        while (end < inliers.size() && inliers[end].x()-inliers[end-1].x() < 0.25) ++end;
        const double lo = inliers[start].x(), hi = inliers[end-1].x();
        if (end-start < min_points || hi-lo < cfg.min_wall_span) continue;
        double z_min = inliers[start].y(), z_max = z_min;
        int vertical = 0;
        for (std::size_t j = start; j < end;) {
            double left = inliers[j].x(), bottom = inliers[j].y(), top = bottom;
            while (j < end && inliers[j].x() < left + 0.20) {
                bottom = std::min(bottom, inliers[j].y());
                top = std::max(top, inliers[j++].y());
            }
            vertical += top-bottom >= 0.06;
            z_min = std::min(z_min, bottom); z_max = std::max(z_max, top);
        }
        if (vertical < 3 || z_max-z_min < 0.10) continue;
        const Eigen::Vector3d n = x_wall ? Eigen::Vector3d(1,-k,0) : Eigen::Vector3d(-k,1,0);
        Rect area(x_wall ? b-cfg.wall_search : lo, x_wall ? lo : b-cfg.wall_search,
                  x_wall ? b+cfg.wall_search : hi, x_wall ? hi : b+cfg.wall_search);
        surfaces.push_back({n.normalized(), b/n.norm(), area, z_min, z_max, level, true});
        ++stats.walls;
        stats.max_wall_shift = std::max(stats.max_wall_shift, std::abs(b-expected));
        stats.max_yaw_deg = std::max(stats.max_yaw_deg, std::abs(std::atan(k)/rad));
    }
}
}  // namespace

FieldGeometry::FieldGeometry(const GeometryConfig& config, Rect bounds, Rect l1)
    : config_(config), bounds_{bounds, l1, Rect(-config.l2_half_size, -config.l2_half_size,
                                              config.l2_half_size, config.l2_half_size)},
      heights_{0, config.l1_z, config.l2_z} {
    const auto& c = config_;
    if (!c.enabled) return;
    if (!(c.l1_z > 0 && c.l1_z < c.l2_z && std::isfinite(c.l2_z) && c.l2_half_size > 0 &&
          interior(l1, 0, 0, c.l2_half_size) && c.floor_search > 0 && c.floor_search < c.l1_z/2 &&
          c.floor_tolerance > 0 && c.floor_tolerance <= c.floor_search && c.wall_search > 0 &&
          c.wall_search < c.l2_half_size && c.wall_tolerance >= 0.005 && c.wall_tolerance <= c.wall_search &&
          c.max_tilt_deg > 0 && c.max_tilt_deg < 45 && c.max_yaw_deg > 0 && c.max_yaw_deg < 45 &&
          c.min_wall_span > 0 && std::isfinite(c.min_wall_span))) {
        throw std::invalid_argument("extraction.geometry 台面尺寸或配准门限无效");
    }
}

GeometryStats FieldGeometry::filter(const CloudT& current, CloudT& vehicles, CloudT* removed) const {
    GeometryStats stats;
    if (removed) { removed->clear(); removed->header = vehicles.header; }
    if (!config_.enabled || vehicles.empty()) return stats;
    std::array<Samples, 3> floor;
    std::array<Samples, 8> walls;
    // 每帧从原始观测重新估计，重锚、回放倒退、切换楼层都不会沿用旧修正。
    for (const auto& p : current) {
        if (!pcl::isFinite(p) || !bounds_[0].contains(p.x,p.y)) continue;
        for (int level = 1; level < 3; ++level) {
            const auto& rect = bounds_[level];
            const double h = heights_[level];
            if (p.z < heights_[level-1]-0.10 || p.z > h+0.05) continue;
            const double margin = config_.wall_search;
            if (!interior(rect,p.x,p.y,-margin)) continue;
            const int base = 4*(level-1);
            if (std::abs(p.x-rect.min_x) < margin) walls[base].emplace_back(p.y,p.x,p.z);
            if (std::abs(p.x-rect.max_x) < margin) walls[base+1].emplace_back(p.y,p.x,p.z);
            if (std::abs(p.y-rect.min_y) < margin) walls[base+2].emplace_back(p.x,p.y,p.z);
            if (std::abs(p.y-rect.max_y) < margin) walls[base+3].emplace_back(p.x,p.y,p.z);
        }
    }
    std::vector<Surface> surfaces;
    for (int i = 0; i < 8; ++i) {
        const auto& rect = bounds_[1+i/4];
        const double edges[] = {rect.min_x, rect.max_x, rect.min_y, rect.max_y};
        fitWall(walls[i], 1+i/4, i%4 < 2, edges[i%4], config_, surfaces, stats);
    }
    // 按实测侧壁修正台面边界。单面墙也能校正法向位置，沿墙方向仍用先验范围。
    // 限于当前可见墙段，避免把一个角的修正传到整张图。
    const auto wall_count = surfaces.size();
    const auto inside = [&](const Point& p, int level, double margin) {
        auto area = bounds_[level];
        for (std::size_t i = 0; i < wall_count; ++i) {
            const auto& wall = surfaces[i];
            if (wall.level != level) continue;
            const auto& n = wall.normal;
            if (n.x() > n.y() && p.y >= wall.area.min_y && p.y <= wall.area.max_y) {
                (wall.intercept < 0 ? area.min_x : area.max_x) = (wall.intercept - n.y()*p.y)/n.x();
            } else if (n.y() > n.x() && p.x >= wall.area.min_x && p.x <= wall.area.max_x) {
                (wall.intercept < 0 ? area.min_y : area.max_y) = (wall.intercept - n.x()*p.x)/n.y();
            }
        }
        return interior(area, p.x, p.y, margin);
    };
    const auto onLevel = [&](const Point& p, int level) {
        return inside(p,level,0.08) && (level == 2 || !inside(p,level+1,-0.08));
    };
    for (const auto& p : current) {
        if (!pcl::isFinite(p)) continue;
        for (int level = 0; level < 3; ++level) {
            if (std::abs(p.z-heights_[level]) < config_.floor_search && onLevel(p,level))
                floor[level].emplace_back(p.x,p.y,p.z);
        }
    }
    for (int i = 0; i < 3; ++i) fitFloor(floor[i], i, heights_[i], config_, surfaces, stats);
    // 只压紧车辆点云，保留点序和强度，后续栅格索引基于过滤后的同一份点云。
    auto last = std::remove_if(vehicles.begin(), vehicles.end(), [&](const Point& p) {
        for (const auto& surface : surfaces) {
            if (!surface.matches(p, config_) || (!surface.wall && !onLevel(p, surface.level))) continue;
            if (removed) removed->push_back(p);
            if (surface.wall) ++stats.wall_points;
            else ++stats.floor_points;
            return true;
        }
        return false;
    });
    vehicles.erase(last, vehicles.end());
    return stats;
}
