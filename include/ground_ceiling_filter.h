#ifndef GROUND_CEILING_FILTER_H
#define GROUND_CEILING_FILTER_H

#include <vector>
#include <memory>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Dense>

// 定义点类型
struct PointXYZIR {
    float x, y, z, intensity;
    uint16_t ring;
};

using VPoint = PointXYZIR;
using PointCloud = pcl::PointCloud<VPoint>;

// 计算点的ring编号（内联优化）
inline int calculate_ring(const PointXYZIR& point, float v_fov_min, float v_fov_max, int num_rings) {
    float distance_sq = point.x * point.x + point.y * point.y + point.z * point.z;
    if (distance_sq < 0.000001f) return 0;
    
    float theta = std::asin(point.z / std::sqrt(distance_sq));
    float theta_deg = theta * 57.29577951308232f;  // 180.0/M_PI 预计算
    
    int ring = static_cast<int>(((theta_deg - v_fov_min) / (v_fov_max - v_fov_min)) * num_rings);
    return (ring < 0) ? 0 : ((ring > num_rings - 1) ? num_rings - 1 : ring);
}

// 地面和天花板过滤类
class GroundCeilingFilter {
public:
    GroundCeilingFilter(int num_lpr = 20, 
                       double th_seeds = 0.2, 
                       double th_dist = 0.3, 
                       int num_iter = 10);

    // 处理点云，同时检测地面和天花板
    // labels: 0=其他点, 1=地面点, 2=天花板点
    void process(const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, 
                 pcl::PointCloud<pcl::PointXYZRGB>::Ptr& pcl_pc_out, 
                 std::vector<unsigned int>& labels);

    // 获取过滤后的点云（去除地面和天花板）
    pcl::PointCloud<pcl::PointXYZI>::Ptr getFilteredCloud(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache = true);

    // 获取地面点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr getGroundCloud(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache = true);

    // 获取天花板点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr getCeilingCloud(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache = true);

    // 分离点云：返回地面、天花板、其他点云（一次处理返回所有结果，最高效）
    void separateClouds(const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in,
                       pcl::PointCloud<pcl::PointXYZI>::Ptr& ground_cloud,
                       pcl::PointCloud<pcl::PointXYZI>::Ptr& ceiling_cloud,
                       pcl::PointCloud<pcl::PointXYZI>::Ptr& other_cloud);

    // 清除缓存
    void clearCache();

private:
    // 核心处理函数（内部使用，不生成颜色点云）
    void process_internal_(const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in);
    
    // 提取初始种子点（合并地面和天花板种子提取）
    void extract_seeds_(const std::vector<float>& sorted_z, 
                       std::vector<size_t>& ground_seed_indices,
                       std::vector<size_t>& ceiling_seed_indices);
    
    // 估计平面方程（优化版）
    void estimate_plane_(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                        const std::vector<size_t>& indices,
                        Eigen::Vector3f& normal, float& d);

    int num_lpr_;        // 用于计算初始种子的点数
    double th_seeds_;    // 种子点高度阈值
    double th_dist_;     // 平面距离阈值
    int num_iter_;       // 迭代次数
    
    // 缓存机制（避免重复计算）
    pcl::PointCloud<pcl::PointXYZI>::Ptr cached_input_;
    std::vector<unsigned int> cached_labels_;
    bool cache_valid_;
};

#endif // GROUND_CEILING_FILTER_H

