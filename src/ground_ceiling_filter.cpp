#include "ground_ceiling_filter.h"
#include "fast_euclidean_clustering.hpp"
#include <iostream>
#include <algorithm>
#include <numeric>
#include <pcl/common/centroid.h>
#include <pcl/common/io.h>  // for copyPointCloud
#include <cmath>

// 构造函数
GroundCeilingFilter::GroundCeilingFilter(int num_lpr, double th_seeds, double th_dist, int num_iter)
    : num_lpr_(num_lpr), 
      th_seeds_(th_seeds), 
      th_dist_(th_dist), 
      num_iter_(num_iter),
      cache_valid_(false) {}

// 清除缓存
void GroundCeilingFilter::clearCache() {
    cache_valid_ = false;
    cached_labels_.clear();
    if (cached_input_) {
        cached_input_->clear();
    }
}

// 提取初始种子点（合并地面和天花板种子提取，一次遍历完成）
void GroundCeilingFilter::extract_seeds_(
    const std::vector<float>& sorted_z, 
    std::vector<size_t>& ground_seed_indices,
    std::vector<size_t>& ceiling_seed_indices) 
{
    const size_t n = sorted_z.size();
    if (n == 0) return;
    
    const size_t count = std::min(static_cast<size_t>(num_lpr_), n);
    
    // 计算地面种子高度（最低的num_lpr_个点的平均高度）
    double ground_sum = 0.0;
    for (size_t i = 0; i < count; ++i) {
        ground_sum += sorted_z[i];
    }
    const double ground_height = ground_sum / count;
    const double ground_threshold = ground_height + th_seeds_;
    
    // 计算天花板种子高度（最高的num_lpr_个点的平均高度）
    double ceiling_sum = 0.0;
    for (size_t i = n - count; i < n; ++i) {
        ceiling_sum += sorted_z[i];
    }
    const double ceiling_height = ceiling_sum / count;
    const double ceiling_threshold = ceiling_height - th_seeds_;
    
    // 预分配空间
    ground_seed_indices.reserve(count * 2);
    ceiling_seed_indices.reserve(count * 2);
    
    // 一次遍历提取地面和天花板种子
    for (size_t i = 0; i < n; ++i) {
        const float z = sorted_z[i];
        if (z < ground_threshold) {
            ground_seed_indices.push_back(i);
        } else if (z > ceiling_threshold) {
            ceiling_seed_indices.push_back(i);
        }
    }
}

// 估计平面方程（优化版，使用索引避免拷贝点云）
void GroundCeilingFilter::estimate_plane_(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
    const std::vector<size_t>& indices,
    Eigen::Vector3f& normal, 
    float& d) 
{
    const size_t n = indices.size();
    if (n < 3) {
        normal = Eigen::Vector3f(0, 0, 1);
        d = 0;
        return;
    }

    // 计算质心
    Eigen::Vector3f centroid(0, 0, 0);
    for (size_t idx : indices) {
        const auto& pt = cloud->points[idx];
        centroid.x() += pt.x;
        centroid.y() += pt.y;
        centroid.z() += pt.z;
    }
    centroid /= static_cast<float>(n);
    
    // 计算协方差矩阵
    Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
    for (size_t idx : indices) {
        const auto& pt = cloud->points[idx];
        Eigen::Vector3f p(pt.x, pt.y, pt.z);
        Eigen::Vector3f diff = p - centroid;
        covariance += diff * diff.transpose();
    }
    covariance /= static_cast<float>(n);
    
    // SVD分解获取法向量
    Eigen::JacobiSVD<Eigen::Matrix3f> svd(covariance, Eigen::ComputeFullU);
    normal = svd.matrixU().col(2);
    d = -(normal.dot(centroid));
}

// 核心内部处理函数（不生成颜色点云，只计算标签）
void GroundCeilingFilter::process_internal_(const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in) {
    const size_t n = pcl_pc_in->points.size();
    if (n == 0) {
        cached_labels_.clear();
        return;
    }
    
    std::cout << "开始处理点云，总点数: " << n << std::endl;
    
    // 初始化标签和排序索引
    cached_labels_.assign(n, 0);
    std::vector<size_t> sorted_indices(n);
    std::iota(sorted_indices.begin(), sorted_indices.end(), 0);
    
    // 按Z坐标排序（只排序索引，不拷贝点云）
    std::sort(sorted_indices.begin(), sorted_indices.end(), 
        [&pcl_pc_in](size_t a, size_t b) {
            return pcl_pc_in->points[a].z < pcl_pc_in->points[b].z;
        });
    
    // 提取排序后的Z值（用于种子提取）
    std::vector<float> sorted_z(n);
    for (size_t i = 0; i < n; ++i) {
        sorted_z[i] = pcl_pc_in->points[sorted_indices[i]].z;
    }
    
    // 提取地面和天花板种子（一次完成）
    std::vector<size_t> ground_indices, ceiling_indices;
    extract_seeds_(sorted_z, ground_indices, ceiling_indices);
    
    std::cout << "地面种子点数: " << ground_indices.size() << std::endl;
    std::cout << "天花板种子点数: " << ceiling_indices.size() << std::endl;

    // ============ 处理地面 (使用 FastEuclideanClustering) ============
    std::vector<size_t> final_ground_indices;
    if (!ground_indices.empty()) {
        // 创建地面种子点云用于聚类
        pcl::PointCloud<pcl::PointXYZI>::Ptr ground_seed_cloud(new pcl::PointCloud<pcl::PointXYZI>);
        std::vector<size_t> ground_seed_mapping;  // 种子索引映射到原始索引
        
        ground_seed_cloud->points.reserve(ground_indices.size());
        ground_seed_mapping.reserve(ground_indices.size());
        
        for (size_t idx : ground_indices) {
            size_t original_idx = sorted_indices[idx];
            ground_seed_cloud->points.push_back(pcl_pc_in->points[original_idx]);
            ground_seed_mapping.push_back(original_idx);
        }
        ground_seed_cloud->width = ground_seed_cloud->points.size();
        ground_seed_cloud->height = 1;
        ground_seed_cloud->is_dense = true;

        // 使用 FastEuclideanClustering 进行地面聚类
        FastEuclideanClustering<pcl::PointXYZI> ground_fec;
        ground_fec.setInputCloud(ground_seed_cloud);
        ground_fec.setClusterTolerance(th_dist_ * 3.0);  // 使用较大的容差进行聚类
        ground_fec.setMinClusterSize(std::max(5, static_cast<int>(ground_indices.size() * 0.05)));
        ground_fec.setMaxClusterSize(ground_indices.size());
        ground_fec.setQuality(0.8);  // 设置聚类质量
        
        std::vector<pcl::PointIndices> ground_clusters;
        ground_fec.segment(ground_clusters);
        
        // 找到最大的地面聚类
        size_t max_cluster_size = 0;
        int best_ground_cluster = -1;
        for (size_t i = 0; i < ground_clusters.size(); ++i) {
            if (ground_clusters[i].indices.size() > max_cluster_size) {
                max_cluster_size = ground_clusters[i].indices.size();
                best_ground_cluster = static_cast<int>(i);
            }
        }
        
        if (best_ground_cluster >= 0) {
            // 将最大聚类的索引转换回原始点云索引并标记
            for (int cluster_idx : ground_clusters[best_ground_cluster].indices) {
                if (cluster_idx < ground_seed_mapping.size()) {
                    size_t original_idx = ground_seed_mapping[cluster_idx];
                    final_ground_indices.push_back(original_idx);
                    cached_labels_[original_idx] = 1;  // 标记为地面点
                }
            }
        }
        
        std::cout << "地面聚类数: " << ground_clusters.size() << std::endl;
    }
    std::cout << "地面点数: " << final_ground_indices.size() << std::endl;

    // ============ 处理天花板 ============
    std::vector<size_t> ceiling_cloud_indices = ceiling_indices;
    Eigen::Vector3f ceiling_normal;
    float ceiling_d;

    for (int iter = 0; iter < num_iter_; ++iter) {
        // 估计天花板平面
        estimate_plane_(pcl_pc_in, ceiling_cloud_indices, ceiling_normal, ceiling_d);
        
        // 更新天花板点（跳过已标记为地面的点）
        ceiling_cloud_indices.clear();
        ceiling_cloud_indices.reserve(n / 4);  // 预估容量
        
        const float th_dist_sq = th_dist_;
        for (size_t i = 0; i < n; ++i) {
            if (cached_labels_[i] == 1) continue;  // 跳过地面点
            
            const auto& pt = pcl_pc_in->points[i];
            const Eigen::Vector3f point(pt.x, pt.y, pt.z);
            const float dist = std::abs(ceiling_normal.dot(point) + ceiling_d);
            
            if (dist < th_dist_sq) {
                ceiling_cloud_indices.push_back(i);
                cached_labels_[i] = 2;  // 天花板点
            }
        }
    }
    std::cout << "天花板点数: " << ceiling_cloud_indices.size() << std::endl;
    
    // 统计结果
    size_t ground_count = 0, ceiling_count = 0, other_count = 0;
    for (unsigned int label : cached_labels_) {
        if (label == 1) ground_count++;
        else if (label == 2) ceiling_count++;
        else other_count++;
    }
    
    std::cout << "处理完成！" << std::endl;
    std::cout << "  地面点: " << ground_count << " (" 
              << (100.0 * ground_count / n) << "%)" << std::endl;
    std::cout << "  天花板点: " << ceiling_count << " (" 
              << (100.0 * ceiling_count / n) << "%)" << std::endl;
    std::cout << "  其他点: " << other_count << " (" 
              << (100.0 * other_count / n) << "%)" << std::endl;
}

// 主处理函数（生成颜色点云）
void GroundCeilingFilter::process(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, 
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr& pcl_pc_out, 
    std::vector<unsigned int>& labels) 
{
    // 检查缓存
    bool need_process = true;
    if (cache_valid_ && cached_input_ && 
        cached_input_->points.size() == pcl_pc_in->points.size()) {
        // 简单检查：比较第一个和最后一个点
        if (cached_input_->points.size() > 0) {
            const auto& p1 = cached_input_->points[0];
            const auto& p2 = pcl_pc_in->points[0];
            if (p1.x == p2.x && p1.y == p2.y && p1.z == p2.z) {
                need_process = false;
                std::cout << "使用缓存结果..." << std::endl;
            }
        }
    }
    
    if (need_process) {
        // 保存输入点云用于缓存
        if (!cached_input_) {
            cached_input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
                new pcl::PointCloud<pcl::PointXYZI>);
        }
        pcl::copyPointCloud(*pcl_pc_in, *cached_input_);
        
        // 处理点云
        process_internal_(pcl_pc_in);
        cache_valid_ = true;
    }
    
    // 复制标签
    labels = cached_labels_;
    
    // 生成颜色点云（一次循环完成）
    const size_t n = pcl_pc_in->points.size();
    pcl_pc_out->clear();
    pcl_pc_out->points.resize(n);
    
    for (size_t i = 0; i < n; ++i) {
        const auto& pt = pcl_pc_in->points[i];
        auto& color_pt = pcl_pc_out->points[i];

        color_pt.x = pt.x;
        color_pt.y = pt.y;
        color_pt.z = pt.z;

        const unsigned int label = labels[i];
        if (label == 1) {
            // 地面点：绿色
            color_pt.r = 0;
            color_pt.g = 255;
            color_pt.b = 0;
        } else if (label == 2) {
            // 天花板点：蓝色
            color_pt.r = 0;
            color_pt.g = 0;
            color_pt.b = 255;
        } else {
            // 其他点：红色
            color_pt.r = 255;
            color_pt.g = 0;
            color_pt.b = 0;
        }
    }

    pcl_pc_out->width = n;
    pcl_pc_out->height = 1;
    pcl_pc_out->is_dense = true;
}

// 获取过滤后的点云（去除地面和天花板）- 使用缓存优化
pcl::PointCloud<pcl::PointXYZI>::Ptr GroundCeilingFilter::getFilteredCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache)
{
    if (use_cache && cache_valid_ && cached_input_ && 
        cached_input_->points.size() == pcl_pc_in->points.size()) {
        std::cout << "使用缓存快速提取过滤后点云..." << std::endl;
    } else {
        if (!cached_input_) {
            cached_input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
                new pcl::PointCloud<pcl::PointXYZI>);
        }
        pcl::copyPointCloud(*pcl_pc_in, *cached_input_);
        process_internal_(pcl_pc_in);
        cache_valid_ = true;
    }
    
    // 统计非地面非天花板点数
    size_t filtered_count = 0;
    for (unsigned int label : cached_labels_) {
        if (label == 0) filtered_count++;
    }
    
    // 创建过滤后的点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    filtered_cloud->points.reserve(filtered_count);
    
    for (size_t i = 0; i < pcl_pc_in->points.size(); ++i) {
        if (cached_labels_[i] == 0) {
            filtered_cloud->points.push_back(pcl_pc_in->points[i]);
        }
    }
    
    filtered_cloud->width = filtered_cloud->points.size();
    filtered_cloud->height = 1;
    filtered_cloud->is_dense = true;
    
    return filtered_cloud;
}

// 获取地面点云 - 使用缓存优化
pcl::PointCloud<pcl::PointXYZI>::Ptr GroundCeilingFilter::getGroundCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache)
{
    if (use_cache && cache_valid_ && cached_input_ && 
        cached_input_->points.size() == pcl_pc_in->points.size()) {
        std::cout << "使用缓存快速提取地面点云..." << std::endl;
    } else {
        if (!cached_input_) {
            cached_input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
                new pcl::PointCloud<pcl::PointXYZI>);
        }
        pcl::copyPointCloud(*pcl_pc_in, *cached_input_);
        process_internal_(pcl_pc_in);
        cache_valid_ = true;
    }
    
    // 统计地面点数
    size_t ground_count = 0;
    for (unsigned int label : cached_labels_) {
        if (label == 1) ground_count++;
    }
    
    // 创建地面点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr ground_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    ground_cloud->points.reserve(ground_count);
    
    for (size_t i = 0; i < pcl_pc_in->points.size(); ++i) {
        if (cached_labels_[i] == 1) {
            ground_cloud->points.push_back(pcl_pc_in->points[i]);
        }
    }
    
    ground_cloud->width = ground_cloud->points.size();
    ground_cloud->height = 1;
    ground_cloud->is_dense = true;
    
    return ground_cloud;
}

// 获取天花板点云 - 使用缓存优化
pcl::PointCloud<pcl::PointXYZI>::Ptr GroundCeilingFilter::getCeilingCloud(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in, bool use_cache)
{
    if (use_cache && cache_valid_ && cached_input_ && 
        cached_input_->points.size() == pcl_pc_in->points.size()) {
        std::cout << "使用缓存快速提取天花板点云..." << std::endl;
        } else {
        if (!cached_input_) {
            cached_input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
                new pcl::PointCloud<pcl::PointXYZI>);
        }
        pcl::copyPointCloud(*pcl_pc_in, *cached_input_);
        process_internal_(pcl_pc_in);
        cache_valid_ = true;
    }
    
    // 统计天花板点数
    size_t ceiling_count = 0;
    for (unsigned int label : cached_labels_) {
        if (label == 2) ceiling_count++;
    }
    
    // 创建天花板点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr ceiling_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    ceiling_cloud->points.reserve(ceiling_count);
    
    for (size_t i = 0; i < pcl_pc_in->points.size(); ++i) {
        if (cached_labels_[i] == 2) {
            ceiling_cloud->points.push_back(pcl_pc_in->points[i]);
        }
    }
    
    ceiling_cloud->width = ceiling_cloud->points.size();
    ceiling_cloud->height = 1;
    ceiling_cloud->is_dense = true;
    
    return ceiling_cloud;
}

// 分离点云：一次处理返回所有结果（最高效的方法）
void GroundCeilingFilter::separateClouds(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& pcl_pc_in,
    pcl::PointCloud<pcl::PointXYZI>::Ptr& ground_cloud,
    pcl::PointCloud<pcl::PointXYZI>::Ptr& ceiling_cloud,
    pcl::PointCloud<pcl::PointXYZI>::Ptr& other_cloud)
{
    // 处理点云（如果需要）
    if (!cache_valid_ || !cached_input_ || 
        cached_input_->points.size() != pcl_pc_in->points.size()) {
        if (!cached_input_) {
            cached_input_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
                new pcl::PointCloud<pcl::PointXYZI>);
        }
        pcl::copyPointCloud(*pcl_pc_in, *cached_input_);
        process_internal_(pcl_pc_in);
        cache_valid_ = true;
    } else {
        std::cout << "使用缓存快速分离点云..." << std::endl;
    }
    
    // 统计各类点数
    size_t ground_count = 0, ceiling_count = 0, other_count = 0;
    for (unsigned int label : cached_labels_) {
        if (label == 1) ground_count++;
        else if (label == 2) ceiling_count++;
        else other_count++;
    }
    
    // 初始化输出点云并预分配空间
    ground_cloud->clear();
    ceiling_cloud->clear();
    other_cloud->clear();
    
    ground_cloud->points.reserve(ground_count);
    ceiling_cloud->points.reserve(ceiling_count);
    other_cloud->points.reserve(other_count);
    
    // 一次遍历完成分离
    for (size_t i = 0; i < pcl_pc_in->points.size(); ++i) {
        const unsigned int label = cached_labels_[i];
        if (label == 1) {
            ground_cloud->points.push_back(pcl_pc_in->points[i]);
        } else if (label == 2) {
            ceiling_cloud->points.push_back(pcl_pc_in->points[i]);
        } else {
            other_cloud->points.push_back(pcl_pc_in->points[i]);
        }
    }
    
    // 设置点云属性
    ground_cloud->width = ground_cloud->points.size();
    ground_cloud->height = 1;
    ground_cloud->is_dense = true;
    
    ceiling_cloud->width = ceiling_cloud->points.size();
    ceiling_cloud->height = 1;
    ceiling_cloud->is_dense = true;
    
    other_cloud->width = other_cloud->points.size();
    other_cloud->height = 1;
    other_cloud->is_dense = true;
}
