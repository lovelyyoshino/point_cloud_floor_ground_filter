#include "ground_ceiling_filter.h"
#include <iostream>
#include <chrono>
#include <sstream>
#include <limits>
#include <pcl/io/pcd_io.h>
#include <pcl/visualization/pcl_visualizer.h>

int main(int argc, char** argv) {
    std::cout << "========================================" << std::endl;
    std::cout << "地面和天花板过滤程序（优化版）" << std::endl;
    std::cout << "========================================" << std::endl << std::endl;

    // 确定要加载的文件
    std::string filename = "map.pcd";
    if (argc > 1) {
        filename = argv[1];
    }
    
    // 加载点云文件
    pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    std::cout << "正在加载点云文件: " << filename << std::endl;
    
    if (pcl::io::loadPCDFile<pcl::PointXYZI>(filename, *input_cloud) == -1) {
        std::cerr << "❌ 错误：无法加载文件 " << filename << std::endl;
        std::cerr << "请确保文件存在！" << std::endl;
        return -1;
    }
    
    std::cout << "✓ 成功加载点云，点数: " << input_cloud->points.size() << std::endl;
    
    // 显示点云统计信息
    float min_z = std::numeric_limits<float>::max();
    float max_z = std::numeric_limits<float>::lowest();
    for (const auto& pt : input_cloud->points) {
        min_z = std::min(min_z, pt.z);
        max_z = std::max(max_z, pt.z);
    }
    std::cout << "点云高度范围: [" << min_z << ", " << max_z << "] 米" << std::endl;
    std::cout << "点云高度差: " << (max_z - min_z) << " 米" << std::endl << std::endl;

    // 创建过滤器
    std::cout << "初始化过滤器..." << std::endl;
    GroundCeilingFilter filter(
        20,    // num_lpr: 用于初始种子的点数
        0.3,   // th_seeds: 种子点高度阈值
        0.5,   // th_dist: 平面距离阈值
        3      // num_iter: 迭代次数
    );
    std::cout << "✓ 过滤器初始化完成\n" << std::endl;

    // ==================== 性能测试：展示优化效果 ====================
    std::cout << "==================== 性能测试 ====================" << std::endl;
    
    // 测试1：首次处理（包含计算）
    auto start = std::chrono::high_resolution_clock::now();
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr color_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    std::vector<unsigned int> labels;
    filter.process(input_cloud, color_cloud, labels);
    auto end = std::chrono::high_resolution_clock::now();
    auto duration_first = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    std::cout << "⏱️  首次处理耗时: " << duration_first << " ms" << std::endl;
    
    // 测试2：利用缓存连续调用（展示优化效果）
    std::cout << "\n测试缓存优化效果（连续调用3个函数）..." << std::endl;
    start = std::chrono::high_resolution_clock::now();
    
    auto filtered_cloud = filter.getFilteredCloud(input_cloud);
    auto ground_cloud = filter.getGroundCloud(input_cloud);
    auto ceiling_cloud = filter.getCeilingCloud(input_cloud);
    
    end = std::chrono::high_resolution_clock::now();
    auto duration_cached = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    std::cout << "⏱️  使用缓存连续3次调用耗时: " << duration_cached << " ms" << std::endl;
    std::cout << "🚀 性能提升: " << (duration_first * 3.0 / duration_cached) << "x 倍" << std::endl;
    
    // 测试3：最高效方法 - separateClouds
    filter.clearCache();  // 清除缓存以公平测试
    std::cout << "\n测试最高效方法 separateClouds()..." << std::endl;
    start = std::chrono::high_resolution_clock::now();
    
    pcl::PointCloud<pcl::PointXYZI>::Ptr ground_sep(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr ceiling_sep(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZI>::Ptr other_sep(new pcl::PointCloud<pcl::PointXYZI>);
    filter.separateClouds(input_cloud, ground_sep, ceiling_sep, other_sep);
    
    end = std::chrono::high_resolution_clock::now();
    auto duration_separate = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
    std::cout << "⏱️  separateClouds 耗时: " << duration_separate << " ms" << std::endl;
    
    // ==================== 保存结果 ====================
    std::cout << "\n==================== 保存结果 ====================" << std::endl;
    
    pcl::io::savePCDFileBinary("result_colored.pcd", *color_cloud);
    std::cout << "✓ 颜色化点云: result_colored.pcd" << std::endl;
    
    pcl::io::savePCDFileBinary("result_filtered.pcd", *filtered_cloud);
    std::cout << "✓ 过滤后点云: result_filtered.pcd (" << filtered_cloud->points.size() << " 点)" << std::endl;
    
    pcl::io::savePCDFileBinary("result_ground.pcd", *ground_sep);
    std::cout << "✓ 地面点云: result_ground.pcd (" << ground_sep->points.size() << " 点)" << std::endl;
    
    pcl::io::savePCDFileBinary("result_ceiling.pcd", *ceiling_sep);
    std::cout << "✓ 天花板点云: result_ceiling.pcd (" << ceiling_sep->points.size() << " 点)" << std::endl;
    
    pcl::io::savePCDFileBinary("result_other.pcd", *other_sep);
    std::cout << "✓ 其他物体点云: result_other.pcd (" << other_sep->points.size() << " 点)" << std::endl;
    
    // 显示统计信息
    std::cout << "\n==================== 统计信息 ====================" << std::endl;
    std::cout << "总点数: " << input_cloud->points.size() << std::endl;
    std::cout << "地面点: " << ground_sep->points.size() 
              << " (" << (100.0 * ground_sep->points.size() / input_cloud->points.size()) << "%)" << std::endl;
    std::cout << "天花板点: " << ceiling_sep->points.size() 
              << " (" << (100.0 * ceiling_sep->points.size() / input_cloud->points.size()) << "%)" << std::endl;
    std::cout << "其他点: " << other_sep->points.size() 
              << " (" << (100.0 * other_sep->points.size() / input_cloud->points.size()) << "%)" << std::endl;

    // 可视化
    std::cout << "\n==================== 可视化 ====================" << std::endl;
    std::cout << "启动可视化窗口..." << std::endl;
    std::cout << "\n📊 颜色标记说明：" << std::endl;
    std::cout << "  🟢 绿色 = 地面点" << std::endl;
    std::cout << "  🔵 蓝色 = 天花板点" << std::endl;
    std::cout << "  🔴 红色 = 其他物体点" << std::endl;
    std::cout << "\n💡 操作提示：" << std::endl;
    std::cout << "  - 鼠标左键拖动：旋转视角" << std::endl;
    std::cout << "  - 鼠标滚轮：缩放" << std::endl;
    std::cout << "  - 鼠标中键拖动：平移" << std::endl;
    std::cout << "  - 按 'q' 键：退出可视化" << std::endl;
    std::cout << "  - 按 'r' 键：重置视角" << std::endl << std::endl;
    
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("地面和天花板过滤结果 - 优化版"));
    viewer->setBackgroundColor(0.05, 0.05, 0.05);
    viewer->addPointCloud<pcl::PointXYZRGB>(color_cloud, "result_cloud");
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "result_cloud");
    viewer->addCoordinateSystem(1.0);
    viewer->initCameraParameters();
    
    // 添加文本显示
    std::stringstream ss;
    ss << "Total: " << input_cloud->points.size() << " points\n";
    ss << "Ground: " << ground_sep->points.size() << " points\n";
    ss << "Ceiling: " << ceiling_sep->points.size() << " points\n";
    ss << "Other: " << other_sep->points.size() << " points";
    viewer->addText(ss.str(), 10, 10, 12, 1.0, 1.0, 1.0, "stats_text");
    
    std::cout << "⏳ 可视化窗口已打开..." << std::endl;
    
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100);
    }

    std::cout << "\n✅ 程序执行完成！" << std::endl;
    std::cout << "结果文件已保存在当前目录。" << std::endl;
    return 0;
}

