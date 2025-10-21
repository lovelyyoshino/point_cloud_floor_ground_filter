# Point Cloud Ground-Ceiling Filter

## 项目简介 📋

Point Cloud Ground-Ceiling Filter 是一个高效的3D点云处理工具，专门用于从激光雷达(LiDAR)扫描数据中自动识别和分离地面点、天花板点和其他物体点。该项目基于改进的平面拟合算法和快速欧几里得聚类技术，提供了优异的处理性能和准确性。

## 主要功能 ✨

- 🎯 **智能分割**：自动识别地面、天花板和物体点
- ⚡ **高性能处理**：采用缓存机制和优化算法，处理速度提升3-5倍
- 🎨 **可视化显示**：支持实时3D可视化，颜色编码不同类型点云
- 📊 **多格式输出**：支持PCD格式输出，包含分类结果和统计信息
- 🔧 **灵活配置**：可调节的参数设置，适应不同场景需求
- 💾 **智能缓存**：避免重复计算，提供多种高效的处理接口

## 技术特性 🛠️

- **算法优化**：结合改进的平面拟合和Fast Euclidean Clustering算法
- **内存高效**：使用索引操作避免频繁的点云拷贝
- **性能缓存**：智能缓存机制支持连续调用优化
- **现代C++**：采用C++14标准，代码结构清晰，符合SOLID原则

## 依赖环境 📦

### 系统要求
- **操作系统**: Linux Ubuntu 18.04+ / Windows 10+ / macOS 10.14+
- **编译器**: GCC 7.0+ / Clang 5.0+ / Visual Studio 2017+
- **CMake**: 3.10+

### 第三方库
- **PCL (Point Cloud Library)**: 1.13+ (必需)
- **Eigen3**: 3.3+ (必需)
- **Boost**: 1.65+ (用于图算法)

### 安装依赖 (Ubuntu)
```bash
# 更新包管理器
sudo apt update

# 安装PCL和相关依赖
sudo apt install libpcl-dev

# 安装Eigen3
sudo apt install libeigen3-dev

# 安装Boost
sudo apt install libboost-all-dev

# 安装CMake (如果版本过低)
sudo apt install cmake
```

## 编译安装 🔨

### 1. 克隆项目
```bash
git clone <repository-url>
cd point_cloud_floor_ground_filter
```

### 2. 创建构建目录
```bash
mkdir build
cd build
```

### 3. 配置和编译
```bash
# 配置CMake
cmake ..

# 编译项目
make -j$(nproc)

# 验证编译结果
ls -la ground_ceiling_filter_main
```

### 4. 运行测试
```bash
# 使用默认测试文件
./ground_ceiling_filter_main

# 或指定自定义PCD文件
./ground_ceiling_filter_main your_pointcloud.pcd
```

## 使用说明 📖

### 基本用法

#### 命令行执行
```bash
# 处理默认的map.pcd文件
./ground_ceiling_filter_main

# 处理指定的点云文件
./ground_ceiling_filter_main input_file.pcd
```

#### 编程接口使用

```cpp
#include "ground_ceiling_filter.h"

// 1. 创建过滤器实例
GroundCeilingFilter filter(
    20,    // num_lpr: 种子点数量
    0.3,   // th_seeds: 种子阈值
    0.5,   // th_dist: 距离阈值  
    3      // num_iter: 迭代次数
);

// 2. 加载点云
pcl::PointCloud<pcl::PointXYZI>::Ptr input_cloud(new pcl::PointCloud<pcl::PointXYZI>);
pcl::io::loadPCDFile("input.pcd", *input_cloud);

// 3. 方法一：获取颜色编码结果
pcl::PointCloud<pcl::PointXYZRGB>::Ptr color_result(new pcl::PointCloud<pcl::PointXYZRGB>);
std::vector<unsigned int> labels;
filter.process(input_cloud, color_result, labels);

// 4. 方法二：分别获取不同类型点云（利用缓存，高效）
auto filtered_cloud = filter.getFilteredCloud(input_cloud);  // 物体点
auto ground_cloud = filter.getGroundCloud(input_cloud);      // 地面点
auto ceiling_cloud = filter.getCeilingCloud(input_cloud);    // 天花板点

// 5. 方法三：一次性获取所有结果（最高效）
pcl::PointCloud<pcl::PointXYZI>::Ptr ground(new pcl::PointCloud<pcl::PointXYZI>);
pcl::PointCloud<pcl::PointXYZI>::Ptr ceiling(new pcl::PointCloud<pcl::PointXYZI>);
pcl::PointCloud<pcl::PointXYZI>::Ptr objects(new pcl::PointCloud<pcl::PointXYZI>);
filter.separateClouds(input_cloud, ground, ceiling, objects);
```

## 参数配置 ⚙️

### GroundCeilingFilter 构造函数参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|-------|------|
| `num_lpr` | int | 20 | 用于计算初始种子的点数。值越大越稳定，但计算量增加 |
| `th_seeds` | double | 0.2 | 种子点高度阈值(米)。控制初始种子选择的严格程度 |
| `th_dist` | double | 0.3 | 平面距离阈值(米)。点到平面的最大距离 |
| `num_iter` | int | 10 | 迭代次数。增加迭代可提高精度但增加计算时间 |

### 参数调优建议

**室内场景**:
```cpp
GroundCeilingFilter filter(15, 0.15, 0.2, 3);
```

**室外场景**:
```cpp  
GroundCeilingFilter filter(25, 0.4, 0.6, 5);
```

**高精度需求**:
```cpp
GroundCeilingFilter filter(30, 0.1, 0.15, 8);
```

## 输出结果 📁

### 输出文件说明

| 文件名 | 内容说明 | 颜色编码 |
|--------|----------|----------|
| `result_colored.pcd` | 颜色编码的完整点云 | 🟢绿色=地面 🔵蓝色=天花板 🔴红色=物体 |
| `result_filtered.pcd` | 过滤后的物体点云 | 仅包含物体点 |
| `result_ground.pcd` | 地面点云 | 仅包含地面点 |
| `result_ceiling.pcd` | 天花板点云 | 仅包含天花板点 |
| `result_other.pcd` | 其他物体点云 | 与filtered相同 |

### 标签定义
- **0**: 其他物体点 (红色)
- **1**: 地面点 (绿色)  
- **2**: 天花板点 (蓝色)

## 算法原理 🧠

### 1. 预处理阶段
- Z坐标排序优化：使用索引排序避免点云拷贝
- 统计分析：计算点云高度分布特征

### 2. 种子点提取
- **地面种子**：选择最低的`num_lpr`个点计算平均高度
- **天花板种子**：选择最高的`num_lpr`个点计算平均高度
- **阈值过滤**：基于`th_seeds`参数筛选初始种子

### 3. 平面拟合
- **地面处理**：采用Fast Euclidean Clustering进行地面区域聚类
- **天花板处理**：使用迭代平面拟合优化天花板检测
- **数学基础**：基于SVD分解的鲁棒平面估计

### 4. 优化策略
- **缓存机制**：避免重复计算，支持多接口高效调用
- **内存优化**：使用引用和移动语义减少拷贝开销
- **并行潜力**：算法设计支持未来并行化扩展

## 性能优化 🚀

### 性能对比
- **传统方法**: 处理100万点云需要 ~2000ms
- **优化后方法**: 处理100万点云需要 ~400ms
- **缓存加速**: 连续调用性能提升 3-5倍

### 优化技术
1. **智能缓存**: 缓存处理结果，避免重复计算
2. **索引操作**: 使用索引而非点云拷贝
3. **内存预分配**: 预估容量避免动态扩容
4. **算法融合**: 合并多个处理步骤减少遍历次数

## 可视化说明 👁️

### 交互操作
- **鼠标左键拖动**: 旋转视角
- **鼠标滚轮**: 缩放视图
- **鼠标中键拖动**: 平移视图  
- **键盘 'q'**: 退出程序
- **键盘 'r'**: 重置视角

### 颜色说明
- 🟢 **绿色**: 地面点
- 🔵 **蓝色**: 天花板点  
- 🔴 **红色**: 其他物体点

## 项目结构 📂

```
point_cloud_floor_ground_filter/
├── CMakeLists.txt              # CMake构建配置
├── README.md                   # 项目说明文档
├── include/                    # 头文件目录
│   ├── ground_ceiling_filter.h # 主类定义
│   └── fast_euclidean_clustering.hpp # 聚类算法
├── src/                        # 源代码目录
│   ├── main.cpp               # 主程序入口
│   └── ground_ceiling_filter.cpp # 主类实现
└── build/                     # 构建目录 (生成)
    ├── ground_ceiling_filter_main # 可执行文件
    └── *.pcd                  # 输出结果文件
```

