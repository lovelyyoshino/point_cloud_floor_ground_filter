cmake_minimum_required(VERSION 3.10)
project(ground_ceiling_filter)

# 设置C++标准
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找PCL库
find_package(PCL 1.13 REQUIRED)

# 查找Eigen3库
find_package(Eigen3 REQUIRED)

# 包含目录
include_directories(
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${PROJECT_SOURCE_DIR}/include
)

# 链接目录
link_directories(${PCL_LIBRARY_DIRS})

# 添加定义
add_definitions(${PCL_DEFINITIONS})

# 创建库
add_library(ground_ceiling_filter_lib
    src/ground_ceiling_filter.cpp
)

# 链接库
target_link_libraries(ground_ceiling_filter_lib
    ${PCL_LIBRARIES}
)

# 创建可执行文件
add_executable(ground_ceiling_filter_main
    src/main.cpp
)

# 链接可执行文件
target_link_libraries(ground_ceiling_filter_main
    ground_ceiling_filter_lib
    ${PCL_LIBRARIES}
)

# # 设置输出目录
# set_target_properties(ground_ceiling_filter_main PROPERTIES
#     RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/bin
# )

# 打印信息
message(STATUS "PCL version: ${PCL_VERSION}")
message(STATUS "PCL include dirs: ${PCL_INCLUDE_DIRS}")
message(STATUS "PCL libraries: ${PCL_LIBRARIES}")
