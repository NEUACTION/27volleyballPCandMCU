# Author: 澜汐善溟渊(Hafilsave)
cmake_minimum_required(VERSION 3.12)
if(POLICY CMP0146)
    cmake_policy(SET CMP0146 OLD)
endif()
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 OLD)
endif()

project(cv_pcl)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(act_camera REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)

# 纯头文件接口包（当前无编译源文件）
add_library(cv_pcl INTERFACE)

target_compile_features(cv_pcl INTERFACE cxx_std_17)
target_include_directories(cv_pcl INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(cv_pcl INTERFACE
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
)

ament_target_dependencies(cv_pcl INTERFACE
    act_camera
    PCL
    pcl_conversions
    OpenCV
)

install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_dependencies(
    act_camera
    PCL
    pcl_conversions
    OpenCV
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
