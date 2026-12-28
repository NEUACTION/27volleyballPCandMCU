# Author: 澜汐善溟渊(Hafilsave)
cmake_minimum_required(VERSION 3.12)
if(POLICY CMP0146)
    cmake_policy(SET CMP0146 OLD)
endif()
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 OLD)
endif()

project(act_camera)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wno-ignored-attributes -Wno-ignored-attribute)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(realsense2 REQUIRED)
find_package(record_and_buffer REQUIRED)

file(GLOB SOURCE_LIST CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

# ---- 共享库 ----
add_library(act_camera SHARED ${SOURCE_LIST})

target_compile_features(act_camera PUBLIC c_std_99 cxx_std_17)

target_include_directories(act_camera PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)

set_target_properties(act_camera PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

target_link_libraries(act_camera PUBLIC
    ${OpenCV_LIBS}
    realsense2::realsense2
)

ament_target_dependencies(act_camera PUBLIC
    rclcpp
    sensor_msgs
    std_msgs
    realsense2
    record_and_buffer
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
    target_compile_options(act_camera PRIVATE "-fno-var-tracking-assignments")
endif()

# ---- 安装 & 导出 ----
install(TARGETS act_camera
    EXPORT export_act_camera
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
)

install(DIRECTORY include/
    DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(act_camera)
ament_export_dependencies(
    rclcpp
    sensor_msgs
    std_msgs
    realsense2
    OpenCV
    record_and_buffer
)
ament_export_targets(export_act_camera HAS_LIBRARY_TARGET)
ament_package()
