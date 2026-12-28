cmake_minimum_required(VERSION 3.12)
if(POLICY CMP0146)
  cmake_policy(SET CMP0146 OLD)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 OLD)
endif()
add_compile_options(-Werror=return-type)
project(d455_camera)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(realsense2 REQUIRED)
find_package(act_camera REQUIRED)
find_package(record_and_buffer REQUIRED)
find_package(yolo_infer REQUIRED)
find_package(cv_pcl REQUIRED)

file(GLOB SOURCE_LIST CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")
add_executable(camera ${SOURCE_LIST})

target_compile_features(camera PUBLIC c_std_99 cxx_std_17)

target_include_directories(camera PUBLIC
  ${CUDAToolkit_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(camera
  ${OpenCV_LIBS}
  ${PCL_LIBRARIES}
  CUDA::cudart
  Eigen3::Eigen
  realsense2::realsense2
)

ament_target_dependencies(camera
  rclcpp
  sensor_msgs
  std_msgs
  yolo_infer
  PCL
  pcl_conversions
  realsense2
  act_camera
  record_and_buffer
  cv_pcl
)

install(TARGETS
  camera
  DESTINATION lib/${PROJECT_NAME}
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
    target_compile_options(camera PRIVATE "-fno-var-tracking-assignments")
endif()

ament_package()