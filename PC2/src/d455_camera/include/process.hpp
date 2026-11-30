#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/opencv.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <librealsense2/rsutil.h>
#include <yolo_infer/yolo_infer.hpp>

typedef pcl::PointXYZ                  PointType;
typedef pcl::PointCloud<PointType>     PointCloud;
typedef PointCloud::Ptr                pPointCloud;

class Detect
{
public:
    explicit Detect(const std::string& config_file);
    ~Detect() = default;

    cv::Rect detect(const cv::Mat& inputImage);
    cv::Mat  get_img();

private:
    std::unique_ptr<yolo_infer::YOLO> yolo_;
    int extend_px_;
};

class FindCenter
{
public:
    explicit FindCenter(const std::string& config_file);
    ~FindCenter() = default;

    static cv::Rect shrink_roi(const cv::Rect& rect, float ratio);

    float large_ratio() const { return large_ratio_; }
    float small_ratio() const { return small_ratio_; }

    void process(const cv::Mat& depth, const cv::Rect& roi, const rs2_intrinsics& intrinsics, uint64_t yolo_count, float& x, float& y, float& z);

    const Eigen::Vector3d& c0() const { return c0_; }
    const Eigen::Vector3d& c1() const { return c1_; }
    bool fit_valid() const { return fit_valid_; }
    double median_abs_residual() const { return median_abs_residual_; }

private:
    struct DepthSample
    {
        Eigen::Vector3d ray;
        double depth;
    };

    float large_ratio_;
    float small_ratio_;
    double sphere_radius_;
    double depth_scale_;
    double depth_min_;
    double depth_max_;
    double residual_gate_;
    int min_samples_;
    int max_iterations_;
    double kf_dt_;
    int smooth_window_;

    Eigen::Vector3d c0_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d c1_ = Eigen::Vector3d::Zero();
    bool fit_valid_ = false;
    double median_abs_residual_ = 0.0;

    uint64_t last_yolo_count_ = 0;
    bool have_valid_ = false;
    Eigen::Vector3d kf_prev_pos_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d kf_pos_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d kf_vel_ = Eigen::Vector3d::Zero();
    std::chrono::steady_clock::time_point last_pos_time_;

    std::deque<Eigen::Vector3d> hist_;

    bool collect_samples_(const cv::Mat& depth, const cv::Rect& roi, const rs2_intrinsics& intrinsics, std::vector<DepthSample>& samples) const;
    bool initialize_center_(const std::vector<DepthSample>& samples, Eigen::Vector3d& center) const;
    bool fit_front_surface_(const std::vector<DepthSample>& samples, const Eigen::Vector3d& initial, Eigen::Vector3d& center, double& median_abs_residual) const;
    bool predict_depth_(const Eigen::Vector3d& center, const Eigen::Vector3d& ray, double& predicted_depth) const;
    void track_(const Eigen::Vector3d& measurement, bool measurement_ok, uint64_t yolo_count, float& x, float& y, float& z);
};

