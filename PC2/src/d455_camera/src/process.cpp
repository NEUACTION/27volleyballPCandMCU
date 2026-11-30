#include "process.hpp"


Detect::Detect(const std::string& config_file) : yolo_(std::make_unique<yolo_infer::YOLO>(config_file))
{
    cv::FileStorage fs(config_file, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        std::cerr << "错误：无法打开配置文件 " << config_file << std::endl;
        return;
    }
    fs["extend_px"] >> extend_px_;
    fs.release();
}

cv::Rect Detect::detect(const cv::Mat& inputImage)
{
    cv::Rect result = cv::Rect();
    yolo_->detect(inputImage);
    result = yolo_->getRect();
    if (result.empty())
    {
        return result;
    }
    result.x = std::max(result.x - extend_px_, 0);
    result.y = std::max(result.y - extend_px_, 0);
    result.width = std::min(result.width + extend_px_ * 2, inputImage.cols - result.x);
    result.height = std::min(result.height + extend_px_ * 2, inputImage.rows - result.y);
    return result;
}

cv::Mat Detect::get_img()
{
    return yolo_->getResultImage();
}

namespace
{
    constexpr double kHuberDelta = 0.006;
    inline double huber_weight(double residual)
    {
        const double magnitude = std::fabs(residual);
        return magnitude <= kHuberDelta ? 1.0 : kHuberDelta / magnitude;
    }

    double median(std::vector<double> values)
    {
        if (values.empty())
        {
            return 0.0;
        }
        const auto middle = values.begin() + values.size() / 2;
        std::nth_element(values.begin(), middle, values.end());
        const double upper = *middle;
        if (values.size() % 2 != 0)
        {
            return upper;
        }
        return 0.5 * (upper + *std::max_element(values.begin(), middle));
    }
}

FindCenter::FindCenter(const std::string& config_file)
{
    cv::FileStorage fs(config_file, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        std::cerr << "错误：无法打开配置文件 " << config_file << std::endl;
    }
    else
    {
        if (!fs["rect_small_ratio"].empty()) fs["rect_small_ratio"] >> small_ratio_;
        if (!fs["refine_large_scale"].empty()) fs["refine_large_scale"] >> large_ratio_;
        if (!fs["sphere_radius"].empty()) fs["sphere_radius"] >> sphere_radius_;
        if (!fs["depth_scale"].empty()) fs["depth_scale"] >> depth_scale_;
        if (!fs["fit_depth_min"].empty()) fs["fit_depth_min"] >> depth_min_;
        if (!fs["fit_depth_max"].empty()) fs["fit_depth_max"] >> depth_max_;
        if (!fs["fit_residual_gate"].empty()) fs["fit_residual_gate"] >> residual_gate_;
        if (!fs["fit_min_samples"].empty()) fs["fit_min_samples"] >> min_samples_;
        if (!fs["fit_max_iterations"].empty()) fs["fit_max_iterations"] >> max_iterations_;
        if (!fs["kf_dt"].empty()) fs["kf_dt"] >> kf_dt_;
        if (!fs["smooth_window"].empty()) fs["smooth_window"] >> smooth_window_;
    }

    if (small_ratio_ <= 0.0f) small_ratio_ = 0.10f;
    if (large_ratio_ <= 0.0f) large_ratio_ = 0.33f;
    if (sphere_radius_ <= 0.0) sphere_radius_ = 0.105;
    if (depth_scale_ <= 0.0) depth_scale_ = 0.001;
    if (depth_min_ <= 0.0) depth_min_ = 0.25;
    if (depth_max_ <= depth_min_) depth_max_ = 2.5;
    if (residual_gate_ <= 0.0) residual_gate_ = 0.025;
    if (min_samples_ < 12) min_samples_ = 40;
    if (max_iterations_ < 1) max_iterations_ = 30;
    if (kf_dt_ <= 0.0) kf_dt_ = 1.0 / 90.0;
    last_pos_time_ = std::chrono::steady_clock::now();
}

cv::Rect FindCenter::shrink_roi(const cv::Rect& rect, float ratio)
{
    if (rect.empty() || ratio <= 0.0f) return rect;
    const int width = std::max(1, static_cast<int>(rect.width * ratio + 0.5f));
    const int height = std::max(1, static_cast<int>(rect.height * ratio + 0.5f));
    return cv::Rect(rect.x + (rect.width - width) / 2, rect.y + (rect.height - height) / 2, width, height);
}

bool FindCenter::collect_samples_(const cv::Mat& depth, const cv::Rect& roi, const rs2_intrinsics& intrinsics, std::vector<DepthSample>& samples) const
{
    samples.clear();
    if (depth.empty() || depth.type() != CV_16UC1 || roi.empty())
    {
        return false;
    }
    const cv::Rect clipped = roi & cv::Rect(0, 0, depth.cols, depth.rows);
    if (clipped.empty())
    {
        return false;
    }
    samples.reserve(static_cast<size_t>(clipped.area()));

    for (int v = clipped.y; v < clipped.y + clipped.height; ++v)
    {
        const uint16_t* row = depth.ptr<uint16_t>(v);
        for (int u = clipped.x; u < clipped.x + clipped.width; ++u)
        {
            if (row[u] == 0) continue;
            const double axial_depth = static_cast<double>(row[u]) * depth_scale_;
            if (axial_depth < depth_min_ || axial_depth > depth_max_) continue;

            const float pixel[2] = {static_cast<float>(u), static_cast<float>(v)};
            float ray_raw[3];
            rs2_deproject_pixel_to_point(ray_raw, &intrinsics, pixel, 1.0f);
            Eigen::Vector3d ray(ray_raw[0], ray_raw[1], ray_raw[2]);
            const double norm = ray.norm();
            if (!ray.allFinite() || norm < 1e-9) continue;
            ray /= norm;
            if (ray.z() <= 1e-6) continue;
            samples.push_back({ray, axial_depth / ray.z()});
        }
    }
    return static_cast<int>(samples.size()) >= min_samples_;
}

bool FindCenter::initialize_center_(const std::vector<DepthSample>& samples, Eigen::Vector3d& center) const
{
    if (samples.empty()) return false;
    std::vector<double> xs, ys, zs;
    xs.reserve(samples.size()); ys.reserve(samples.size()); zs.reserve(samples.size());
    for (const auto& sample : samples)
    {
        const Eigen::Vector3d point = sample.ray * sample.depth;
        xs.push_back(point.x()); ys.push_back(point.y()); zs.push_back(point.z());
    }
    center << median(std::move(xs)), median(std::move(ys)), median(std::move(zs)) + sphere_radius_;
    return center.allFinite() && center.z() > sphere_radius_;
}

bool FindCenter::predict_depth_(const Eigen::Vector3d& center, const Eigen::Vector3d& ray, double& predicted_depth) const
{
    const double projection = ray.dot(center);
    const double discriminant = projection * projection - (center.squaredNorm() - sphere_radius_ * sphere_radius_);
    if (!std::isfinite(discriminant) || discriminant <= 0.0) return false;
    const double range = projection - std::sqrt(discriminant);
    if (!std::isfinite(range) || range <= 0.0) return false;
    predicted_depth = range * ray.z();
    return std::isfinite(predicted_depth) && predicted_depth > 0.0;
}

bool FindCenter::fit_front_surface_(const std::vector<DepthSample>& samples, const Eigen::Vector3d& initial, Eigen::Vector3d& center, double& median_abs_residual) const
{
    center = initial;
    median_abs_residual = std::numeric_limits<double>::infinity();
    if (static_cast<int>(samples.size()) < min_samples_) return false;

    for (int iteration = 0; iteration < max_iterations_; ++iteration)
    {
        Eigen::Matrix3d hessian = Eigen::Matrix3d::Zero();
        Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
        int used = 0;

        for (const auto& sample : samples)
        {
            double predicted = 0.0;
            if (!predict_depth_(center, sample.ray, predicted)) continue;
            const double observed = sample.depth * sample.ray.z();
            const double residual = predicted - observed;
            if (!std::isfinite(residual) || std::fabs(residual) > residual_gate_) continue;

            const double projection = sample.ray.dot(center);
            const double discriminant = projection * projection -
                (center.squaredNorm() - sphere_radius_ * sphere_radius_);
            if (discriminant <= 1e-12) continue;
            const double root = std::sqrt(discriminant);
            if (projection - root <= 1e-9) continue;

            const Eigen::Vector3d derivative =
                sample.ray - (projection * sample.ray - center) / root;
            const Eigen::RowVector3d jacobian = sample.ray.z() * derivative.transpose();
            const double weight = huber_weight(residual);
            hessian.noalias() += weight * jacobian.transpose() * jacobian;
            gradient.noalias() += weight * jacobian.transpose() * residual;
            ++used;
        }

        if (used < min_samples_) return false;
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(hessian);
        if (eig.info() != Eigen::Success) return false;
        const Eigen::Vector3d eigenvalues = eig.eigenvalues();
        if (!eigenvalues.allFinite() || eigenvalues[0] <= 1e-12 ||
            eigenvalues[2] / eigenvalues[0] > 1e8) return false;

        Eigen::Vector3d step = hessian.ldlt().solve(-gradient);
        if (!step.allFinite()) return false;
        const double original_step_norm = step.norm();
        if (original_step_norm > 0.02) step *= 0.02 / original_step_norm;
        center += step;
        if (!center.allFinite() || center.z() <= sphere_radius_) return false;
        if (step.norm() < 1e-6) break;
    }

    std::vector<double> final_residuals;
    final_residuals.reserve(samples.size());
    for (const auto& sample : samples)
    {
        double predicted = 0.0;
        if (!predict_depth_(center, sample.ray, predicted)) continue;
        const double residual = predicted - sample.depth * sample.ray.z();
        if (std::isfinite(residual) && std::fabs(residual) <= residual_gate_)
            final_residuals.push_back(std::fabs(residual));
    }
    if (static_cast<int>(final_residuals.size()) < min_samples_) return false;
    median_abs_residual = median(std::move(final_residuals));
    return std::isfinite(median_abs_residual) && median_abs_residual <= 0.012;
}

void FindCenter::process(const cv::Mat& depth, const cv::Rect& roi, const rs2_intrinsics& intrinsics, uint64_t yolo_count, float& x, float& y, float& z)
{
    x = y = z = -9999.0f;
    fit_valid_ = false;
    median_abs_residual_ = 0.0;
    std::vector<DepthSample> samples;
    Eigen::Vector3d measurement = Eigen::Vector3d::Zero();
    double median_abs_residual = 0.0;
    bool measurement_ok = false;

    if (collect_samples_(depth, roi, intrinsics, samples) && initialize_center_(samples, c0_))
    {
        measurement_ok = fit_front_surface_(samples, c0_, measurement, median_abs_residual);
        if (measurement_ok)
        {
            c1_ = measurement;
            fit_valid_ = true;
            median_abs_residual_ = median_abs_residual;
            std::cout << "[FindCenter depth-fit] N=" << samples.size()
                      << " median_abs_residual=" << median_abs_residual * 1000.0
                      << " mm C=(" << c1_.x() << ", " << c1_.y() << ", "
                      << c1_.z() << ") m" << std::endl;
        }
        else
        {
            std::cerr << "[FindCenter depth-fit] rejected: insufficient inliers or ill-conditioned"
                      << std::endl;
        }
    }
    else
    {
        c0_.setZero();
        c1_.setZero();
        // std::cerr << "[FindCenter depth-fit] insufficient valid depth samples "   << std::endl;
    }

    track_(measurement, measurement_ok, yolo_count, x, y, z);              
    if (x == -9999.0f || y == -9999.0f || z == -9999.0f)
    {
        fit_valid_ = false;
    }
}

void FindCenter::track_(const Eigen::Vector3d& measurement, bool measurement_ok, uint64_t yolo_count, float& x, float& y, float& z)
{
    x = y = z = -9999.0f;
    const auto now = std::chrono::steady_clock::now();
    const uint64_t previous_count = last_yolo_count_;
    const bool new_frame = (yolo_count == 0) || (yolo_count != previous_count);
    last_yolo_count_ = yolo_count;

    if (!new_frame)
    {
        if (!have_valid_) return;
        double dt = std::chrono::duration<double>(now - last_pos_time_).count();
        dt = std::clamp(dt, 0.0, 0.3);
        const Eigen::Vector3d p_lin = kf_prev_pos_ + kf_vel_ * dt;
        if (measurement_ok && (measurement - p_lin).norm() <= 1.5 * sphere_radius_)
            kf_pos_ = measurement;   // 本帧拟合有效且与外推互相印证 → 用观测 (零滞后, 不再丢帧)
        else
            kf_pos_ = p_lin;         // 拟合失败或跳变 > 1.5R → 外推兜底
    }
    else if (measurement_ok)
    {
        const bool reinitialize = !have_valid_ || (previous_count != 0 && yolo_count > previous_count + 2);
        if (!reinitialize)
        {
            double dt = std::chrono::duration<double>(now - last_pos_time_).count();
            if (dt < 1e-3) dt = kf_dt_;
            dt = std::min(dt, 0.5);
            kf_vel_ = (measurement - kf_prev_pos_) / dt;
        }
        else
        {
            kf_vel_.setZero();
        }
        kf_prev_pos_ = measurement;
        kf_pos_ = measurement;
        have_valid_ = true;
        last_pos_time_ = now;
        hist_.clear();   // 轨迹重启, 清空时域缓冲
    }
    else
    {
        if (!have_valid_) return;
        double dt = std::chrono::duration<double>(now - last_pos_time_).count();
        dt = std::clamp(dt, 0.0, 0.3);
        kf_pos_ = kf_prev_pos_ + kf_vel_ * dt;
    }

    Eigen::Vector3d out = kf_pos_;
    if (smooth_window_ >= 2)
    {
        hist_.push_back(kf_pos_);
        while (static_cast<int>(hist_.size()) > smooth_window_)
            hist_.pop_front();
        const int n = static_cast<int>(hist_.size());
        auto med = [&](int axis) {
            std::vector<double> v(n);
            for (int i = 0; i < n; ++i) v[i] = hist_[i][axis];
            const auto mid = v.begin() + n / 2;
            std::nth_element(v.begin(), mid, v.end());
            return *mid;
        };
        out << med(0), med(1), med(2);
    }

    x = static_cast<float>(out.x());
    y = static_cast<float>(out.y());
    z = static_cast<float>(out.z());
}
