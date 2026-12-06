#include "time_to_impact.hpp"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <stdexcept>

#include <opencv2/opencv.hpp>


namespace
{
    constexpr double kDepthWeightPower = 4.0;
    constexpr double kDepthWeightFloor = 0.20;

    double depth_confidence(double z, double nearest)
    {
        return std::max(kDepthWeightFloor, std::pow(nearest / std::max(nearest, z), kDepthWeightPower));
    }

    double betacf_(double a, double b, double x)
    {
        const int    MAXIT = 500;
        const double EPS   = 3e-14;
        const double FPMIN = 1e-300;
        const double qab = a + b, qap = a + 1.0, qam = a - 1.0;
        double c = 1.0, d = 1.0 - qab * x / qap;
        if (std::fabs(d) < FPMIN) d = FPMIN;
        d = 1.0 / d;
        double h = d;
        for (int i = 1; i <= MAXIT; ++i)
        {
            double an;
            if (i == 1)
                an = 1.0;
            else if (i % 2 == 0)
            {
                const int k = i / 2;
                an = k * (b - k) * x / ((qam + i) * (a + i));
            }
            else
            {
                const int k = (i - 1) / 2;
                an = -(a + k) * (qab + k) * x / ((a + (2 * k + 1)) * (qap + (2 * k + 1)));
            }
            d = 1.0 + an * d;
            if (std::fabs(d) < FPMIN) d = FPMIN;
            c = 1.0 + an / c;
            if (std::fabs(c) < FPMIN) c = FPMIN;
            d = 1.0 / d;
            const double del = d * c;
            h *= del;
            if (std::fabs(del - 1.0) < EPS) break;
        }
        return h;
    }

    double betai_impl_(double a, double b, double x)
    {
        if (x <= 0.0) return 0.0;
        if (x >= 1.0) return 1.0;
        const double lbeta = std::lgamma(a + b) - std::lgamma(a) - std::lgamma(b);
        const double front = std::exp(lbeta + a * std::log(x) + b * std::log(1.0 - x));
        return (x < (a + 1.0) / (a + b + 2.0)) ? front * betacf_(a, b, x) / a : 1.0 - front * betacf_(b, a, 1.0 - x) / b;
    }
}

double TimeToImpact::f_quantile_(double df1, double df2, double alpha)
{
    const auto cdf = [&](double f) -> double
    {
        const double x = df1 * f / (df1 * f + df2);
        return betai_impl_(df1 / 2.0, df2 / 2.0, x);
    };
    double lo = 1e-6, hi = 1e6;
    if (cdf(lo) > 1.0 - alpha) return lo;
    if (cdf(hi) < 1.0 - alpha) return hi;
    for (int i = 0; i < 80; ++i)
    {
        const double mid = 0.5 * (lo + hi);
        if (cdf(mid) < 1.0 - alpha) lo = mid;
        else hi = mid;
    }
    return 0.5 * (lo + hi);
}

TimeToImpact::TimeToImpact(const std::string& config_file) : tti_ms_(-9999.0), px_mm_(-9999.0), py_mm_(-9999.0),  t_cross_us_(0), t_plate_us_(0),  last_F_(0.0), last_F_crit_(0.0), last_cubic_used_(false), last_rms_z_mm_(0.0)
{
    cv::FileStorage fs(config_file, cv::FileStorage::READ);
    if (!fs.isOpened())
    {
        std::cerr << "[TTI] 无法打开配置 " << config_file << ", 使用默认参数" << std::endl;
    }
    else
    {
        if (!fs["tti_plate_z"].empty())     fs["tti_plate_z"]     >> plate_z_;
        if (!fs["tti_thresh_z"].empty())    fs["tti_thresh_z"]    >> thresh_z_;
        if (!fs["tti_window_ms"].empty())   fs["tti_window_ms"]   >> window_ms_;
        if (!fs["tti_min_pts"].empty())     fs["tti_min_pts"]     >> min_pts_;
        if (!fs["tti_jerk_alpha"].empty())  fs["tti_jerk_alpha"]  >> jerk_alpha_;
        if (!fs["tti_min_ms"].empty())      fs["tti_min_ms"]      >> tti_min_ms_;
        if (!fs["tti_max_ms"].empty())      fs["tti_max_ms"]      >> tti_max_ms_;
        if (!fs["tti_fit_mad_max"].empty()) fs["tti_fit_mad_max"] >> fit_mad_max_;
        if (!fs["tti_remind_ms"].empty())   fs["tti_remind_ms"]   >> remind_ms_;
        if (!fs["freeze_tolerence_ms"].empty()) fs["freeze_tolerence_ms"] >> freeze_tolerence_ms_;
        fs.release();
    }

    if (!std::isfinite(thresh_z_) || !std::isfinite(plate_z_) || thresh_z_ <= plate_z_)
    {
        throw std::invalid_argument("TTI requires finite thresh_z > plate_z");
    }
    if (window_ms_ < 60)     window_ms_ = 180;
    if (min_pts_ < 3)        min_pts_ = 5;
    if (jerk_alpha_ <= 0.0)  jerk_alpha_ = 5e-3;
    if (tti_min_ms_ <= 0.0)  tti_min_ms_ = 3.0;
    if (tti_max_ms_ <= tti_min_ms_) tti_max_ms_ = std::max(500.0, tti_min_ms_ + 1.0);
    if (fit_mad_max_ <= 0.0) fit_mad_max_ = 0.012;
    if (!std::isfinite(remind_ms_) || remind_ms_ < 0.0) remind_ms_ = 100.0;
    if (!std::isfinite(freeze_tolerence_ms_) || freeze_tolerence_ms_ < 0.0) freeze_tolerence_ms_ = 10.0;
    fout_.open("data/time_to_impact.txt", std::ios::app);
}

bool TimeToImpact::reload()
{
    try
    {
        ts_.clear();
        xyz_.clear();
        latched_      = false;
        can_output_   = false;
        threshold_seen_ = false;
        threshold_first_us_ = 0;
        last_input_us_ = 0;

        // output 复位
        tti_ms_ = -9999.0;
        px_mm_  = -9999.0;
        py_mm_  = -9999.0;
        t_cross_us_ = 0;
        t_plate_us_ = 0;

        // 诊断复位
        last_F_ = 0.0;
        last_F_crit_ = 0.0;
        last_cubic_used_ = false;
        last_rms_z_mm_ = 0.0;

        // 验证状态复位
        val_armed_ = false;
        v_fired_   = false;
        v_lost_    = false;
        v_cross_pred_us_ = 0;
        v_plate_pred_us_ = 0;
        v_tti_pred_ms_   = 0.0;
        v_prev_z_   = 1e9;
        v_prev_t_us_ = 0;

        fout_.flush();
        return true;
    }
    catch (...)
    {
        return false;
    }
}

bool TimeToImpact::fit_axis_(const std::vector<double>& U, const std::vector<double>& Y, double t_mid, int order, Eigen::Vector4d& p) const
{
    const int n = static_cast<int>(U.size());
    if (n < order + 2 || Y.size() != U.size()) return false;

    const double time_scale = std::max(0.001, 0.5 * (U.back() - U.front()));
    if (xyz_.size() != U.size()) return false;
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& point : xyz_) nearest = std::min(nearest, point.z());
    if (!std::isfinite(nearest) || nearest <= 0.0) return false;
    p.setZero();
    Eigen::Vector4d scaled = Eigen::Vector4d::Zero();
    for (int pass = 0; pass < 4; ++pass)
    {
        Eigen::MatrixXd design(n, order + 1);
        Eigen::VectorXd response(n);
        for (int i = 0; i < n; ++i)
        {
            const double sigma = (U[i] - t_mid) / time_scale;
            Eigen::Vector4d row = Eigen::Vector4d::Zero();
            double power = 1.0;
            for (int k = 0; k <= order; ++k)
            {
                row(k) = power;
                power *= sigma;
            }

            double weight = depth_confidence(xyz_[i].z(), nearest);
            if (pass > 0)
            {
                const double residual = Y[i] - row.dot(scaled);
                const double scale = std::max(0.004, std::min(0.015, fit_mad_max_));
                const double a = std::fabs(residual) / scale;
                weight *= (a <= 1.5) ? 1.0 : 1.5 / a;
            }
            const double root_weight = std::sqrt(weight);
            design.row(i) = root_weight * row.head(order + 1).transpose();
            response[i] = root_weight * Y[i];
        }

        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(design);
        if (qr.rank() < order + 1) return false;
        const Eigen::VectorXd solution = qr.solve(response);
        if (!solution.allFinite()) return false;
        scaled.setZero();
        scaled.head(order + 1) = solution;
    }
    p.setZero();
    double scale_power = 1.0;
    for (int k = 0; k <= order; ++k)
    {
        p[k] = scaled[k] / scale_power;
        scale_power *= time_scale;
    }
    return true;
}

double TimeToImpact::ssr_axis_(const std::vector<double>& U, const std::vector<double>& Y, double t_mid, int order, const Eigen::Vector4d& p) const
{
    double s = 0.0;
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& point : xyz_) nearest = std::min(nearest, point.z());
    for (size_t i = 0; i < U.size(); ++i)
    {
        const double r = Y[i] - eval_poly_(p, U[i], t_mid, order);
        s += depth_confidence(xyz_[i].z(), nearest) * r * r;
    }
    return s;
}

double TimeToImpact::eval_poly_(const Eigen::Vector4d& p, double t, double t_mid, int order)
{
    const double tau = t - t_mid;
    double y = 0.0;
    for (int k = order; k >= 0; --k) y = y * tau + p[k];
    return y;
}

double TimeToImpact::find_root_(const Eigen::Vector4d& p, double t_mid, int order, double target, double t1, double t2)
{
    if (t2 <= t1) return -1.0;
    const int N = 200;
    auto f = [&](double t) { return eval_poly_(p, t, t_mid, order) - target; };
    double prev_t = t1;
    double prev_f = f(t1);
    for (int i = 1; i <= N; ++i)
    {
        const double t = t1 + (t2 - t1) * i / N;
        const double ft_ = f(t);
        if (std::isfinite(prev_f) && std::isfinite(ft_) && prev_f >= 0.0 && ft_ <= 0.0)
        {
            double lo = prev_t, hi = t;
            for (int k = 0; k < 70; ++k)
            {
                const double m = 0.5 * (lo + hi);
                const double fm = f(m);
                if (fm <= 0.0) { hi = m; } else { lo = m; }
            }
            return 0.5 * (lo + hi);
        }
        prev_t = t;
        prev_f = ft_;
    }
    return -1.0;
}

bool TimeToImpact::predict(const CenterData& d)
{
    const auto reject = [&](const char* reason)
    {
        if (latched_ && threshold_seen_ && d.timestamp >= threshold_first_us_ && (static_cast<double>(t_plate_us_) - static_cast<double>(d.timestamp)) * 1e-3 <= remind_ms_ && (static_cast<double>(d.timestamp) - static_cast<double>(v_plate_pred_us_)) * 1e-3 >= freeze_tolerence_ms_)
        {
            can_output_ = true;
            fout_ << "[TTI freeze] ts_us=" << d.timestamp << " reason=deadline_with_previous_valid_prediction" << std::endl;
            return true;
        }
        if (fout_.is_open())
        {
            fout_ << "[TTI reject] ts_us=" << d.timestamp << " z_m=" << d.z << " n=" << ts_.size() << " reason=" << reason << std::endl;
        }
        return false;
    };

    const bool valid_sample = std::isfinite(d.x) && std::isfinite(d.y) && std::isfinite(d.z) && std::fabs(d.x) < 9000.0 && std::fabs(d.y) < 9000.0 && d.z > 0.0f && d.z < 9000.0f && d.timestamp != 0;

    const uint64_t sample_ts_us = d.timestamp;

    if (valid_sample)
    {
        const bool restart = last_input_us_ != 0 && (sample_ts_us < last_input_us_ || (sample_ts_us > last_input_us_ && sample_ts_us - last_input_us_ > static_cast<uint64_t>(window_ms_) * 1000ull));
        if (restart)
        {
            can_output_ = threshold_seen_ = false;
            threshold_first_us_ = 0;
            ts_.clear(); xyz_.clear();
            latched_ = val_armed_ = v_fired_ = v_lost_ = false;
            tti_ms_ = px_mm_ = py_mm_ = -9999.0;
            t_cross_us_ = t_plate_us_ = 0;
        }
        last_input_us_ = sample_ts_us;
        if (!threshold_seen_ && d.z <= thresh_z_)
        {
            threshold_seen_ = true;
            threshold_first_us_ = sample_ts_us;
        }
    }
    if (can_output_)
    {
        return true;
    }


    if (valid_sample)
    {
        const bool back_step = (!ts_.empty() && sample_ts_us < ts_.back());
        const bool long_gap = !ts_.empty() && sample_ts_us > ts_.back() && sample_ts_us - ts_.back() > static_cast<uint64_t>(window_ms_) * 1000ull;
        if (back_step || long_gap)
        {
            ts_.clear(); xyz_.clear();
            latched_ = val_armed_ = v_fired_ = v_lost_ = false;
        }
        if (!ts_.empty() && sample_ts_us == ts_.back())
        {
            return reject("if (!ts_.empty() && sample_ts_us == ts_.back())");
        }
        ts_.push_back(sample_ts_us);
        xyz_.push_back(Eigen::Vector3d(d.x, d.y, d.z));
    }
    else if (latched_)
    {
        if (val_armed_ && !v_lost_)
        {
            v_lost_ = true;
            const double margin_ms = (static_cast<double>(sample_ts_us) - static_cast<double>(v_plate_pred_us_)) * 1e-3;
            fout_ << "[VAL] loss: t_loss_us=" << sample_ts_us << "  t_plate_pred_us=" << v_plate_pred_us_ << "  margin_ms=" << margin_ms << (margin_ms > 0.0 ? "  [OK  预测击盘在球消失之前]" : "  [OUT 球消失早于预测击盘]") << std::endl;
            fout_.flush();
        }
        return reject("invalid_input_or_fit_or_release");
    }

    const uint64_t span_us = static_cast<uint64_t>(window_ms_) * 1000ull;
    while (ts_.size() > 1 && ts_.back() - ts_.front() > span_us)
    {
        ts_.pop_front();
        xyz_.pop_front();
    }
    int n = static_cast<int>(ts_.size());
    if (n < min_pts_ || !valid_sample)
    {
        return reject("if (n < min_pts_ || !valid_sample)");
    }

    const uint64_t history_us = static_cast<uint64_t>(tti_max_ms_ * 1000.0);
    const uint64_t time_origin = ts_.front() > history_us ? ts_.front() - history_us : 0;
    double t_mid = 0.5 * (static_cast<double>(ts_.front() - time_origin) + static_cast<double>(ts_.back() - time_origin)) * 1e-6;

    std::vector<double> U(n), X(n), Y(n), Z(n);
    for (int i = 0; i < n; ++i)
    {
        U[i] = static_cast<double>(ts_[i] - time_origin) * 1e-6;
        X[i] = xyz_[i].x();
        Y[i] = xyz_[i].y();
        Z[i] = xyz_[i].z();
    }

    if (U.back() - U.front() < 0.05)
    {
        return reject("if (U.back() - U.front() < 0.05)");
    }

    Eigen::Vector4d px, py, pz, pz_linear, pz_quad;
    if (!fit_axis_(U, Z, t_mid, 1, pz_linear))
    {
        return reject("if (!fit_axis_(U, Z, t_mid, 1, pz_linear))");
    }
    pz = pz_linear;
    int order = 1;
    last_F_ = last_F_crit_ = 0.0;
    last_cubic_used_ = false;

    if (n >= std::max(min_pts_, 10) && U.back() - U.front() >= 0.10 && fit_axis_(U, Z, t_mid, 2, pz_quad))
    {
        const double ssr1 = ssr_axis_(U, Z, t_mid, 1, pz_linear);
        const double ssr2 = ssr_axis_(U, Z, t_mid, 2, pz_quad);
        const double noise = std::max(0.004, std::min(fit_mad_max_, 0.015));
        last_F_ = std::max(0.0, ssr1 - ssr2) / std::max(ssr2 / (n - 3), noise * noise);
        last_F_crit_ = std::max(6.0, -2.0 * std::log(std::max(1e-6, std::min(0.25, jerk_alpha_))));
        const double v_now = pz_quad[1] + 2.0 * pz_quad[2] * (U.back() - t_mid);
        const double v_end = v_now + 2.0 * pz_quad[2] * tti_max_ms_ * 1e-3;
        if (last_F_ > last_F_crit_ && ssr2 < 0.65 * ssr1 && std::fabs(2.0 * pz_quad[2]) < 30.0 && v_now < -0.2 && v_end < -0.2)
        {
            pz = pz_quad;
            order = 2;
        }
    }
    if (!fit_axis_(U, X, t_mid, 2, px) || !fit_axis_(U, Y, t_mid, 2, py))
    {
        return reject("if (!fit_axis_(U, X, t_mid, 2, px) || !fit_axis_(U, Y, t_mid, 2, py))");
    }
    double ssrz = 0.0;
    for (int i = 0; i < n; ++i)
    {
        const double residual = Z[i] - eval_poly_(pz, U[i], t_mid, order);
        ssrz += residual * residual;
    }
    last_rms_z_mm_ = std::sqrt(ssrz / n) * 1000.0;
    double weighted_squared = 0.0, weight_sum = 0.0;
    int supported = 0;
    const double nearest = *std::min_element(Z.begin(), Z.end());
    const double huber_delta = 1.5 * std::max(0.004, std::min(0.015, fit_mad_max_));
    for (int i = 0; i < n; ++i)
    {
        const double residual = std::fabs(Z[i] - eval_poly_(pz, U[i], t_mid, order));
        const double weight = depth_confidence(Z[i], nearest) * (residual <= huber_delta ? 1.0 : huber_delta / residual);
        weighted_squared += weight * residual * residual;
        weight_sum += weight;
        if (residual <= 2.0 * fit_mad_max_)
        {
            ++supported;
        }
    }
    const double robust_rms = std::sqrt(weighted_squared / weight_sum);
    if (robust_rms > 1.5 * fit_mad_max_ || supported * 5 < n * 3)
    {
        return reject("fit_residual_or_insufficient_support");
    }
    const double v_now = pz[1] + 2.0 * pz[2] * (U.back() - t_mid);
    if (v_now >= -0.2)
    {
        return reject("if (v_now >= -0.2)");
    }

    const double z_drop_mm = (Z.front() - Z.back()) * 1000.0;
    if (z_drop_mm <= 30.0)
    {
        return reject("if (z_drop_mm <= 30.0)");
    }

    const double horizon = tti_max_ms_ * 1e-3;
    const double t1 = std::max(0.0, U.front() - horizon);
    const double t2 = U.back() + horizon;
    const double t_cross = find_root_(pz, t_mid, order, thresh_z_, t1, t2);
    if (t_cross < 0.0) return reject("if (t_cross < 0.0)");
    const double t_plate = find_root_(pz, t_mid, order, plate_z_, t_cross, t_cross + horizon);
    if (t_plate < 0.0 || t_plate <= t_cross || t_plate < U.back())
    {
        return reject("if (t_plate < 0.0 || t_plate <= t_cross || t_plate < U.back())");
    }

    const double TTI_ms = (t_plate - t_cross) * 1000.0;
    if (!(TTI_ms >= tti_min_ms_ && TTI_ms <= tti_max_ms_))
    {
        return reject("if (!(TTI_ms >= tti_min_ms_ && TTI_ms <= tti_max_ms_))");
    }

    const double px_mm = eval_poly_(px, t_plate, t_mid, 2) * 1000.0;
    const double py_mm = eval_poly_(py, t_plate, t_mid, 2) * 1000.0;
    if (!std::isfinite(px_mm) || !std::isfinite(py_mm) || std::fabs(px_mm) > 2e4 || std::fabs(py_mm) > 2e4)
    {
        return reject("std::fabs(px_mm) > 2e4 || std::fabs(py_mm) > 2e4)");
    }

    if (latched_ && ts_.back() > t_plate_us_ + 300000ull)
    {
        if (val_armed_ && !v_lost_)
        {
            v_lost_ = true;
            const double margin_ms = (static_cast<double>(ts_.back()) - static_cast<double>(v_plate_pred_us_)) * 1e-3;
            fout_ << "[VAL] release: t_last_us=" << ts_.back() << "  t_plate_pred_us=" << v_plate_pred_us_ << "  margin_ms=" << margin_ms << (margin_ms <= 300.0 ? "  [OK  球在预测击盘后 ~300ms 内离场]" : "  [OUT 球在预测击盘后仍在视野 >300ms]") << std::endl;
            fout_.flush();
        }
        latched_ = false;
        val_armed_ = false;
        ts_.clear();
        xyz_.clear();
        tti_ms_ = px_mm_ = py_mm_ = -9999.0;
        t_cross_us_ = t_plate_us_ = 0;
        return reject("invalid_input_or_fit_or_release");
    }

    tti_ms_      = TTI_ms;
    px_mm_       = px_mm;
    py_mm_       = py_mm;
    t_cross_us_  = time_origin + static_cast<uint64_t>(std::llround(t_cross * 1e6));
    t_plate_us_  = time_origin + static_cast<uint64_t>(std::llround(t_plate * 1e6));
    latched_     = true;
    if (threshold_seen_)
    {
        t_cross_us_ = threshold_first_us_;
        t_plate_us_ = threshold_first_us_ + static_cast<uint64_t>(std::llround(TTI_ms * 1000.0));
        const double remaining_ms = (static_cast<double>(t_plate_us_) - static_cast<double>(sample_ts_us)) * 1e-3;
        can_output_ = ((remaining_ms <= remind_ms_) && (remaining_ms >= freeze_tolerence_ms_));
    }

    if (!val_armed_)
    {
        val_armed_   = true;
        v_fired_     = false;
        v_lost_      = false;
        v_prev_z_    = xyz_.size() > 1 ? xyz_[xyz_.size()-2].z() : d.z;
        v_prev_t_us_ = ts_.size()   > 1 ? ts_[ts_.size()-2]     : sample_ts_us;
        v_cross_pred_us_ = t_cross_us_;
        v_plate_pred_us_ = t_plate_us_;
        v_tti_pred_ms_   = TTI_ms;
    }

    if (!v_fired_ && v_prev_z_ > thresh_z_ && d.z <= thresh_z_)
    {
        const double frac = (v_prev_z_ - thresh_z_) / (v_prev_z_ - d.z);   // (0, 1]
        const uint64_t t_obs_us = v_prev_t_us_ + static_cast<uint64_t>(frac * (sample_ts_us - v_prev_t_us_));
        const double err_ms = (static_cast<double>(t_obs_us) - static_cast<double>(v_cross_pred_us_)) * 1e-3;
        v_fired_ = true;
        fout_ << "[VAL] crossing: t_obs_us=" << t_obs_us << "  t_cross_pred_us=" << v_cross_pred_us_ << "  err_ms=" << err_ms << (std::fabs(err_ms) < 50.0 ? "  [OK]" : "  [OUT |err|>=50ms]") << std::endl;
        fout_.flush();
    }
    v_prev_z_ = d.z;
    v_prev_t_us_ = sample_ts_us;

    fout_ << "ts_us=" << sample_ts_us
          << "  can_output=" << can_output_
          << "  TTI_ms=" << TTI_ms
          << "  land_mm=(" << px_mm << "," << py_mm << ")"
          << "  thresh=" << (thresh_z_ * 1000.0) << "mm"
          << "  plate=" << (plate_z_ * 1000.0) << "mm"
          << "  order=" << order
          << "  F=" << last_F_ << " (crit=" << last_F_crit_ << ")"
          << "  rms_z_mm=" << last_rms_z_mm_
          << "  n=" << n << std::endl;
    fout_.flush();
    std::cout << "[TTI] ts=" << sample_ts_us
              << "  TTI=" << TTI_ms << " ms"
              << "  land=(" << px_mm << "," << py_mm << ") mm"
              << "  order=" << order
              << (order == 1 ? " [linear-z]" : " [quadratic-z]")
              << "  rms_z=" << last_rms_z_mm_ << " mm"
              << "  n=" << n << std::endl;
    return true;
}
