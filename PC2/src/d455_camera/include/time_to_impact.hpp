#pragma once

#include <cmath>
#include <deque>
#include <fstream>
#include <string>
#include <vector>

#include <eigen3/Eigen/Dense>

struct CenterData
{
    float x = -9999.0f, y = -9999.0f, z = -9999.0f;
    uint64_t timestamp = 0;
};

class TimeToImpact
{
public:
    explicit TimeToImpact(const std::string& config_file);
    ~TimeToImpact() = default;

    bool predict(const CenterData& d);
    bool reload();
    bool     can_output() const { return can_output_; }
    double   tti_ms()      const { return tti_ms_; }
    double   land_x_mm()   const { return px_mm_; }
    double   land_y_mm()   const { return py_mm_; }
    uint64_t t_cross_us()  const { return t_cross_us_; }
    uint64_t t_plate_us()  const { return t_plate_us_; }
    double  last_F()       const { return last_F_; }
    double  last_F_crit()  const { return last_F_crit_; }
    bool    cubic_used()   const { return last_cubic_used_; }
    double  rms_z_mm()     const { return last_rms_z_mm_; }
    double  thresh_z()     const { return thresh_z_; }
    double  plate_z()      const { return plate_z_; }

private:
    int    window_ms_   = 180;
    int    min_pts_     = 5;
    double jerk_alpha_  = 5e-3;
    double tti_min_ms_  = 3.0;
    double tti_max_ms_  = 500.0;
    double fit_mad_max_ = 0.012;
    double thresh_z_    = 0.6;
    double plate_z_     = 0.0;
    double remind_ms_   = 100.0;
    double freeze_tolerence_ms_ = 10.0;

    std::deque<uint64_t>      ts_;
    std::deque<Eigen::Vector3d> xyz_;
    bool latched_ = false;
    bool can_output_ = false;
    bool threshold_seen_ = false;
    uint64_t threshold_first_us_ = 0;
    uint64_t last_input_us_ = 0;

    double   tti_ms_   = -9999.0, px_mm_ = -9999.0, py_mm_ = -9999.0;
    uint64_t t_cross_us_ = 0, t_plate_us_ = 0;

    double last_F_ = 0.0, last_F_crit_ = 0.0;
    bool   last_cubic_used_ = false;
    double last_rms_z_mm_ = 0.0;

    bool     val_armed_  = false;
    bool     v_fired_    = false;
    bool     v_lost_     = false;
    uint64_t v_cross_pred_us_ = 0;
    uint64_t v_plate_pred_us_ = 0;
    double   v_tti_pred_ms_   = 0.0;
    double   v_prev_z_   = 1e9;
    uint64_t v_prev_t_us_ = 0;

    std::ofstream fout_;

    bool fit_axis_(const std::vector<double>& U, const std::vector<double>& Y, double t_mid, int order, Eigen::Vector4d& p) const;
    double ssr_axis_(const std::vector<double>& U, const std::vector<double>& Y, double t_mid, int order, const Eigen::Vector4d& p) const;
    static double eval_poly_(const Eigen::Vector4d& p, double t, double t_mid, int order);
    static double find_root_(const Eigen::Vector4d& p, double t_mid, int order, double target, double t1, double t2);
    static double f_quantile_(double df1, double df2, double alpha);
};
