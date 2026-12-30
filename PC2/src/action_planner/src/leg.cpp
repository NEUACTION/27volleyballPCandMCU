
#include "action_planner/leg.hpp"
#include <cstdio>
#include <fstream>
#include <sstream>
#include <math.h>

double LEG_MOTOR::TOTAL_H = GetHByTheta(PI_3);

void LEG_MOTOR::SetTravelAngleDeg(double angle_deg)
{
    // 保留原 60° 档，超出范围或输入无效时回退到该档。
    if (!(angle_deg >= 60.0 && angle_deg < 82.0)) angle_deg = 60.0;
    TOTAL_H = GetHByTheta(angle_deg * PI / 180.0);
}

LEG leg;

double LEG::GetHByTheta(double theta) { return LEG_MOTOR::GetHByTheta(theta); }
double LEG::GetRevsByH(double h) { return LEG_MOTOR::GetRevsByH(h); }
double LEG::GetJ(double theta) { return LEG_MOTOR::GetJ(theta); }

void LEG::SetAllCtrlMode(int tarctrlmode)
{
    LegOne.SetCtrlMode(tarctrlmode);
    LegTwo.SetCtrlMode(tarctrlmode);
    LegThree.SetCtrlMode(tarctrlmode);
    LegFour.SetCtrlMode(tarctrlmode);
}

/* 函数：由机构角度计算平台高度；供轨迹边界搜索和轨迹计算使用。 */
double LEG_MOTOR::GetHByTheta(double theta)
{
    double phi = 5.0 * PI / 9.0 - theta;
    double root = sqrt(44100.0 - pow(210.0 * sin(phi) - 20.0, 2.0));
    return 210.0 * cos(phi) + root - HEIGHT_OFFSET;
}

/* 函数：由平台高度反解电机圈数。 */
double LEG_MOTOR::GetRevsByH(double h)
{
    // 单腿偏移可以超出参考轨迹，反解仅受机构运动上限约束。
    static const double limit_h = GetHByTheta(MOTION_LIMIT_DEG * PI / 180.0);
    // double d = (h < 0.0 ? 0.0 : (h > limit_h ? limit_h : h)) + HEIGHT_OFFSET;

    double d = (h > limit_h ? limit_h : h) + HEIGHT_OFFSET;

    double root = sqrt(d * d + OFFSET_RADIUS * OFFSET_RADIUS);
    double acos_arg = root / (2.0 * LINK_LENGTH);

    if (acos_arg > 1.0)  acos_arg = 1.0;
    if (acos_arg < -1.0) acos_arg = -1.0;

    double phi = atan2(OFFSET_RADIUS, d) + acos(acos_arg);
    double theta = 5.0 * PI / 9.0 - phi;
    return theta / PI_3;
}

/* 函数：计算高度对角度的雅可比绝对值。 */
double LEG_MOTOR::GetJ(double theta)
{
    double phi = 5.0 * PI / 9.0 - theta;
    double sin_phi = sin(phi);
    double cos_phi = cos(phi);
    double term = 210.0 * sin_phi - 20.0;
    double root = sqrt(44100.0 - term * term);
    double dh_dphi = -210.0 * sin_phi - (term * 210.0 * cos_phi) / root;
    return fabs(dh_dphi);
}

/* 函数：将参考轨迹高度限幅到规划总行程。 */
double LEG_MOTOR::ClampHeight(double h)
{
    if (h < 0.0)       return 0.0;
    if (h > TOTAL_H)   return TOTAL_H;
    return h;
}

/* 峰值后按电机圈数规划梯形回程：前 30% 加速，接着 30% 匀速，余程减速。 */
float LEG_MOTOR::ReturnMotorPosByT(double t)
{
    constexpr double max_velocity = 3.0; // 电机转/秒
    const double start_pos = GetRevsByH(TOTAL_H);
    const double end_pos = GetRevsByH(0.0);
    const double distance = start_pos - end_pos;
    if (distance <= 0.0) return static_cast<float>(end_pos);
    const double accel_distance = distance * 0.3;
    const double cruise_distance = distance * 0.3;
    const double decel_distance = distance - accel_distance - cruise_distance;
    const double accel = max_velocity * max_velocity / (2.0 * accel_distance);
    const double decel = max_velocity * max_velocity / (2.0 * decel_distance);
    const double accel_time = max_velocity / accel;
    const double cruise_time = cruise_distance / max_velocity;
    const double decel_time = max_velocity / decel;

    if (t <= 0.0) return static_cast<float>(start_pos);
    if (t < accel_time)
        return static_cast<float>(start_pos - 0.5 * accel * t * t);
    t -= accel_time;
    if (t < cruise_time)
        return static_cast<float>(start_pos - accel_distance - max_velocity * t);
    t -= cruise_time;
    if (t < decel_time)
    {
        const double traveled = max_velocity * t - 0.5 * decel * t * t;
        return static_cast<float>(start_pos - accel_distance - cruise_distance - traveled);
    }
    return static_cast<float>(end_pos);
}

float LEG_MOTOR::ReturnMotorVelByT(double t)
{
    constexpr double max_velocity = 3.0; // 电机转/秒
    const double start_pos = GetRevsByH(TOTAL_H);
    const double end_pos = GetRevsByH(0.0);
    const double distance = start_pos - end_pos;
    if (distance <= 0.0 || t < 0.0) return 0.0f;

    const double accel_distance = distance * 0.3;
    const double cruise_distance = distance * 0.3;
    const double decel_distance = distance - accel_distance - cruise_distance;
    const double accel = max_velocity * max_velocity / (2.0 * accel_distance);
    const double decel = max_velocity * max_velocity / (2.0 * decel_distance);
    const double accel_time = max_velocity / accel;
    const double cruise_time = cruise_distance / max_velocity;
    const double decel_time = max_velocity / decel;

    if (t < accel_time) return static_cast<float>(-accel * t);
    t -= accel_time;
    if (t < cruise_time) return static_cast<float>(-max_velocity);
    t -= cruise_time;
    if (t < decel_time) return static_cast<float>(-(max_velocity - decel * t));
    return 0.0f;
}

/* 函数：扫描雅可比并求匀速段起止高度；初始化轨迹时调用。 */
void LEG_MOTOR::FindConstHeights(double &h_start, double &h_end)
{
    // const double step = 0.0001;
    // double max_j = 0.0;

    // for (double theta = 0.0; theta <= PI_3 + 1e-6; theta += step)
    // {
    //     double j = GetJ(theta);
    //     if (j > max_j) max_j = j;
    // }

    // double threshold = 0.95 * max_j;
    // double theta_start = 0.0;
    // double theta_end = PI_3;

    // for (double theta = 0.0; theta <= PI_3; theta += step)
    // {
    //     if (GetJ(theta) >= threshold) { theta_start = theta; break; }
    // }

    // for (double theta = PI_3; theta >= 0.0; theta -= step)
    // {
    //     if (GetJ(theta) >= threshold) { theta_end = theta; break; }
    // }
    h_start = 141.0;
    h_end = 156.0;
    // h_start = GetHByTheta(theta_start);
    // h_end   = GetHByTheta(theta_end);
}

/* 函数：用中心差分估算雅可比导数；FIVE2 模式使用。 */
double LEG_MOTOR::FIVE2GetJPrime(double theta)
{
    const double step = 1e-6;
    return (GetJ(theta + step) - GetJ(theta - step)) / (2.0 * step);
}

/* 函数：梯形高度规划初始化。 */
void LEG_MOTOR::TInitThetaProfile()
{
    double h_start, h_end;
    FindConstHeights(h_start, h_end);

    double s_acc   = h_start;
    double s_const = h_end - h_start;
    double s_dec   = TOTAL_H - h_end;

    profile_.h_start_const = h_start;
    profile_.h_end_const   = h_end;
    profile_.t_acc   = 2.0 * s_acc / GetPlateMaxVel();
    profile_.t_const = s_const / GetPlateMaxVel();
    profile_.t_dec   = 2.0 * s_dec / GetPlateMaxVel();
    profile_.a_acc   = GetPlateMaxVel() / profile_.t_acc;
    profile_.a_dec   = GetPlateMaxVel() / profile_.t_dec;

    /* 清零本模式不使用的角度域字段，避免混用时读到旧值。 */
    profile_.t_total = 0.0;
    profile_.acc_c0 = profile_.acc_c1 = profile_.acc_c2 = 0.0;
    profile_.dec_c0 = profile_.dec_c1 = profile_.dec_c2 = 0.0;
}
void LEG_MOTOR::SinInit()
{
    double h_start, h_end;
    FindConstHeights(h_start, h_end);
    double s_acc   = GetRevsByH(h_start);
    double s_const = GetRevsByH(h_end) - GetRevsByH(h_start);
    double s_dec   = GetRevsByH(TOTAL_H) - GetRevsByH(h_end);

    profile_.h_start_const = h_start;
    profile_.h_end_const   = h_end;
    double theta = GetRevsByH(profile_.h_start_const) * PI_3;
    double theta2 = GetRevsByH(profile_.h_end_const) * PI_3;
    double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
    double j2 = GetJ(theta2); if (j2 < 1e-6) j2 = 1e-6;
    double v_motor = (GetPlateMaxVel() / (j * PI_3));
    double v_motor2 = (GetPlateMaxVel() / (j2 * PI_3));
    profile_.t_acc = PI_2 * s_acc / v_motor;
    profile_.t_const = ( - h_start + h_end) / GetPlateMaxVel();
    profile_.t_dec = 2 * s_dec / v_motor2;
    profile_.t_total = profile_.t_acc + profile_.t_const + profile_.t_dec;
    profile_.vel = v_motor;
    profile_.vel2 = v_motor2;
    profile_.x1 = v_motor / s_acc;
    profile_.x2 = PI / profile_.t_dec;

    profile_.acc_c0 = profile_.acc_c1 = profile_.acc_c2 = 0.0;
    profile_.dec_c0 = profile_.dec_c1 = profile_.dec_c2 = 0.0;
}

// void LEG_MOTOR::MiInit()
// {
//     double h_start, h_end;
//     double mi = 0.35;
//     FindConstHeights(h_start, h_end);
//     double s_acc   = GetRevsByH(h_start);
//     double s_const = GetRevsByH(h_end) - GetRevsByH(h_start);
//     double s_dec   = GetRevsByH(TOTAL_H) - GetRevsByH(h_end);

//     profile_.h_start_const = h_start;
//     profile_.h_end_const   = h_end;
//     double theta = GetRevsByH(profile_.h_start_const) * PI_3;
//     double theta2 = GetRevsByH(profile_.h_end_const) * PI_3;
//     double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
//     double j2 = GetJ(theta2); if (j2 < 1e-6) j2 = 1e-6;
//     double v_motor = (GetPlateMaxVel() / (j * PI_3));
//     double v_motor2 = (GetPlateMaxVel() / (j2 * PI_3));

//     profile_.t_acc = (mi + 1) * s_acc  / v_motor;
//     profile_.t_const = ( - h_start + h_end) / GetPlateMaxVel();
//     profile_.t_dec = 2 * s_dec / v_motor2;
//     profile_.t_total = profile_.t_acc + profile_.t_const + profile_.t_dec;
//     profile_.vel = v_motor;
//     profile_.vel2 = v_motor2;
//     profile_.x1 = mi;
//     profile_.x2 = PI / profile_.t_dec;

//     profile_.acc_c0 = profile_.acc_c1 = profile_.acc_c2 = 0.0;
//     profile_.dec_c0 = profile_.dec_c1 = profile_.dec_c2 = 0.0;
// }

void LEG_MOTOR::MiInit(float s0)
{
    double h_start, h_end;
    double mi = 0.35;
    FindConstHeights(h_start, h_end);
    double s_acc   = GetRevsByH(h_start) - s0;
    double s_const = GetRevsByH(h_end) - GetRevsByH(h_start);
    double s_dec   = GetRevsByH(TOTAL_H) - GetRevsByH(h_end);

    profile_.h_start_const = h_start;
    profile_.h_end_const   = h_end;
    double theta = GetRevsByH(profile_.h_start_const) * PI_3;
    double theta2 = GetRevsByH(profile_.h_end_const) * PI_3;
    double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
    double j2 = GetJ(theta2); if (j2 < 1e-6) j2 = 1e-6;
    double v_motor = (GetPlateMaxVel() / (j * PI_3));
    double v_motor2 = (GetPlateMaxVel() / (j2 * PI_3));

    profile_.t_acc = (mi + 1) * s_acc  / v_motor;
    profile_.t_const = ( - h_start + h_end) / GetPlateMaxVel();
    profile_.t_dec = 2 * s_dec / v_motor2;
    profile_.t_total = profile_.t_acc + profile_.t_const + profile_.t_dec;
    profile_.vel = v_motor;
    profile_.vel2 = v_motor2;
    profile_.x1 = mi;
    profile_.x2 = PI / profile_.t_dec;
    profile_.s0 = s0;

    profile_.acc_c0 = profile_.acc_c1 = profile_.acc_c2 = 0.0;
    profile_.dec_c0 = profile_.dec_c1 = profile_.dec_c2 = 0.0;
}

/* 函数：T2 初始化——加速和减速段为严格电机域匀加速，匀速段为高度匀速。
 * 时间由位移反解，保证位置和速度完美无缝衔接。 */
void LEG_MOTOR::T2InitThetaProfile()
{
    double h_start, h_end;
    FindConstHeights(h_start, h_end);

    profile_.h_start_const = h_start;
    profile_.h_end_const   = h_end;

    double theta0 = GetRevsByH(0.0)     * PI_3;
    double theta1 = GetRevsByH(h_start) * PI_3;
    double theta2 = GetRevsByH(h_end)   * PI_3;
    double theta3 = GetRevsByH(TOTAL_H) * PI_3;

    /* 1. 反解匀速段两端，电机对应的实际角速度 (rad/s) */
    double j1 = GetJ(theta1); if (j1 < 1e-6) j1 = 1e-6;
    double j2 = GetJ(theta2); if (j2 < 1e-6) j2 = 1e-6;
    double w1 = GetPlateMaxVel() / j1;   
    double w2 = GetPlateMaxVel() / j2;   

    /* 2. 根据电机匀加速/匀减速位移公式，反解所需的时间 
     * 加速段: (theta1 - theta0) = 0.5 * w1 * t_acc  => t_acc = 2*d_theta/w1
     * 减速段: (theta3 - theta2) = 0.5 * w2 * t_dec  => t_dec = 2*d_theta/w2 */
    profile_.t_acc   = (w1 > 1e-6) ? 2.0 * (theta1 - theta0) / w1 : 0.0;
    profile_.t_const = (h_end - h_start) / GetPlateMaxVel();
    profile_.t_dec   = (w2 > 1e-6) ? 2.0 * (theta3 - theta2) / w2 : 0.0;
    profile_.t_total = profile_.t_acc + profile_.t_const + profile_.t_dec;

    /* 3. 计算加速段系数 (纯二次，没有三次及以上) */
    profile_.a_acc = (profile_.t_acc > 1e-9) ? (w1 / profile_.t_acc) : 0.0;
    profile_.acc_c0 = theta0;
    profile_.acc_c1 = 0.0;
    profile_.acc_c2 = 0.5 * profile_.a_acc;

    /* 4. 计算减速段系数 */
    profile_.a_dec = (profile_.t_dec > 1e-9) ? (w2 / profile_.t_dec) : 0.0;
    profile_.dec_c0 = theta2;
    profile_.dec_c1 = w2;
    profile_.dec_c2 = -0.5 * profile_.a_dec;
}


/* 函数：五次高度规划初始化。 */
void LEG_MOTOR::FIVE1InitThetaProfile()
{
    double h_start, h_end;
    FindConstHeights(h_start, h_end);

    double s_acc   = h_start;
    double s_const = h_end - h_start;
    double s_dec   = TOTAL_H - h_end;

    profile_.h_start_const = h_start;
    profile_.h_end_const   = h_end;
    profile_.t_acc   = 2.0 * s_acc / GetPlateMaxVel();
    profile_.t_const = s_const / GetPlateMaxVel();
    profile_.t_dec   = 2.0 * s_dec / GetPlateMaxVel();
    profile_.a_acc   = GetPlateMaxVel() / profile_.t_acc;
    profile_.a_dec   = GetPlateMaxVel() / profile_.t_dec;

    double t_acc = profile_.t_acc;
    profile_.acc_c3 = 10.0 * s_acc / pow(t_acc, 3.0)
                    -  4.0 * GetPlateMaxVel() / pow(t_acc, 2.0);
    profile_.acc_c4 = -15.0 * s_acc / pow(t_acc, 4.0)
                    +  7.0 * GetPlateMaxVel() / pow(t_acc, 3.0);
    profile_.acc_c5 = 6.0 * s_acc / pow(t_acc, 5.0)
                    - 3.0 * GetPlateMaxVel() / pow(t_acc, 4.0);

    double t_dec = profile_.t_dec;
    profile_.dec_c3 = 10.0 * s_dec / pow(t_dec, 3.0)
                    -  6.0 * GetPlateMaxVel() / pow(t_dec, 2.0);
    profile_.dec_c4 = -15.0 * s_dec / pow(t_dec, 4.0)
                    +  8.0 * GetPlateMaxVel() / pow(t_dec, 3.0);
    profile_.dec_c5 = 6.0 * s_dec / pow(t_dec, 5.0)
                    - 3.0 * GetPlateMaxVel() / pow(t_dec, 4.0);

    /* 清零本模式不使用的角度域字段。 */
    profile_.t_total = 0.0;
    profile_.acc_c0 = profile_.acc_c1 = profile_.acc_c2 = 0.0;
    profile_.dec_c0 = profile_.dec_c1 = profile_.dec_c2 = 0.0;
}

/* 函数：五次角度规划初始化。 */
void LEG_MOTOR::FIVE2InitThetaProfile()
{
    double h_start, h_end;
    FindConstHeights(h_start, h_end);

    profile_.h_start_const = h_start;
    profile_.t_acc   = 2.0 * h_start / GetPlateMaxVel();
    profile_.t_const = (h_end - h_start) / GetPlateMaxVel();
    profile_.t_dec   = 2.0 * (TOTAL_H - h_end) / GetPlateMaxVel();
    profile_.t_total = profile_.t_acc + profile_.t_const + profile_.t_dec;

    double theta0 = GetRevsByH(0.0)     * PI_3;
    double theta1 = GetRevsByH(h_start) * PI_3;
    double theta2 = GetRevsByH(h_end)   * PI_3;
    double theta3 = GetRevsByH(TOTAL_H) * PI_3;

    double t_acc = profile_.t_acc;
    double j1      = GetJ(theta1);
    double j1_prime = FIVE2GetJPrime(theta1);
    double v1 = GetPlateMaxVel() / j1;
    double a1 = -GetPlateMaxVel() * GetPlateMaxVel() * j1_prime / (j1 * j1 * j1);
    double d_theta = theta1 - theta0;

    profile_.acc_c0 = theta0;
    profile_.acc_c1 = 0.0;
    profile_.acc_c2 = 0.0;
    BASE_MOTOR::Solve5thCoeffs(d_theta, v1, a1, t_acc,
                               profile_.acc_c3, profile_.acc_c4, profile_.acc_c5);

    double t_dec = profile_.t_dec;
    double j2      = GetJ(theta2);
    double j2_prime = FIVE2GetJPrime(theta2);
    double v2 = GetPlateMaxVel() / j2;
    double a2 = -GetPlateMaxVel() * GetPlateMaxVel() * j2_prime / (j2 * j2 * j2);

    profile_.dec_c0 = theta2;
    profile_.dec_c1 = v2;
    profile_.dec_c2 = 0.5 * a2;

    d_theta = theta3 - (theta2 + v2 * t_dec + 0.5 * a2 * t_dec * t_dec);
    double v1_prime = -(v2 + a2 * t_dec);
    double a1_prime = -a2;
    BASE_MOTOR::Solve5thCoeffs(d_theta, v1_prime, a1_prime, t_dec,
                               profile_.dec_c3, profile_.dec_c4, profile_.dec_c5);

    /* 清零本模式不使用的高度域字段。 */
    profile_.a_acc = 0.0;
    profile_.a_dec = 0.0;
    profile_.h_end_const = 0.0;
}

/* 函数：T 模式计算指定时刻平台高度。 */
double LEG_MOTOR::TGetProfileHeightByT(double t)
{
    if (t <= 0.0) return 0.0;

    if (t <= profile_.t_acc)
        return 0.5 * profile_.a_acc * t * t;

    if (t <= profile_.t_acc + profile_.t_const)
        return profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);

    if (t <= profile_.t_acc + profile_.t_const + profile_.t_dec)
    {
        double tau = t - profile_.t_acc - profile_.t_const;
        return profile_.h_end_const + GetPlateMaxVel() * tau
             - 0.5 * profile_.a_dec * tau * tau;
    }

    return TOTAL_H;
}

/* 函数：FIVE1 模式计算指定时刻平台高度。 */
double LEG_MOTOR::FIVE1GetProfileHeightByT(double t)
{
    if (t <= 0.0) return 0.0;

    if (t <= profile_.t_acc)
        return profile_.acc_c3 * pow(t, 3.0)
             + profile_.acc_c4 * pow(t, 4.0)
             + profile_.acc_c5 * pow(t, 5.0);

    if (t <= profile_.t_acc + profile_.t_const)
        return profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);

    if (t <= profile_.t_acc + profile_.t_const + profile_.t_dec)
    {
        double tau = t - profile_.t_acc - profile_.t_const;
        return profile_.h_end_const + GetPlateMaxVel() * tau
             + profile_.dec_c3 * pow(tau, 3.0)
             + profile_.dec_c4 * pow(tau, 4.0)
             + profile_.dec_c5 * pow(tau, 5.0);
    }

    return TOTAL_H;
}

/* 函数：T 模式计算指定时刻平台速度。 */
double LEG_MOTOR::TGetPlateVelocityByT(double t)
{
    if ((t < 0.0) || (t > profile_.t_acc + profile_.t_const + profile_.t_dec))
        return 0.0;

    if (t <= profile_.t_acc)
        return profile_.a_acc * t;

    if (t <= profile_.t_acc + profile_.t_const)
        return GetPlateMaxVel();

    double tau = t - profile_.t_acc - profile_.t_const;
    return GetPlateMaxVel() - profile_.a_dec * tau;
}

/* 函数：FIVE1 模式计算指定时刻平台速度。 */
double LEG_MOTOR::FIVE1GetPlateVelocityByT(double t)
{
    if ((t < 0.0) || (t > profile_.t_acc + profile_.t_const + profile_.t_dec))
        return 0.0;

    if (t <= profile_.t_acc)
        return 3.0 * profile_.acc_c3 * t * t
             + 4.0 * profile_.acc_c4 * t * t * t
             + 5.0 * profile_.acc_c5 * t * t * t * t;

    if (t <= profile_.t_acc + profile_.t_const)
        return GetPlateMaxVel();

    double tau = t - profile_.t_acc - profile_.t_const;
    return GetPlateMaxVel()
         + 3.0 * profile_.dec_c3 * tau * tau
         + 4.0 * profile_.dec_c4 * tau * tau * tau
         + 5.0 * profile_.dec_c5 * tau * tau * tau * tau;
}
/*三角*/
float LEG_MOTOR::SinGetMotorRevsByT(double t)
{
    
    if (t <= 0.0) return static_cast<float>(profile_.acc_c0 / PI_3);
    if (t > profile_.t_total + 1)
        return ReturnMotorPosByT(t - profile_.t_total - 1);
    if (t > profile_.t_total && t <= (profile_.t_total + 1)) return static_cast<float>(GetRevsByH(TOTAL_H));
    if (t <= profile_.t_acc)
    {
        
        return static_cast<float>( profile_.vel / profile_.x1) * (1 - cos(profile_.x1 * t));
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        return static_cast<float>(GetRevsByH(h));
    }
    if (t <= profile_.t_total)
    {
        return static_cast<float>(( (t - profile_.t_acc - profile_.t_const) * profile_.vel2 / 2 + (profile_.vel2 / profile_.x2 / 2) * cos(profile_.x2 * fabs(t - profile_.t_acc - profile_.t_const - profile_.t_dec / 2))) + GetRevsByH(profile_.h_end_const));
    } 
    return 0.0f;
}
float LEG_MOTOR::MiGetMotorRevsByT(double t)
{
    
    if (t <= 0.0) return static_cast<float>(profile_.acc_c0 / PI_3);
    if (t > profile_.t_total + 1)
        return ReturnMotorPosByT(t - profile_.t_total - 1);
    if (t > profile_.t_total && t <= (profile_.t_total + 1)) return static_cast<float>(GetRevsByH(TOTAL_H));

    if (t <= profile_.t_acc)
    {
         return static_cast<float>((std::pow((t ), profile_.x1 + 1.0)) / ( profile_.x1 + 1.0 ) * profile_.vel / (std::pow(profile_.t_acc, profile_.x1)) + profile_.s0);   // t^(p+1)
        // return static_cast<float>( profile_.vel / profile_.x1) * (1 - cos(profile_.x1 * t));
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        return static_cast<float>(GetRevsByH(h));
    }
    if (t <= profile_.t_total)
    {
        return static_cast<float>(( (t - profile_.t_acc - profile_.t_const) * profile_.vel2 / 2 + (profile_.vel2 / profile_.x2 / 2) * cos(profile_.x2 * fabs(t - profile_.t_acc - profile_.t_const - profile_.t_dec / 2))) + GetRevsByH(profile_.h_end_const));
    } 
    return 0.0f;
}
/* 函数：T 模式返回指定时刻电机目标圈数（float）。 */
float LEG_MOTOR::TGetMotorRevsByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorPosByT(t - total_time);
    double h = ClampHeight(TGetProfileHeightByT(t));
    return static_cast<float>(GetRevsByH(h));
}
/* 函数：T2 模式返回指定时刻电机目标圈数（float）。 */
/* 圈数：加速段电机二次，匀速段高度线性，减速段电机二次 */
// float LEG_MOTOR::T2GetMotorRevsByT(double t)
// {
//     if (t <= 0.0) return static_cast<float>(profile_.acc_c0 / PI_3);
//     if (t > profile_.t_total + 1)
//         return ReturnMotorPosByT(t - profile_.t_total - 1);
//     if (t <= 0.0 || (t > profile_.t_total && t <= (profile_.t_total + 1))) return static_cast<float>(GetRevsByH(TOTAL_H));
//     if (t <= profile_.t_acc)
//     {
//         double theta = profile_.acc_c0 + profile_.acc_c2 * t * t;
//         return static_cast<float>(theta / PI_3);
//     }
//     if (t <= profile_.t_acc + profile_.t_const)
//     {
//         double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
//         if (h > profile_.h_end_const) h = profile_.h_end_const;
//         return static_cast<float>(GetRevsByH(h));
//     }
//     if (t <= profile_.t_total)
//     {
//         double tau = t - profile_.t_acc - profile_.t_const;
//         double theta = profile_.dec_c0 + profile_.dec_c1 * tau + profile_.dec_c2 * tau * tau;
//         return static_cast<float>(theta / PI_3);
//     }

//     return static_cast<float>(GetRevsByH(TOTAL_H));
// }
float LEG_MOTOR::T2GetMotorRevsByT(double t)
{
    if (t <= 0.0) return static_cast<float>(profile_.acc_c0 / PI_3);
    if (t > profile_.t_total + 1)
        return ReturnMotorPosByT(t - profile_.t_total - 1);
    if (t > profile_.t_total && t <= (profile_.t_total + 1)) return static_cast<float>(GetRevsByH(TOTAL_H));

    // ---------- 加速段：与速度公式严格对应的两段 ----------
    const double t1 = profile_.t_acc / 2.25;   // 与速度代码分段点一致

    if (t <= t1)
    {
        // 段①: ω = 2·1.35·acc_c2·t  →  θ = acc_c0 + 1.35·acc_c2·t²
        double theta = profile_.acc_c0 + 1.80 * profile_.acc_c2 * t * t;
        return static_cast<float>(theta / PI_3);
    }
    if (t <= profile_.t_acc)
    {
        // 段②: ω = k1·t1 + k2·(t - t1)，k1 = 2·1.35·acc_c2，k2 = 2·0.841·acc_c2
        const double k1 = 2.0 * 1.80 * profile_.acc_c2;
        const double k2 = 2.0 * 0.679 * profile_.acc_c2;

        double theta_t1 = profile_.acc_c0 + 1.80 * profile_.acc_c2 * t1 * t1;
        double theta = theta_t1
                     + k1 * t1 * (t - t1)
                     + 0.5 * k2 * (t - t1) * (t - t1);
        return static_cast<float>(theta / PI_3);
    }
    // ------------------------------------------------------

    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        return static_cast<float>(GetRevsByH(h));
    }
    if (t <= profile_.t_total)
    {
        double tau = t - profile_.t_acc - profile_.t_const;
        double theta = profile_.dec_c0 + profile_.dec_c1 * tau + profile_.dec_c2 * tau * tau;
        return static_cast<float>(theta / PI_3);
    }

    return static_cast<float>(GetRevsByH(TOTAL_H));
}
/* 函数：FIVE1 模式返回指定时刻电机目标圈数（float）。 */
float LEG_MOTOR::FIVE1GetMotorRevsByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorPosByT(t - total_time);
    double h = ClampHeight(FIVE1GetProfileHeightByT(t));
    return static_cast<float>(GetRevsByH(h));
}

/* 函数：FIVE2 模式返回指定时刻电机目标圈数（float）。 */
float LEG_MOTOR::FIVE2GetMotorRevsByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorPosByT(t - total_time);
    double theta_rad;
    if (t <= profile_.t_acc)
    {
        double tau = t;
        theta_rad = profile_.acc_c0
                  + profile_.acc_c1 * tau
                  + profile_.acc_c2 * tau * tau
                  + profile_.acc_c3 * tau * tau * tau
                  + profile_.acc_c4 * pow(tau, 4.0)
                  + profile_.acc_c5 * pow(tau, 5.0);
    }
    else if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > TOTAL_H) h = TOTAL_H;
        return static_cast<float>(GetRevsByH(h));
    }
    else if (t <= profile_.t_total)
    {
        double tau = t - profile_.t_acc - profile_.t_const;
        theta_rad = profile_.dec_c0
                  + profile_.dec_c1 * tau
                  + profile_.dec_c2 * tau * tau
                  + profile_.dec_c3 * tau * tau * tau
                  + profile_.dec_c4 * pow(tau, 4.0)
                  + profile_.dec_c5 * pow(tau, 5.0);
    }
    else
    {
        return static_cast<float>(GetRevsByH(TOTAL_H));
    }

    return static_cast<float>(theta_rad / PI_3);
}

/* 函数：T 模式返回指定时刻电机目标速度（float）。 */
float LEG_MOTOR::TGetMotorVelByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorVelByT(t - total_time);
    double plate_velocity = TGetPlateVelocityByT(t);
    if (plate_velocity <= 0.0) return 0.0f;

    double h = ClampHeight(TGetProfileHeightByT(t));
    double theta = GetRevsByH(h) * PI_3;
    double j = GetJ(theta);
    if (j < 1e-6) j = 1e-6;
    return static_cast<float>(plate_velocity / (j * PI_3));
}
float LEG_MOTOR::SinGetMotorVelByT(double t)
{

    if (t <= 0.0) return 0.0f;
    if (t > profile_.t_total + 1)
        return ReturnMotorVelByT(t - profile_.t_total - 1);
    if (t > profile_.t_total && t <= (profile_.t_total + 1)) return 0.0f;
    if (t <= profile_.t_acc)
    {
        
        return static_cast<float>( profile_.vel * sin(profile_.x1 * t));
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        double theta = GetRevsByH(h) * PI_3;
        double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
        return static_cast<float>(GetPlateMaxVel() / (j * PI_3));
    }
    if (t <= profile_.t_total)
    {
        return static_cast<float>(- profile_.vel2 / 2 * sin(profile_.x2 *(t - profile_.t_acc - profile_.t_const - profile_.t_dec / 2)) + profile_.vel2 / 2);
    } 
    return 0.0f;
}

float LEG_MOTOR::MiGetMotorVelByT(double t)
{

    if (t <= 0.0) return 0.0f;
    if (t > profile_.t_total + 1)
        return ReturnMotorVelByT(t - profile_.t_total - 1);
    if (t > profile_.t_total && t <= (profile_.t_total + 1)) return 0.0f;
    if (t <= profile_.t_acc)
    {
        
        return static_cast<float>( profile_.vel * std::pow((t / profile_.t_acc), profile_.x1));
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        double theta = GetRevsByH(h) * PI_3;
        double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
        return static_cast<float>(GetPlateMaxVel() / (j * PI_3));
    }
    if (t <= profile_.t_total)
    {
        return static_cast<float>(- profile_.vel2 / 2 * sin(profile_.x2 *(t - profile_.t_acc - profile_.t_const - profile_.t_dec / 2)) + profile_.vel2 / 2);
    } 
    return 0.0f;
}
/* 速度：加速段直线（匀加速），匀速段随 J 波动，减速段直线（匀减速） */
float LEG_MOTOR::T2GetMotorVelByT(double t)
{
    if (t > (profile_.t_total + 1))
        return ReturnMotorVelByT(t - profile_.t_total - 1);
    if (t <= 0.0 || (t > profile_.t_total && t <= (profile_.t_total + 1))) return 0.0f;

    // if (t <= profile_.t_acc)
    // {
    //     double omega = 2.0 * profile_.acc_c2 * t;   /* 严格直线 */
    //     return static_cast<float>(omega / PI_3);
    // }

    if (t <= (profile_.t_acc / 2.25))
    {
        double omega = 2.0 * 1.80 * profile_.acc_c2 * t;   /* 严格直线 */
        return static_cast<float>(omega / PI_3);
    }
    if (t >= (profile_.t_acc / 2.25) && t <= profile_.t_acc)
    {
        double omega = 2.0 * 1.80 * profile_.acc_c2 * (profile_.t_acc / 2.25) + 2 * 0.679 * profile_.acc_c2 * (t - profile_.t_acc / 2.25);   /* 严格直线 */
        return static_cast<float>(omega / PI_3);
    }
   

    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        if (h > profile_.h_end_const) h = profile_.h_end_const;
        double theta = GetRevsByH(h) * PI_3;
        double j = GetJ(theta); if (j < 1e-6) j = 1e-6;
        return static_cast<float>(GetPlateMaxVel() / (j * PI_3));
    }
    double tau = t - profile_.t_acc - profile_.t_const;
    double omega = profile_.dec_c1 + 2.0 * profile_.dec_c2 * tau;
    if (omega < 0.0) omega = 0.0;
    return static_cast<float>(omega / PI_3);
}
/* 函数：FIVE1 模式返回指定时刻电机目标速度（float）。 */
float LEG_MOTOR::FIVE1GetMotorVelByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorVelByT(t - total_time);
    double plate_velocity = FIVE1GetPlateVelocityByT(t);
    if (plate_velocity <= 0.0) return 0.0f;

    double h = ClampHeight(FIVE1GetProfileHeightByT(t));
    double theta = GetRevsByH(h) * PI_3;
    double j = GetJ(theta);
    if (j < 1e-6) j = 1e-6;
    return static_cast<float>(plate_velocity / (j * PI_3));
}

/* 函数：FIVE2 模式返回指定时刻电机目标速度（float）。 */
float LEG_MOTOR::FIVE2GetMotorVelByT(double t)
{
    const double total_time = profile_.t_acc + profile_.t_const + profile_.t_dec;
    if (t > total_time)
        return ReturnMotorVelByT(t - total_time);
    if ((t <= 0.0) || (t > profile_.t_total)) return 0.0f;

    if (t <= profile_.t_acc)
    {
        double tau = t;
        return static_cast<float>((profile_.acc_c1
              + 2.0 * profile_.acc_c2 * tau
              + 3.0 * profile_.acc_c3 * tau * tau
              + 4.0 * profile_.acc_c4 * pow(tau, 3.0)
              + 5.0 * profile_.acc_c5 * pow(tau, 4.0)) / PI_3);
    }

    if (t <= profile_.t_acc + profile_.t_const)
    {
        double h = profile_.h_start_const + GetPlateMaxVel() * (t - profile_.t_acc);
        double theta = GetRevsByH(h) * PI_3;
        return static_cast<float>(GetPlateMaxVel() / (GetJ(theta) * PI_3));
    }

    double tau = t - profile_.t_acc - profile_.t_const;
    return static_cast<float>((profile_.dec_c1
          + 2.0 * profile_.dec_c2 * tau
          + 3.0 * profile_.dec_c3 * tau * tau
          + 4.0 * profile_.dec_c4 * pow(tau, 3.0)
          + 5.0 * profile_.dec_c5 * pow(tau, 4.0)) / PI_3);
}
float LEG_MOTOR::PartPara(double t, double para1 ,double para2, double para3,double para4,double para5)
{
    if (t > profile_.t_total + 1)
        return para5;
    if (t <= 0.0 || (t > profile_.t_total && t <= profile_.t_total + 1)) return para4;

    if (t <= profile_.t_acc)
    {
        return para1;
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        return para2;
    }
    else
    {
        return para3;
    }  
}
float LEG_MOTOR::PartPara2(double t, double para1 ,double para2, double para3,double para4,double para5 ,double para6 ,double para7)
{
    if (t > profile_.t_total + 1)
        return para5;
    if (t <= 0.0 || (t > profile_.t_total && t <= profile_.t_total + 1)) return para4;

    if (t <= (1.0/3.0 * profile_.t_acc))
    {
        return para1;
    }
    
    if (t <= (2.0/3.0 * profile_.t_acc) && t >= (1.0/3.0 * profile_.t_acc))
    {
        return ((-t+(2.0/3.0 * profile_.t_acc)) / (1.0/3.0 * profile_.t_acc) * 0.27 + 1) * para6;
    }
    if (t <= profile_.t_acc && t >= (2.0/3.0 * profile_.t_acc))
    {
        return para7;
    }
    if (t <= profile_.t_acc + profile_.t_const)
    {
        return para2;
    }
    else
    {
        return para3;
    }  
    return 0;
}


// float LEG_MOTOR::PartKp(double t, double kp1, double kp2, double kp3)
// {

// }
// float LEG_MOTOR::PartKi(double t, double ki1, double ki2, double ki3)
// {

// }
void LEG_MOTOR::SetPlateMaxVel(double vel)
{
   vplatemax = vel;
}

void LEG::SetPlateMaxVel(double vel)
{
    LegOne.SetPlateMaxVel(vel);
    LegTwo.SetPlateMaxVel(vel);
    LegThree.SetPlateMaxVel(vel);
    LegFour.SetPlateMaxVel(vel);
    LegNight.SetPlateMaxVel(vel);
}
double LEG_MOTOR::GetPlateMaxVel(void) const
{
    return vplatemax;
}

float LEG_MOTOR::GetVelToGoToTarPos(double tar_pos, double totol_time, double time_now)
{
    return static_cast<float>(tar_pos / 2 / PI * totol_time) * sin(PI * time_now / totol_time);
}
float LEG_MOTOR::GetRevsToGoToTarPos(double tar_pos, double totol_time, double time_now)
{
    return static_cast<float>(tar_pos / 2 ) *(1 - cos(PI * time_now / totol_time)) ;
}


void LEG_MOTOR::SetDeltaAndStartTime(float delta, float time)
{
    deltasafe = delta;
    profile_.t_start = time;

}
float LEG_MOTOR::GetDelta(void)
{
    return deltasafe;
}
float LEG_MOTOR::GetDDelta(void)
{
    if (profile_.t_start <= 0)
    {
        return 0;
    }
    return GetDelta() / profile_.t_start;
}
