/*
 * 雷达与 PPS、行程开关之间的二维位姿校正实现。
 */

#include "action_planner/action_planner_node.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>

namespace
{

// 坐标校正状态仅供本文件中的校正函数共享。
Matrix3f T_corr = Matrix3f::Identity();
Matrix2f R_corr = Matrix2f::Identity();
Matrix3f T_corr_switch = Matrix3f::Identity();
Matrix2f R_corr_switch = Matrix2f::Identity();
bool is_corr_inited = false;

// 根据 x、y 和偏航角（度）构造二维齐次变换矩阵。
Matrix3f buildTransform2D(double x, double y, double yaw_deg)
{
    float yaw_rad = deg2rad(static_cast<float>(yaw_deg));
    float c = cosf(yaw_rad);
    float s = sinf(yaw_rad);

    Matrix3f T;
    T << c, -s, static_cast<float>(x),
         s,  c, static_cast<float>(y),
         0.0f, 0.0f, 1.0f;
    return T;
}

}  // namespace

// 使用一组 PPS 和雷达位姿初始化雷达参考坐标系。
void correctWithLidar(float pps_x, float pps_y, float pps_yaw,
                      float lidar_x, float lidar_y, float lidar_yaw)
{
    Matrix3f T_pps = buildTransform2D(pps_x, pps_y, pps_yaw);
    Matrix3f T_lidar = buildTransform2D(lidar_x, lidar_y, lidar_yaw);

    T_corr = T_lidar * T_pps.inverse();
    R_corr = T_corr.block<2, 2>(0, 0);
    is_corr_inited = true;
}

// 使用行程开关和雷达位姿更新雷达到行程开关的校正矩阵。
void correctWithSwitch(float lidar_x, float lidar_y, float lidar_yaw,
                       float switch_x, float switch_y, float switch_yaw)
{
    Matrix3f T_switch = buildTransform2D(switch_x, switch_y, switch_yaw);
    Matrix3f T_lidar = buildTransform2D(lidar_x, lidar_y, lidar_yaw);

    T_corr_switch = T_lidar * T_switch.inverse();
    R_corr_switch = T_corr_switch.block<2, 2>(0, 0);
    is_corr_inited = true;
}

// 根据行程开关数据校正雷达位姿；参数沿用原有约定。
void correctLidar(float trueX, float trueY, float trueYaw)
{
    // left_ok_time 单位是 0.1 ms；时间统一到 0.1 ms 周期。
    int true_time = static_cast<int>(
        static_cast<int64_t>(rclcpp::Clock().now().nanoseconds()) / 1e6) % 200;
    int lidar_time = plannerNode->lidar_time % 200;
    float time_diff = static_cast<float>(true_time - lidar_time);
    if (time_diff < 0.0f) {
        time_diff += 200.0f;
    }

    // 速度补偿当前暂时关闭。
    float this_vx = 0.0f;
    float this_vy = 0.0f;
    float this_omega = 0.0f;
    float lidar_x = time_diff * this_vx + plannerNode->nowPos.lidar_x;
    float lidar_y = time_diff * this_vy + plannerNode->nowPos.lidar_y;
    float lidar_yaw = time_diff * this_omega + plannerNode->nowPos.lidar_yaw;
    float corr_x = plannerNode->nowPos.x + time_diff * this_vx;
    float corr_y = plannerNode->nowPos.y + time_diff * this_vy;
    float corr_yaw = plannerNode->nowPos.yaw + time_diff * this_omega;

    bool correct_x = fabs(trueX) > 10.0f;
    bool correct_y = trueY > 0.0f;
    bool correct_yaw = fabs(trueYaw) < 360.0f;
    if (correct_x) corr_x = trueX;
    if (correct_y) corr_y = trueY;
    if (correct_yaw) corr_yaw = trueYaw;

    if ((correct_x && fabs(lidar_x - corr_x) >= 500.0f) ||
        (correct_y && fabs(lidar_y - corr_y) >= 500.0f)) {
        return;
    }

    plannerNode->nowPos.x = corr_x;
    plannerNode->nowPos.y = corr_y;
    plannerNode->nowPos.yaw = corr_yaw;

    correctWithSwitch(lidar_x, lidar_y, lidar_yaw, corr_x, corr_y, corr_yaw);
    float test_x;
    float test_y;
    float test_yaw;
    LidarToSwitchCorrected(lidar_x, lidar_y, lidar_yaw, test_x, test_y, test_yaw);
    LidarToSwitchCorrected(plannerNode->nowPos.lidar_x, plannerNode->nowPos.lidar_y,
                           plannerNode->nowPos.lidar_yaw, test_x, test_y, test_yaw);
}

// 将雷达位姿转换到行程开关坐标系。
void LidarToSwitchCorrected(float lidar_x, float lidar_y, float lidar_yaw,
                            float &switch_x, float &switch_y, float &switch_yaw)
{
    if (!is_corr_inited) {
        std::cerr << "Error: correction matrix not initialized!" << std::endl;
        return;
    }

    Matrix3f T_lidar = buildTransform2D(lidar_x, lidar_y, lidar_yaw);
    Matrix3f T_out = T_corr_switch.inverse() * T_lidar;
    switch_x = T_out(0, 2);
    switch_y = T_out(1, 2);

    float yaw_rad = atan2f(T_out(1, 0), T_out(0, 0));
    switch_yaw = normalize_angle_deg(rad2deg(yaw_rad));
}
