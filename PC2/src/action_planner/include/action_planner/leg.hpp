#ifndef _LEG_HPP_
#define _LEG_HPP_

#include "stdint.h"
#include "action_planner/motor.hpp"
#include "action_planner/action_planner_node.hpp"
#include <vector>
#include <cstdio>
#include <fstream>

#ifndef GearDown2
#define GearDown2 (4.244)
#endif


class LEG_MOTOR : public BASE_MOTOR
{
public:
    float SpeedAdjust(float adjust);
    float vel_limit;

    /* 规划参数：同一时刻只有一套规划活跃，T/FIVE1/FIVE2 共用本结构体。
     * - T / FIVE1：使用高度域字段 a_acc、a_dec、h_start_const、h_end_const，
     *              加速/减速段只用多项式 c3~c5；
     * - FIVE2：使用角度域字段 t_total，加速/减速段使用多项式 c0~c5，
     *          不使用 a_acc、a_dec、h_end_const。
     */
    struct PlanProfile
    {
        
        /* 加速/匀速/减速段时长（s）；t_total 仅 FIVE2 使用 */

        double t_start, t_acc, t_const, t_dec, t_total;

        /* 高度域（T / FIVE1）：加减速度参数、匀速段起止高度（mm） */
        double a_acc, a_dec;
        double h_start_const, h_end_const;

        /* 加速段多项式系数：θ(τ)=c0+c1τ+c2τ²+c3τ³+c4τ⁴+c5τ⁵
         * T / FIVE1 只用 c3~c5；FIVE2 用 c0~c5 */
        double acc_c0, acc_c1, acc_c2, acc_c3, acc_c4, acc_c5;

        /* 减速段多项式系数：θ(τ)=c0+c1τ+c2τ²+c3τ³+c4τ⁴+c5τ⁵
         * T / FIVE1 只用 c3~c5；FIVE2 用 c0~c5 */
        double dec_c0, dec_c1, dec_c2, dec_c3, dec_c4, dec_c5;
        /*电机三角函数规划参数*/
        double vel, vel2, x1, x2, s0;//电机速度，加速段系数，减速段系数

    };

public:
    LEG_MOTOR() : BASE_MOTOR(), vplatemax(0.0), profile_() {}

    void SetPlateMaxVel(double vel);

    double GetPlateMaxVel(void) const;

    /* 几何/运动学工具接口（公有） */
    static void SetTravelAngleDeg(double angle_deg);
    static double GetHByTheta(double theta);   // 由机构角度计算平台高度
    static double GetRevsByH(double h);        // 由平台高度反解电机圈数
    static double GetJ(double theta);          // 高度对角度的雅可比绝对值

    /* 初始化接口：每次规划开始前调用一次 */
    void TInitThetaProfile();                  // 梯形高度规划初始化
    void T2InitThetaProfile();                  // 梯形高度规划初始化
    void SinInit();
    void MiInit(float s0);
    void SetDeltaAndStartTime(float delta, float time);
    float GetDelta();
    float GetDDelta();



    void FIVE1InitThetaProfile();              // 五次高度规划初始化
    void FIVE2InitThetaProfile();              // 五次角度规划初始化

    /* 电机目标圈数输出（float） */
    float TGetMotorRevsByT(double t);
    float T2GetMotorRevsByT(double t);
    float FIVE1GetMotorRevsByT(double t);
    float FIVE2GetMotorRevsByT(double t);
    float SinGetMotorRevsByT(double t);
    float MiGetMotorRevsByT(double t);

    /* 电机目标速度输出（float） */
    float TGetMotorVelByT(double t);
    float T2GetMotorVelByT(double t);
    float FIVE1GetMotorVelByT(double t);
    float FIVE2GetMotorVelByT(double t);
    float SinGetMotorVelByT(double t);
    float MiGetMotorVelByT(double t);
    /*分段参数*/
    float PartPara(double t, double para1 ,double para2, double para3,double para4,double para5);
    float PartPara2(double t, double para1 ,double para2, double para3,double para4,double para5 ,double para6, double para7);
    float GetVelToGoToTarPos(double tar_pos, double totol_time, double time_now);
    float GetRevsToGoToTarPos(double tar_pos, double totol_time, double time_now);

    // float PartKp(double t, double kp1, double kp2, double kp3);
    // float PartKi(double t, double ki1, double ki2, double ki3);
private:
    /* 机构常量（原 zlr_math.h 宏/常量迁入） */
    static constexpr double PI            = 3.14159265358979323846;
    static constexpr double PI_2          = PI / 2.0;
    static constexpr double PI_3          = PI / 3.0;

    static constexpr double LINK_LENGTH = 210.0;
    static constexpr double OFFSET_RADIUS = 20.0;
    static constexpr double HEIGHT_OFFSET = 59.46128; // 零位高度（mm）
    static constexpr double MOTION_LIMIT_DEG = 84.0; // 单腿叠加偏移后的运动上限
    static double TOTAL_H; // 规划总行程（mm）

    double vplatemax;
    float deltasafe;

    PlanProfile profile_;   // 规划参数（唯一一份）

    /* 内部工具 */
    static double ClampHeight(double h);
    float ReturnMotorPosByT(double t);
    float ReturnMotorVelByT(double t);
    static void   FindConstHeights(double &h_start, double &h_end);

    /* T / FIVE1 内部高度与速度计算 */
    double TGetProfileHeightByT(double t);
    double FIVE1GetProfileHeightByT(double t);
    double TGetPlateVelocityByT(double t);
    double FIVE1GetPlateVelocityByT(double t);

    /* FIVE2 内部雅可比导数 */
    static double FIVE2GetJPrime(double theta);
};


class LEG
{
public:
    LEG_MOTOR LegOne;
    LEG_MOTOR LegTwo;
    LEG_MOTOR LegThree;
    LEG_MOTOR LegFour;
    LEG_MOTOR LegNight;

    LEG() : LegOne(), LegTwo(), LegThree(), LegFour(), LegNight() {}
    void SetAllCtrlMode(int tarctrlmode);
    void SetPlateMaxVel(double vel);
    double GetPlateMaxVel(void) const { return LegOne.GetPlateMaxVel(); }
    static double GetHByTheta(double theta);
    static double GetRevsByH(double h);
    static double GetJ(double theta);
};

extern LEG leg;

#endif
