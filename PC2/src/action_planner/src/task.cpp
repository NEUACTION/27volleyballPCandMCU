/*
 * @Author: 於悦洋 yuyueyang2468@163.com
 * @Date: 2025-11-03 22:04:43
 * @LastEditors: 於悦洋 yuyueyang2468@163.com
 * @LastEditTime: 2026-01-21 11:22:32
 * @FilePath: /ROBOCON2026_base/src/action_planner/src/task.cpp
 * @Description:
 *
 * Copyright (c) 2025 by Action, All Rights Reserved.
 */
#include "action_planner/task.hpp"
#include "action_planner/frecord.hpp"
#include "action_planner/pathfollow.hpp"
#include "action_planner/action_planner_node.hpp"
#include "action_planner/leg.hpp"
#include "action_planner/wheel_motor.hpp"
#include "action_planner/sword.hpp"
#include "math.h"

// 状态参量赋值以及初始化

void actionPlannerNode::UpperTaskF()
{
    static int t = 0, legok = 0;
    if (!plannerNode->myFlags.only_need_start_flag)
    {
        t = 0;
        
        return;
    }

    float t1 = t * 0.005;
    t++;
    switch (plannerNode->UpperTask)
    {
        case plate:
        {
            float kp, ki;
            float vel = sword.Plate.PlateVelPlan(20, 0.7, 2.1, 1.2, 1.8, t1, &kp, &ki);

            sword.Plate.SetTarVelKpKi(kp, ki);
            sword.Plate.SetTarPara(vel, 0, 0);
            plannerNode->logger()->info("{}", sword.Plate.GetTarVel());
            break;
        }
        case slide:
        {
            sword.Slide.SetTarPosKpKd(3, 0.005);
            float pos = sword.Slide.SlidePlan(800.f, t1, 35);
            sword.Slide.SetTarPara(0, pos, 0);
            break;
        }
        case arm:
        {
            sword.Arm1.SetTarPosKpKd(3, 0.0005);
            sword.Arm2.SetTarPosKpKd(3, 0.0005);
            sword.Arm1.SetTarVelKpKi(1, 1);
            sword.Arm2.SetTarVelKpKi(1, 1);
            sword.Arm1.SetTarPara(0, ARMSTARTPOS1, 0);
            sword.Arm2.SetTarPara(0, ARMSTARTPOS1, 0);
            // sword.Arm1.SetTarPara(0, POS, 0);
            // sword.Arm2.SetTarPara(0, pos, 0);
            break;
        }
        
        case leg_pvt:
        case leg_vel:
        {
            static int64_t target_us = 0;
            static int64_t last_dataFromZhu = -1;
            static bool fired = false;

            // 收到新的 dataFromZhu 时，设定目标时刻（统一用 us）
            if (dataFromZhu.data > 0 && dataFromZhu.data != last_dataFromZhu)
            {
                target_us = dataFromZhu.data - 200000;   // 200ms 补偿，单位 us
                last_dataFromZhu = dataFromZhu.data;
                fired = false;
                SetMode(8);
            }
            auto now = std::chrono::system_clock::now();
            int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                now.time_since_epoch()).count();
            leg.LegOne.SetTarPara(0, 0, 0);
            leg.LegTwo.SetTarPara(0, 0, 0);
            leg.LegThree.SetTarPara(0, 0, 0);
            leg.LegFour.SetTarPara(0, 0, 0);
            this->logger()->info("zhu: {} my:{} target_us:{}", dataFromZhu.data, now_us, target_us);
            zhutxdata.data = 0;
            PublishToZhuTX();
            if(target_us == 0)return;

            if (!fired && target_us > 0 && now_us < target_us)
            {
                
                return;
            }
            
            // 到点了，只触发一次
            if (!fired && target_us > 0 && now_us >= target_us)
            {
                fired = true;
                t = 0;
                
            }
            
            float pos = leg.T2GetMotorRevsByT(t1);
            float vel = leg.T2GetMotorVelByT(t1);
            float cur = leg.PartPara(t1, 40, 40, 0, 0, 0);
            float kp = leg.PartPara(t1, 2.3, 1, 2, 0, 1);
            float ki = leg.PartPara(t1, 1, 2.3, 1, 0, 1);
            leg.LegOne.SetTarVelOld(vel);
            float leg1vel = leg.LegOne.ChangeVel(vel, pos,20.f,3.f, 
                leg.LegTwo.GetActPos());
            float leg2vel = leg.LegTwo.ChangeVel(vel, pos,20.f,3.f, 
                leg.LegOne.GetActPos());
            float leg3vel = leg.LegThree.ChangeVel(vel, pos,20.f,3.f, 
                leg.LegFour.GetActPos());
            float leg4vel = leg.LegFour.ChangeVel(vel, pos,20.f,3.f, 
                leg.LegThree.GetActPos());
            // leg.LegOne.SetTarPara(0, pos, 0);
            // leg.LegTwo.SetTarPara(0, pos, 0);
            // leg.LegThree.SetTarPara(0, pos, 0);
            // leg.LegFour.SetTarPara(0, pos, 0);
            leg.LegOne.SetTarPara(leg1vel, pos, cur);
            leg.LegTwo.SetTarPara(leg2vel, pos, cur);
            leg.LegThree.SetTarPara(leg3vel, pos, cur);
            leg.LegFour.SetTarPara(leg4vel, pos, cur);

            leg.LegOne.SetTarVelKpKi(kp, ki);
            leg.LegTwo.SetTarVelKpKi(kp, ki);
            leg.LegThree.SetTarVelKpKi(kp, ki);
            leg.LegFour.SetTarVelKpKi(kp, ki);

            // leg.LegOne.SetTarPosKpKd(4, 0.005);
            // leg.LegTwo.SetTarPosKpKd(4, 0.005);
            // leg.LegThree.SetTarPosKpKd(4, 0.005);
            // leg.LegFour.SetTarPosKpKd(4, 0.005);
            /*隔周期匹配*/
            static float last1platepos = 0;
            static float last2platepos = 0;
            static float last3platepos = 0;
            
            plannerNode->logger()->info("nowposplate1:{} 2:{} 3:{} 4:{} nowtar:{} last1{} last2{} last3{};"
                "nowposmotor1:{} 2:{} 3:{} 4:{} tar:{};"
                "nowvel1:{} 2:{} 3:{} 4:{} tar1:{} tar2:{}",
                leg.GetHByTheta((double)leg.LegOne.GetActPos()*3.1415/3), leg.GetHByTheta((double)leg.LegTwo.GetActPos()*3.1415/3) ,
                leg.GetHByTheta((double)leg.LegThree.GetActPos()*3.1415/3) ,leg.GetHByTheta((double)leg.LegFour.GetActPos()*3.1415/3), 
                leg.GetHByTheta((double)pos*3.1415/3), last1platepos, last2platepos, last3platepos,
                leg.LegOne.GetActPos(), leg.LegTwo.GetActPos(), leg.LegThree.GetActPos(), leg.LegFour.GetActPos(), pos,
                leg.LegOne.GetActVel(), leg.LegTwo.GetActVel(), leg.LegThree.GetActVel(), leg.LegFour.GetActVel(), vel, leg.LegFour.ChangeVel(vel, pos,20.f,3.f, 
                leg.LegThree.GetActPos()));
            
            last3platepos = last2platepos;
            last2platepos = last1platepos;
            last1platepos = leg.GetHByTheta((double)pos*3.1415/3);
            
            if(leg.GetHByTheta((double)leg.LegOne.GetActPos()) >= 147.05 && legok == 0)
            {
                plannerNode->logger()->info("t{} {}", t1, t);
                auto now2 = std::chrono::system_clock::now();
                int64_t now_us2 = std::chrono::duration_cast<std::chrono::microseconds>(
                    now2.time_since_epoch()).count();
                plannerNode->logger()->info("my:{}",  now_us2);
            }
            if ( t >= 500)
            {
                target_us = 0;
                fired = false;
                SetMode(9);
                leg.LegOne.SetTarPara(0, 0, 0);
                leg.LegTwo.SetTarPara(0, 0, 0);
                leg.LegThree.SetTarPara(0, 0, 0);
                leg.LegFour.SetTarPara(0, 0, 0);
            }


            if ( t == 400)
            {
                zhutxdata.data = 1;
                PublishToZhuTX();
                zhutxdata.data = 0;
            }
            

            break;
        }
        case leg_pos:
        {
            
            // // 在本次腿动作开始时生成轨迹，后续按秒采样。
            // if (t == 1)
            // {
            //     leg.FIVE2InitThetaProfile();
            // }

            float pos = leg.T2GetMotorRevsByT(t1);
            // float vel = leg.FIVE2GetMotorVelByT(t1);
            leg.LegOne.SetTarPara(0, pos, 0);
            leg.LegTwo.SetTarPara(0, pos, 0);
            leg.LegThree.SetTarPara(0, pos, 0);
            leg.LegFour.SetTarPara(0, pos, 0);

            leg.LegOne.SetTarVelKpKi(1, 1);
            leg.LegTwo.SetTarVelKpKi(1, 1);
            leg.LegThree.SetTarVelKpKi(1, 1);
            leg.LegFour.SetTarVelKpKi(1, 1);

            leg.LegOne.SetTarPosKpKd(4, 0.005);
            leg.LegTwo.SetTarPosKpKd(4, 0.005);
            leg.LegThree.SetTarPosKpKd(4, 0.005);
            leg.LegFour.SetTarPosKpKd(4, 0.005);
            plannerNode->logger()->info("now{}",leg.GetHByTheta((double)leg.LegOne.GetActPos()*3/3.1415));
            if(leg.GetHByTheta((double)leg.LegOne.GetActPos()) >= 147.05 && legok == 0)
            {
                plannerNode->logger()->info("t{} {}", t1, t);
            }
            break;
        }
        
        default:
            break;
    }
}

void actionPlannerNode::ChassisTaskF()
{
    switch (plannerNode->ChassisTask)
    { 
        case chassis_test:
        {

            leg.SetAllCtrlMode(DISABLE);

            static int flag = 0;
            if (flag == 0)
            {
                if (Up400())
                {
                    flag = 1;
                }
            }
            else if (flag == 1)
            {
                plannerNode->tarVel.SetVel2(0, 200, 0);
                plannerNode->tarPos.x = plannerNode->nowPos.x;
                plannerNode->tarPos.yaw = plannerNode->nowPos.yaw;
            }

            static bool leg_flag = 0;
            if (!leg_flag)
            {
                // 预留腿部控制逻辑
            }
            break;
        }
        default:
            break;
    }
}

bool CheckSelf(void)
{
    return false;
}

bool DockWeapon(void)
{
    return false;
}

bool Turn_left(void)
{
    return false;
}

bool Turn_right(void)
{
    return false;
}

bool Up400(void)
{
    const auto set_target = [](LEG_MOTOR &motor) {
        motor.SetCtrlMode(POS_MODE);
        motor.SetTarPara(5.0f, GearDown2, 0.0f);
        return motor.IsArrive();
    };

    const bool leg_one_arrived = set_target(leg.LegOne);
    const bool leg_two_arrived = set_target(leg.LegTwo);
    const bool leg_three_arrived = set_target(leg.LegThree);
    const bool leg_four_arrived = set_target(leg.LegFour);

    return leg_one_arrived && leg_two_arrived && leg_three_arrived && leg_four_arrived;
}
