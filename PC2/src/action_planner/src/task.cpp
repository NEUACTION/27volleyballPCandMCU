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
#include "action_planner/leg_trajectory.hpp"
#include "action_planner/leg.hpp"
#include "action_planner/wheel_motor.hpp"
#include "action_planner/sword.hpp"
#include "action_planner/get_tor_by_angle2.hpp"



#include "math.h"

#define FOURARM_NO_MAIN
#include "get_tor_byangle.cpp"
#include <iostream>

extern bool needinit;
extern bool leginit_ok;

fourarm::Solver solver;   // 程序启动时构造一次，一直存活
fourarm::State  state;    // 跨 5ms 周期保留

void actionPlannerNode::UpperTaskF()
{
    static int t = 0, legok = 0;
    // if (!plannerNode->myFlags.only_need_start_flag)
    // {
    //     t = 0;
    //     return;
    // }

    float t1 = t * 0.005;
    t++;

    switch (plannerNode->UpperTask)
    {
        case plate:
        {
            const int serve_mode = static_cast<int>(plannerNode->serve_mode_code_);
            RunPlateControl(serve_mode);
            break;
           
        }
        case slide:
        {
            static float slide_pos = 0.0f;
            const int serve_mode = static_cast<int>(plannerNode->serve_mode_code_);

            bool valid_mode = true;
            switch (serve_mode)
            {
                case 1:  // HIGH
                    slide_pos += 35.0f / 200.0f;
                    if (slide_pos > 335.25f)
                    {
                        slide_pos = 335.25f;
                    }
                    break;
                case 2:  // HIGHDOWN
                    slide_pos += 35.0f / 200.0f;
                    if (slide_pos > 241.17f)
                    {
                        slide_pos = 241.17f;
                    }
                    break;
                case 3:  // LOW
                    slide_pos += 40.0f / 200.0f;
                    if (slide_pos > 801.42f)
                    {
                        slide_pos = 801.42f;
                    }
                    break;
                case 4:  // LOWUP
                    slide_pos += 40.0f / 200.0f;
                    if (slide_pos > 711.42f)
                    {
                        slide_pos = 711.42f;
                    }
                    break;
                default:
                    valid_mode = false;
                    break;
            }

            if (!valid_mode)
            {
                sword.Slide.SetTarPara(0.0f, 0.0f, 0.0f);
                break;
            }

            sword.Slide.SetTarPosKpKd(3, 0.005);
            sword.Slide.SetTarPara(0.0f, slide_pos, 0.0f);
            break;
        }
        case arm:
        {
            const int serve_mode = static_cast<int>(plannerNode->serve_mode_code_);
            RunArmControl(serve_mode);
            break;
        }

        case serve:
        {
            const int serve_mode = static_cast<int>(plannerNode->serve_mode_code_);
            RunPlateControl(serve_mode);
            static int cnt_1 = 0;
            cnt_1++;
            if(cnt_1 >= 43)//54shang zheng
            {
                RunArmControl(serve_mode);
            }
            break;
        }

        case leg_pvt:
        {
            // int errorCode = fourarm2::OK;
            // this->logger()->info("plate high{} {} {} {}", leg.GetHByTheta(leg.LegOne.GetActPos()*60), leg.GetHByTheta(leg.LegTwo.GetActPos()*60), leg.GetHByTheta(leg.LegThree.GetActPos()*60), leg.GetHByTheta(leg.LegFour.GetActPos()*60));
            //     auto torque = fourarm2::solve(leg.LegOne.GetActPos() * 60, leg.LegTwo.GetActPos() * 60,
            //                                  leg.LegThree.GetActPos() * 60, leg.LegFour.GetActPos() * 60,
            //                                  &errorCode, true);
            //     if (errorCode != fourarm2::OK) 
            //     {
            //         for ( int i = 0; i <= 3; i++)
            //         {
            //             torque[i] = 0;
            //         }
            //         this->logger()->info("leg tor fail {}", errorCode);
            //     } 
            //     leg.LegOne.SetTarPara(0, 0, torque[0]);
            //     leg.LegTwo.SetTarPara(0, 0, torque[1]);
            //     leg.LegThree.SetTarPara(0, 0, torque[3]);
            //     leg.LegFour.SetTarPara(0, 0, torque[2]);

            //     // leg.LegOne.SetTarPara(0, 0, 0);
            //     // leg.LegTwo.SetTarPara(0, 0, 0);
            //     // leg.LegThree.SetTarPara(0, 0, 0);
            //     // leg.LegFour.SetTarPara(0, 0, 0);

            //     // leg.LegOne.SetTarVelKpKi(0, 0);
            //     // leg.LegTwo.SetTarVelKpKi(0, 0);
            //     // leg.LegThree.SetTarVelKpKi(0, 0);
            //     // leg.LegFour.SetTarVelKpKi(0, 0);

                
            //     leg.LegOne.SetTarVelKpKi(0, 0);
            //     leg.LegTwo.SetTarVelKpKi(0, 0);
            //     leg.LegThree.SetTarVelKpKi(0, 0);
            //     leg.LegFour.SetTarVelKpKi(0, 0);

            //     leg.LegOne.SetTarPosKpKd(0, 0);
            //     leg.LegTwo.SetTarPosKpKd(0, 0);
            //     leg.LegThree.SetTarPosKpKd(0, 0);
            //     leg.LegFour.SetTarPosKpKd(0, 0);




            if (t1 <= 2.0f)
            {
                
                float pos0 = 0.0f;

                float pos1 = 0.0f;
                float pos2 = 0.0f;
                float pos3 = 0.0f;
                float pos4 = 0.0f;

                float vel1 = 0.0f;
                float vel2 = 0.0f;
                float vel3 = 0.0f;
                float vel4 = 0.0f;
                if ( t1 <= 0.2)
                {
                    pos0 = leg.GetHByTheta(leg.LegNight.GetRevsToGoToTarPos(0.33, 0.2, t1) * 3.1415/3);
                    pos1 = leg.GetRevsByH(pos0 + t1 * leg.LegOne.GetDDelta());
                    pos2 = leg.GetRevsByH(pos0 + t1 * leg.LegTwo.GetDDelta());
                    pos3 = leg.GetRevsByH(pos0 + t1 * leg.LegThree.GetDDelta());
                    pos4 = leg.GetRevsByH(pos0 + t1 * leg.LegFour.GetDDelta());
                }
                else
                {
                    pos0 = leg.GetHByTheta(leg.LegNight.GetRevsToGoToTarPos(0.33, 0.2, 0.2) * 3.1415/3);
                    pos1 = leg.GetRevsByH(pos0 + 0.2 * leg.LegOne.GetDDelta());
                    pos2 = leg.GetRevsByH(pos0 + 0.2 * leg.LegTwo.GetDDelta());
                    pos3 = leg.GetRevsByH(pos0 + 0.2 * leg.LegThree.GetDDelta());
                    pos4 = leg.GetRevsByH(pos0 + 0.2 * leg.LegFour.GetDDelta());
                }

                // 仅对连续的两个 5 ms 周期求差，首次进入或计时重置时速度为零。
                constexpr float dt = 0.005f;
                static int lastTick = -1;
                static float lastpos1 = 0.0f, lastpos2 = 0.0f;
                static float lastpos3 = 0.0f, lastpos4 = 0.0f;
                if (t > 1 && t == lastTick + 1)
                {
                    vel1 = (pos1 - lastpos1) / dt;
                    vel2 = (pos2 - lastpos2) / dt;
                    vel3 = (pos3 - lastpos3) / dt;
                    vel4 = (pos4 - lastpos4) / dt;
                }

                lastpos1 = pos1;
                lastpos2 = pos2;
                lastpos3 = pos3;
                lastpos4 = pos4;
                lastTick = t;

                float angle1 = pos1 * 60.0f ;
                float angle2 = pos2 * 60.0f ;
                float angle3 = pos3 * 60.0f ;
                float angle4 = pos4 * 60.0f ;

                int errorCode = fourarm2::OK;
                auto torque = fourarm2::solve(angle1, angle2, angle3, angle4, &errorCode, true);
                if (errorCode != fourarm2::OK) 
                {
                    for ( int i = 0; i <= 3; i++)
                    {
                        torque[i] = 0;
                    }
                    this->logger()->info("leg tor fail {}", errorCode);
                } 
                leg.LegOne.SetTarPara(vel1, pos1, torque[0]);
                leg.LegTwo.SetTarPara(vel2, pos2, torque[1]);
                leg.LegThree.SetTarPara(vel3, pos3, torque[3]);
                leg.LegFour.SetTarPara(vel4, pos4, torque[2]);
                
                leg.LegOne.SetTarVelKpKi(30, 0);
                leg.LegTwo.SetTarVelKpKi(30, 0);
                leg.LegThree.SetTarVelKpKi(30, 0);
                leg.LegFour.SetTarVelKpKi(30, 0);

                leg.LegOne.SetTarPosKpKd(0, 0.5);
                leg.LegTwo.SetTarPosKpKd(0, 0.5);
                leg.LegThree.SetTarPosKpKd(0, 0.5);
                leg.LegFour.SetTarPosKpKd(0, 0.5);
                if (t1 <= 1.5f && t1 >= 1.0f)
                {
                    leg.LegOne.SetTarVelKpKi(5, 0);
                    leg.LegTwo.SetTarVelKpKi(5, 0);
                    leg.LegThree.SetTarVelKpKi(5, 0);
                    leg.LegFour.SetTarVelKpKi(5, 0);
                    leg.LegOne.SetTarPosKpKd(0, 0);
                    leg.LegTwo.SetTarPosKpKd(0, 0);
                    leg.LegThree.SetTarPosKpKd(0, 0);
                    leg.LegFour.SetTarPosKpKd(0, 0);
                }
                else if (t1 <= 1.9f && t1 >= 1.5f)
                {
                    leg.LegOne.SetTarVelKpKi(0, 0);
                    leg.LegTwo.SetTarVelKpKi(0, 0);
                    leg.LegThree.SetTarVelKpKi(0, 0);
                    leg.LegFour.SetTarVelKpKi(0, 0);
                    leg.LegOne.SetTarPosKpKd(0, 0);
                    leg.LegTwo.SetTarPosKpKd(0, 0);
                    leg.LegThree.SetTarPosKpKd(0, 0);
                    leg.LegFour.SetTarPosKpKd(0, 0);
                }
                else if ( t1 >= 1.9f && t1 <= 2.0f)
                {
                    leg.LegOne.SetTarVelKpKi(0, 0);
                    leg.LegTwo.SetTarVelKpKi(0, 0);
                    leg.LegThree.SetTarVelKpKi(0, 0);
                    leg.LegFour.SetTarVelKpKi(0, 0);
                    leg.LegOne.SetTarPosKpKd(0, 1.5);
                    leg.LegTwo.SetTarPosKpKd(0, 1.5);
                    leg.LegThree.SetTarPosKpKd(0, 1.5);
                    leg.LegFour.SetTarPosKpKd(0, 1.5);
                }
               
            }
            else 
            {
                t1 = t1 - 2.0f;
                float vel = leg.LegNight.MiGetMotorVelByT(t1);
                float pos0 = leg.GetHByTheta(leg.LegNight.MiGetMotorRevsByT(t1) * 3.1415/3);
                float pos1 = leg.GetRevsByH(pos0 + leg.LegOne.GetDelta());
                float pos2 = leg.GetRevsByH(pos0 + leg.LegTwo.GetDelta());
                float pos3 = leg.GetRevsByH(pos0 + leg.LegThree.GetDelta());
                float pos4 = leg.GetRevsByH(pos0 + leg.LegFour.GetDelta());

                int errorCode = fourarm2::OK;
                auto torque = fourarm2::solve(pos1 * 60, pos2 * 60, pos3 * 60, pos4 * 60, &errorCode, true);
                if (errorCode != fourarm2::OK) 
                {
                    for ( int i = 0; i <= 3; i++)
                    {
                        torque[i] = 0;
                    }
                    this->logger()->info("leg tor fail {}", errorCode);
                } 
                
                float kp1 = leg.LegOne.PartPara2(t1, 60, 20, 0.4, 15, 10, 20, 35);
                float kd1 = leg.LegOne.PartPara2(t1, 0.85, 0.1, 0.7, 0.1, 1, 0.4, 0.5);
                float kp2 = leg.LegTwo.PartPara2(t1, 60, 20, 0.4, 15, 10, 20, 35);
                float kd2 = leg.LegTwo.PartPara2(t1, 0.85, 0.1, 0.7, 0.1, 1, 0.4, 0.5);
                float kp3 = leg.LegThree.PartPara2(t1, 60, 20, 0.4, 15, 10, 20, 35);
                float kd3 = leg.LegThree.PartPara2(t1, 0.8, 0.1, 0.7, 0.1, 1, 0.4, 0.5);
                float kp4 = leg.LegFour.PartPara2(t1, 60, 20, 0.4, 15, 10, 20, 35);
                float kd4 = leg.LegFour.PartPara2(t1, 0.85, 0.1, 0.7, 0.1, 1, 0.4, 0.5);

                leg.LegNight.SetTarPara(vel, pos0, 0);
                leg.LegOne.SetTarPara(vel, pos1, torque[0]);
                leg.LegTwo.SetTarPara(vel, pos2, torque[1]);
                leg.LegThree.SetTarPara(vel, pos3, torque[2]);
                leg.LegFour.SetTarPara(vel, pos4, torque[3]);

                leg.LegOne.SetTarVelKpKi(kp1, 0);
                leg.LegTwo.SetTarVelKpKi(kp2, 0);
                leg.LegThree.SetTarVelKpKi(kp3, 0);
                leg.LegFour.SetTarVelKpKi(kp4, 0);

                leg.LegOne.SetTarPosKpKd(0, kd1);
                leg.LegTwo.SetTarPosKpKd(0, kd2);
                leg.LegThree.SetTarPosKpKd(0, kd3);
                leg.LegFour.SetTarPosKpKd(0, kd4);
            }

          



          
           

                // float pos1 = 0.0f;
                // float pos2 = 0.0f;
                // float pos3 = 0.0f;
                // float pos4 = 0.0f;

                // float vel1 = 0.0f;
                // float vel2 = 0.0f;
                // float vel3 = 0.0f;
                // float vel4 = 0.0f;


                // // vel1 = GetLeg1VelByH2_H4_Plus7_5ms(t1);
                // // vel2 = GetLeg2VelByH2_H4_Plus7_5ms(t1);
                // // vel3 = GetLeg3VelByH2_H4_Plus7_5ms(t1);
                // // vel4 = GetLeg4VelByH2_H4_Plus7_5ms(t1);

                // // pos1 = GetLeg1RevsByH2_H4_Plus7_5ms(t1);
                // // pos2 = GetLeg2RevsByH2_H4_Plus7_5ms(t1);
                // // pos3 = GetLeg3RevsByH2_H4_Plus7_5ms(t1);
                // // pos4 = GetLeg4RevsByH2_H4_Plus7_5ms(t1);
               
                // // vel1 = GetLeg1VelByFlat_0_5ms(t1);
                // // vel2 = GetLeg2VelByFlat_0_5ms(t1);
                // // vel3 = GetLeg3VelByFlat_0_5ms(t1);
                // // vel4 = GetLeg4VelByFlat_0_5ms(t1);
              
                // // pos1 = GetLeg1RevsByFlat_0_5ms(t1);
                // // pos2 = GetLeg2RevsByFlat_0_5ms(t1);
                // // pos3 = GetLeg3RevsByFlat_0_5ms(t1);
                // // pos4 = GetLeg4RevsByFlat_0_5ms(t1);
                // // H2_H4_Minus7_5ms
                // // vel1 = GetLeg1VelByH2_H4_Minus7_5ms(t1);
                // // vel2 = GetLeg2VelByH2_H4_Minus7_5ms(t1);
                // // vel3 = GetLeg3VelByH2_H4_Minus7_5ms(t1);
                // // vel4 = GetLeg4VelByH2_H4_Minus7_5ms(t1);

                // // pos1 = GetLeg1RevsByH2_H4_Minus7_5ms(t1);
                // // pos2 = GetLeg2RevsByH2_H4_Minus7_5ms(t1);
                // // pos3 = GetLeg3RevsByH2_H4_Minus7_5ms(t1);
                // // pos4 = GetLeg4RevsByH2_H4_Minus7_5ms(t1);

                // // H1_H3_Plus7_5ms
                // // vel1 = GetLeg1VelByH1_H3_Plus7_5ms(t1);
                // // vel2 = GetLeg2VelByH1_H3_Plus7_5ms(t1);
                // // vel3 = GetLeg3VelByH1_H3_Plus7_5ms(t1);
                // // vel4 = GetLeg4VelByH1_H3_Plus7_5ms(t1);

                // // pos1 = GetLeg1RevsByH1_H3_Plus7_5ms(t1);
                // // pos2 = GetLeg2RevsByH1_H3_Plus7_5ms(t1);
                // // pos3 = GetLeg3RevsByH1_H3_Plus7_5ms(t1);
                // // pos4 = GetLeg4RevsByH1_H3_Plus7_5ms(t1);

                // // H1_H3_Minus7_5ms
                // // vel1 = GetLeg1VelByH1_H3_Minus7_5ms(t1);
                // // vel2 = GetLeg2VelByH1_H3_Minus7_5ms(t1);
                // // vel3 = GetLeg3VelByH1_H3_Minus7_5ms(t1);
                // // vel4 = GetLeg4VelByH1_H3_Minus7_5ms(t1);

                // // pos1 = GetLeg1RevsByH1_H3_Minus7_5ms(t1);
                // // pos2 = GetLeg2RevsByH1_H3_Minus7_5ms(t1);
                // // pos3 = GetLeg3RevsByH1_H3_Minus7_5ms(t1);
                // // pos4 = GetLeg4RevsByH1_H3_Minus7_5ms(t1);
          
                // float angle1 = pos1 * 60.0f ;
                // float angle2 = pos2 * 60.0f ;
                // float angle3 = pos3 * 60.0f ;
                // float angle4 = pos4 * 60.0f ;

                // int errorCode = fourarm2::OK;
                // auto torque = fourarm2::solve(angle1, angle2, angle3, angle4, &errorCode, true);
                // if (errorCode != fourarm2::OK) 
                // {
                //     for ( int i = 0; i <= 3; i++)
                //     {
                //         torque[i] = 0;
                //     }
                //     this->logger()->info("leg tor fail {}", errorCode);
                // } 
                // leg.LegOne.SetTarPara(vel1, pos1, torque[0]);
                // leg.LegTwo.SetTarPara(vel2, pos2, torque[1]);
                // leg.LegThree.SetTarPara(vel3, pos3, torque[3]);
                // leg.LegFour.SetTarPara(vel4, pos4, torque[2]);
                
                // leg.LegOne.SetTarVelKpKi(30, 0);
                // leg.LegTwo.SetTarVelKpKi(30, 0);
                // leg.LegThree.SetTarVelKpKi(30, 0);
                // leg.LegFour.SetTarVelKpKi(30, 0);

                // leg.LegOne.SetTarPosKpKd(0, 0.5);
                // leg.LegTwo.SetTarPosKpKd(0, 0.5);
                // leg.LegThree.SetTarPosKpKd(0, 0.5);
                // leg.LegFour.SetTarPosKpKd(0, 0.5);

            this->logger()->info("leg pvt: t1:{} pos:{} vel:{}", t1, leg.LegOne.GetActPos(), leg.LegOne.GetTarVel());
            break;


        }


        case leg_test:
        {
            float vel = leg.LegNight.MiGetMotorVelByT(t1);
            float pos0 = leg.GetHByTheta(leg.LegNight.MiGetMotorRevsByT(t1) * 3.1415/3);
            float pos1 = leg.GetRevsByH(pos0 + leg.LegOne.GetDelta());
            float pos2 = leg.GetRevsByH(pos0 + leg.LegTwo.GetDelta());
            float pos3 = leg.GetRevsByH(pos0 + leg.LegThree.GetDelta());
            float pos4 = leg.GetRevsByH(pos0 + leg.LegFour.GetDelta());
            int errorCode = fourarm2::OK;
            auto torque = fourarm2::solve(pos1 * 60, pos2 * 60, pos3 * 60, pos4 * 60, &errorCode, true);
            if (errorCode != fourarm2::OK) 
            {
                for ( int i = 0; i <= 3; i++)
                {
                    torque[i] = 0;
                }
                this->logger()->info("leg test tor fail {}", errorCode);
            } 
            this->logger()->info("leg test: t1:{} pos:[{},{},{},{},{}] vel:{} torque:[{},{},{},{}]",
                                 t1, pos0, pos1, pos2, pos3, pos4, vel, torque[0], torque[1], torque[2], torque[3]);
            break;
        }
        case leg_vel:
        {
//            
            static int64_t target_us = 0;
            static int64_t last_dataFromZhu = -1;
            static bool fired = false;
            if ( t1 >= 1)
            {
                SetMode(8);
            }
            //先动到位
            // 收到新的 dataFromZhu 时，设定目标时刻（统一用 us）
            if (dataFromZhu.data > 0 && dataFromZhu.data != last_dataFromZhu)
            {
                target_us = dataFromZhu.data - 165000;   // 200ms 补偿，单位 us
                last_dataFromZhu = dataFromZhu.data;
                fired = false;
                SetMode(8);
            }
            auto now = std::chrono::system_clock::now();
            int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
            now.time_since_epoch()).count();
// 
            leg.LegOne.SetTarPara(0, 0, 0);
            leg.LegTwo.SetTarPara(0, 0, 0);
            leg.LegThree.SetTarPara(0, 0, 0);
            leg.LegFour.SetTarPara(0, 0, 0);
//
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
// 
            // float pos = leg.T2GetMotorRevsByT(t1);
            // float vel = leg.T2GetMotorVelByT(t1);
            float vel1 = leg.LegOne.SinGetMotorVelByT(t1);
            float vel2 = leg.LegTwo.SinGetMotorVelByT(t1);
            float vel3 = leg.LegThree.SinGetMotorVelByT(t1);
            float vel4 = leg.LegFour.SinGetMotorVelByT(t1);
            float pos1 = leg.LegOne.SinGetMotorRevsByT(t1);
            float pos2 = leg.LegTwo.SinGetMotorRevsByT(t1);
            float pos3 = leg.LegThree.SinGetMotorRevsByT(t1);
            float pos4 = leg.LegFour.SinGetMotorRevsByT(t1);
            float cur1 = leg.LegOne.PartPara(t1, 40, 20, -10, 20, 0);
            float cur2 = leg.LegTwo.PartPara(t1, 40, 20, -10, 20, 0);
            float cur3 = leg.LegThree.PartPara(t1, 40, 20, -10, 20, 0);
            float cur4 = leg.LegFour.PartPara(t1, 40, 20, -10, 20, 0);
            float kp1 = leg.LegOne.PartPara(t1, 2.5, 1, 2.8, 1.0, 1);
            float kp2 = leg.LegTwo.PartPara(t1, 2.5, 1, 2.8, 1.0, 1);
            float kp3 = leg.LegThree.PartPara(t1, 2.5, 1, 2.8, 1.0, 1);
            float kp4 = leg.LegFour.PartPara(t1, 2.5, 1, 2.8, 1.0, 1);
            float ki1 = leg.LegOne.PartPara(t1, 0.5, 2.3, 0.5, 2.5, 1);
            float ki2 = leg.LegTwo.PartPara(t1, 0.5, 2.3, 0.5, 2.5, 1);
            float ki3 = leg.LegThree.PartPara(t1, 0.5, 2.3, 0.5, 2.5, 1);
            float ki4 = leg.LegFour.PartPara(t1, 0.5, 2.3, 0.5, 2.5, 1);
            leg.LegOne.SetTarVelOld(vel1);
            // float leg1vel = leg.LegOne.ChangeVel(vel, pos,5.f,10.f, 
            //     leg.LegTwo.GetActPos());
            // float leg2vel = leg.LegTwo.ChangeVel(vel, pos,5.f,10.f, 
            //     leg.LegOne.GetActPos());
            // float leg3vel = leg.LegThree.ChangeVel(vel, pos,5.f,10.f, 
            //     leg.LegFour.GetActPos());
            // float leg4vel = leg.LegFour.ChangeVel(vel, pos,5.f,10.f, 
            //     leg.LegThree.GetActPos());

            float leg1vel = leg.LegOne.ChangeVel(vel1, pos1,5.f,3.f, 
                leg.LegTwo.GetActPos());
            float leg2vel = leg.LegTwo.ChangeVel(vel2, pos2,5.f,3.f, 
                leg.LegOne.GetActPos());
            float leg3vel = leg.LegThree.ChangeVel(vel3, pos3,5.f,3.f, 
                leg.LegFour.GetActPos());
            float leg4vel = leg.LegFour.ChangeVel(vel4, pos4,5.f,3.f, 
                leg.LegThree.GetActPos());
            // leg.LegOne.SetTarPara(0, pos, 0);
            // leg.LegTwo.SetTarPara(0, pos, 0);
            // leg.LegThree.SetTarPara(0, pos, 0);
            // leg.LegFour.SetTarPara(0, pos, 0);
            leg.LegOne.SetTarPara(leg1vel, pos1, cur1);
            leg.LegTwo.SetTarPara(leg2vel, pos2, cur2);
            leg.LegThree.SetTarPara(leg3vel, pos3, cur3);
            leg.LegFour.SetTarPara(leg4vel, pos4, cur4);

            leg.LegOne.SetTarVelKpKi(kp1, ki1);
            leg.LegTwo.SetTarVelKpKi(kp2, ki2);
            leg.LegThree.SetTarVelKpKi(kp3, ki3);
            leg.LegFour.SetTarVelKpKi(kp4, ki4);

            // leg.LegOne.SetTarPosKpKd(4, 0.005);
            // leg.LegTwo.SetTarPosKpKd(4, 0.005);
            // leg.LegThree.SetTarPosKpKd(4, 0.005);
            // leg.LegFour.SetTarPosKpKd(4, 0.005);
//
            // /*隔周期匹配*/
            // static float last1platepos = 0;
            // static float last2platepos = 0;
            // static float last3platepos = 0;
            
            // plannerNode->logger()->info("nowposplate1:{} 2:{} 3:{} 4:{} nowtar:{} last1:{} last2:{} last3:{};"
            //     "nowposmotor1:{} 2:{} 3:{} 4:{} tar:{};"
            //     "nowvel1:{} 2:{} 3:{} 4:{} tar1:{} tar2:{}",
            //     leg.GetHByTheta((double)leg.LegOne.GetActPos()*3.1415/3), leg.GetHByTheta((double)leg.LegTwo.GetActPos()*3.1415/3) ,
            //     leg.GetHByTheta((double)leg.LegThree.GetActPos()*3.1415/3) ,leg.GetHByTheta((double)leg.LegFour.GetActPos()*3.1415/3), 
            //     leg.GetHByTheta((double)pos1*3.1415/3), last1platepos, last2platepos, last3platepos,
            //     leg.LegOne.GetActPos(), leg.LegTwo.GetActPos(), leg.LegThree.GetActPos(), leg.LegFour.GetActPos(), pos1,
            //     leg.LegOne.GetActVel(), leg.LegTwo.GetActVel(), leg.LegThree.GetActVel(), leg.LegFour.GetActVel(), vel1, leg.LegFour.ChangeVel(vel4, pos4,5.f,5.f, 
            //     leg.LegThree.GetActPos()));
            
            // last3platepos = last2platepos;
            // last2platepos = last1platepos;
            // last1platepos = leg.GetHByTheta((double)pos1*3.1415/3);
//            
            if(((leg.GetHByTheta((double)leg.LegOne.GetActPos()) + leg.GetHByTheta((double)leg.LegOne.GetActPos())
        + leg.GetHByTheta((double)leg.LegOne.GetActPos()) + leg.GetHByTheta((double)leg.LegOne.GetActPos())
        ) /4 * 3.1415/3) >= 147.05 && legok == 0)
            {
                plannerNode->logger()->info("t{} {}", t1, t);
                auto now2 = std::chrono::system_clock::now();
                int64_t now_us2 = std::chrono::duration_cast<std::chrono::microseconds>(
                    now2.time_since_epoch()).count();
                plannerNode->logger()->info("my:{}",  now_us2);
            }
            if ( t >= 500)//2.5s
            {
                target_us = 0;
                fired = false;
                SetMode(9);
                leg.LegOne.SetTarPara(0, 0, 0);
                leg.LegTwo.SetTarPara(0, 0, 0);
                leg.LegThree.SetTarPara(0, 0, 0);
                leg.LegFour.SetTarPara(0, 0, 0);
                this->leginit_ok = false;
                this->needinit = true;
            }


            if ( t == 400)//2s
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

            const float pos1 = leg.LegOne.T2GetMotorRevsByT(t1);
            const float pos2 = leg.LegTwo.T2GetMotorRevsByT(t1);
            const float pos3 = leg.LegThree.T2GetMotorRevsByT(t1);
            const float pos4 = leg.LegFour.T2GetMotorRevsByT(t1);
            // float vel = leg.LegOne.FIVE2GetMotorVelByT(t1);
            leg.LegOne.SetTarPara(0, pos1, 0);
            leg.LegTwo.SetTarPara(0, pos2, 0);
            leg.LegThree.SetTarPara(0, pos3, 0);
            leg.LegFour.SetTarPara(0, pos4, 0);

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
    // switch (plannerNode->ChassisTask)//要是要用的话去搜chassis_task写枚举和初始
    // { 
    //     case :
    //     {
    //         break;
    //     }
    //     default:
    //         break;
    // }
}

void actionPlannerNode::RunPlateControl(int serve_mode)
{
    // static uint32_t plate_log_count = 0;

    // float r = sword.Plate.GetActPos() / 4096.0f;
    float r = sword.Plate.GetActPos();
    if (r <= 0.0f)
    {
        r = 0.0f;
    }

    const float tarvel = 5.0f;
    float tarvel2 = 0.0f;
    float a1 = 0.0f;
    bool valid_mode = true;

    switch (serve_mode)
    {
        case 1:  // HIGH
            tarvel2 = 32.5f;
            a1 = 1500.0f;
            break;
        case 2:  // HIGHDOWN
            tarvel2 = 31.8f;
            a1 = 1500.0f;
            break;
        case 3:  // LOW
            tarvel2 = 11.2f;
            a1 = 1500.0f;
            break;
        case 4:  // LOWUP
            tarvel2 = 11.2f;
            a1 = 200.0f;
            break;
        default:
            valid_mode = false;
            break;
    }

    if (!valid_mode)
    {
        sword.Plate.SetTarPara(0.0f, 0.0f, 0.0f);
        return;
    }

    if ((plannerNode->UpperTask == serve) && (serve_mode == 1))
    {
        tarvel2 = 31.8f;
    }

    if ((plannerNode->UpperTask == serve) && (serve_mode == 3))
    {
        tarvel2 = 6.5f;
    }

    const float a2 = a1;
    const float target = 6.5f;
    const float decel_dis = tarvel * tarvel / (2.0f * a2);
    const float decel_start = target - decel_dis;

    float kp = 1.0f;
    float ki = 0.2f;
    float vel = 0.0f;

    if (r <= 1.60f)
    {
        kp = 1.8f;
        ki = 0.4f;

        if (r >= 1.13f && r < 1.33f)
        {
            kp = 1.6f;
            ki = 0.4f;
        }

        if (r >= 1.33f && r <= 1.53f)
        {
            kp = 0.9f;
            ki = 0.2f;
        }

        const float a_velocity = sqrtf(2.0f * r * a1);
        if (a_velocity < 0.3f)
        {
            vel = 0.3f;
        }
        else if (a_velocity < tarvel2)
        {
            vel = a_velocity;
        }
        else
        {
            vel = tarvel2;
        }
    }
    else if (r > 1.53f && r <= 4.0f)
    {
        kp = 1.65f;
        ki = 0.4f;
        vel = tarvel;
    }
    else if (r > 4.0f && r < decel_start)
    {
        kp = 2.0f;
        ki = 0.2f;
        vel = tarvel;
    }
    else if (r >= decel_start && r <= target)
    {
        kp = 0.6f;
        ki = 0.4f;
        const float decel_velocity = sqrtf(2.0f * a2 * (target - r));
        vel = (decel_velocity < 0.01f) ? 0.0f : decel_velocity;
    }
    else
    {
        kp = 0.6f;
        ki = 0.4f;
        vel = 0.0f;
    }

    sword.Plate.SetTarVelKpKi(kp, ki);
    sword.Plate.SetTarPara(vel, 0.0f, 0.0f);
    logger()->info("plate mode={} pos={} vel={}", serve_mode, r, vel);
}

void actionPlannerNode::RunArmControl(int serve_mode)
{
    float tarvel = 0.0f;
    float start_pos = 0.0f;
    float d = 0.0f;
    float s1 = 0.0f;
    float s2 = 0.0f;
    bool valid_mode = true;

    switch (serve_mode)
    {
        case 1:  // HIGH
            tarvel = 60.0f;
            start_pos = -1.75f;
            d = 1.0f;
            s1 = 4.0f;
            s2 = 2.0f;
            break;
        case 2:  // HIGHDOWN
            tarvel = 60.0f;
            start_pos = -2.0f;
            d = 1.0f;
            s1 = 4.0f;
            s2 = 2.0f;
            break;
        case 3:  // LOW
            tarvel = 60.0f;
            start_pos = -1.5f;
            d = -1.0f;
            s1 = 4.0f;
            s2 = 2.0f;
            break;
        case 4:  // LOWUP
            tarvel = 60.0f;
            start_pos = -1.75f;
            d = -1.0f;
            s1 = 4.0f;
            s2 = 2.0f;
            break;
        default:
            valid_mode = false;
            break;
    }

    if (!valid_mode)  
    {
        protection_arm = true;
        return;
    }

    const float dt = 0.005f;
    const float a_t = 2.0f * s1 / tarvel;
    const float a = (tarvel / a_t) * 1.234f;
    const float pre_tt = 3.0f * dt;
    const float s_end = s1 + s2;
    const float kw = 5.0f;
    const float kc = 5.0f;

    static float s_ref = 0.0f;
    static float vel = 0.0f;
    static int stage = 0;
    static float vel_ff = 0.0f;
    static bool change_flag = false;

    if ((stage == 0) && (s_ref == 0.0f) && (vel == 0.0f))
    {       
        sword.Arm1.SetTarVelKpKi(4.0f, 0.012f);//4.0  0.012
        sword.Arm2.SetTarVelKpKi(3.7f, 0.012f);//3.7  0.012
        
    }

    const float arm1_pos = sword.Arm1.GetActPos();
    const float arm2_pos = sword.Arm2.GetActPos();
    const float ds1 = start_pos + d * s_ref - arm1_pos;
    const float ds2 = -start_pos - d * s_ref - arm2_pos;
    const float ds = arm1_pos + arm2_pos;

    switch (stage)
    {
        case 0:
            vel += a * dt;
            if (vel >= tarvel)
            {
                vel = tarvel;
                stage = 1;
            }
            break;

        case 1:
            if (!change_flag)
            {
                sword.Arm1.SetTarVelKpKi(2.0f, 0.01f);//2.0  0.01
                sword.Arm2.SetTarVelKpKi(1.8f, 0.01f);//1.8  0.01
                change_flag = true;
            }
            vel = tarvel;
            if (s_ref >= s_end)
            {
                stage = 2;
            }
            break;

        case 2:

            protection_arm = true;
            vel = 0.0f;

            return;

        default:
            break;
    }

    if(fabsf(fabsf(sword.Arm1.GetActPos()) - fabsf(sword.Arm2.GetActPos())) > (((plannerNode->UpperTask == serve) && (serve_mode == 1)) ? 0.05f : 0.06f))
    {
        protection_arm = true;
    }

    const float vel_ff_target = (stage == 0) ? (pre_tt * a) : 0.0f;
    vel_ff += 0.2f * (vel_ff_target - vel_ff);

    float arm1_vel = d * (vel + vel_ff) + kw * ds1 - kc * ds;
    float arm2_vel = -d * (vel + vel_ff) + kw * ds2 - kc * ds;
    arm1_vel = fmaxf(-tarvel - 0.5f, fminf(arm1_vel, tarvel + 0.5f));
    arm2_vel = fmaxf(-tarvel - 0.5f, fminf(arm2_vel, tarvel + 0.5f));

    sword.Arm1.SetTarPara(arm1_vel, 0.0f, 0.0f);
    sword.Arm2.SetTarPara(arm2_vel, 0.0f, 0.0f);

    if (stage < 2)
    {
        s_ref += vel * dt;
    }
}


// 状态参量赋值以及初始化

// void actionPlannerNode::RunPlateControl(int serve_mode)
// {
//     static uint32_t plate_log_count = 0;

//     float r = sword.Plate.GetActPos() / 4096.0f;
//     if (r <= 0.0f)
//     {
//         r = 0.0f;
//     }

//     const float tarvel = 10.0f;
//     float tarvel2 = 0.0f;
//     float a1 = 0.0f;
//     bool valid_mode = true;

//     switch (serve_mode)
//     {
//         case 1:  // HIGH
//             tarvel2 = 31.8f;
//             a1 = 1500.0f;
//             break;
//         case 2:  // HIGHDOWN
//             tarvel2 = 31.8f;
//             a1 = 1500.0f;
//             break;
//         case 3:  // LOW
//             tarvel2 = 11.2f;
//             a1 = 1500.0f;
//             break;
//         case 4:  // LOWUP
//             tarvel2 = 11.2f;
//             a1 = 200.0f;
//             break;
//         default:
//             valid_mode = false;
//             break;
//     }

//     if (!valid_mode)
//     {
//         sword.Plate.SetTarPara(0.0f, 0.0f, 0.0f);
//         return;
//     }

//     const float a2 = a1;
//     const float target = 6.5f;
//     const float decel_dis = tarvel * tarvel / (2.0f * a2);
//     const float decel_start = target - decel_dis;

//     float kp = 1.0f;
//     float ki = 1.0f;
//     float vel = 0.0f;

//     if (r <= 1.60f)
//     {
//         kp = 1.8f;
//         ki = 0.4f;

//         if (r >= 1.13f && r < 1.33f)
//         {
//             kp = 1.6f;
//             ki = 0.4f;
//         }

//         if (r >= 1.33f && r <= 1.53f)
//         {
//             kp = 0.9f;
//             ki = 0.2f;
//         }

//         const float a_velocity = sqrtf(2.0f * r * a1);
//         if (a_velocity < 0.3f)
//         {
//             vel = 0.3f;
//         }
//         else if (a_velocity < tarvel2)
//         {
//             vel = a_velocity;
//         }
//         else
//         {
//             vel = tarvel2;
//         }
//     }
//     else if (r > 1.53f && r <= 4.0f)
//     {
//         kp = 1.65f;
//         ki = 0.4f;
//         vel = tarvel;
//     }
//     else if (r > 4.0f && r < decel_start)
//     {
//         kp = 2.0f;
//         ki = 0.2f;
//         vel = tarvel;
//     }
//     else if (r >= decel_start && r <= target)
//     {
//         kp = 0.6f;
//         ki = 0.4f;
//         const float decel_velocity = sqrtf(2.0f * a2 * (target - r));
//         vel = (decel_velocity < 0.01f) ? 0.0f : decel_velocity;
//     }
//     else
//     {
//         kp = 0.6f;
//         ki = 0.4f;
//         vel = 0.0f;
//     }

//     sword.Plate.SetTarVelKpKi(kp, ki);
//     sword.Plate.SetTarPara(vel, 0.0f, 0.0f);
//     if (++plate_log_count % 200U == 0U)
//     {
//         logger()->info("plate mode={} pos={} vel={}", serve_mode, r, vel);
//     }
// }

// void actionPlannerNode::RunArmControl(int serve_mode)
// {
//     float tarvel = 0.0f;
//     float start_pos = 0.0f;
//     float d = 0.0f;
//     float s1 = 0.0f;
//     float s2 = 0.0f;
//     bool valid_mode = true;

//     switch (serve_mode)
//     {
//         case 1:  // HIGH
//             tarvel = 40.0f;
//             start_pos = -1.75f;
//             d = 1.0f;
//             s1 = 4.0f;
//             s2 = 2.0f;
//             break;
//         case 2:  // HIGHDOWN
//             tarvel = 60.0f;
//             start_pos = -2.0f;
//             d = 1.0f;
//             s1 = 4.0f;
//             s2 = 2.0f;
//             break;
//         case 3:  // LOW
//             tarvel = 60.0f;
//             start_pos = 1.5f;
//             d = -1.0f;
//             s1 = 4.0f;
//             s2 = 2.0f;
//             break;
//         case 4:  // LOWUP
//             tarvel = 60.0f;
//             start_pos = 1.75f;
//             d = -1.0f;
//             s1 = 4.0f;
//             s2 = 2.0f;
//             break;
//         default:
//             valid_mode = false;
//             break;
//     }

//     if (!valid_mode)
//     {
//         sword.Arm1.SetTarPara(0.0f, 0.0f, 0.0f);
//         sword.Arm2.SetTarPara(0.0f, 0.0f, 0.0f);
//         return;
//     }

//     const float dt = 0.005f;
//     const float a_t = 2.0f * s1 / tarvel;
//     const float a = (tarvel / a_t) * 1.234f;
//     const float pre_tt = 3.0f * dt;
//     const float s_end = s1 + s2;
//     const float kw = 5.0f;
//     const float kc = 5.0f;

//     static float s_ref = 0.0f;
//     static float vel = 0.0f;
//     static int stage = 0;
//     static float vel_ff = 0.0f;
//     static bool change_flag = false;

//     if ((stage == 0) && (s_ref == 0.0f) && (vel == 0.0f))
//     {
//         sword.Arm1.SetTarVelKpKi(4.0f, 0.012f);
//         sword.Arm2.SetTarVelKpKi(3.7f, 0.012f);
//     }

//     const float arm1_pos = sword.Arm1.GetActPos() / 4096.0f;
//     const float arm2_pos = sword.Arm2.GetActPos() / 4096.0f;
//     const float ds1 = start_pos + d * s_ref - arm1_pos;
//     const float ds2 = -start_pos - d * s_ref - arm2_pos;
//     const float ds = arm1_pos + arm2_pos;

//     switch (stage)
//     {
//         case 0:
//             vel += a * dt;
//             if (vel >= tarvel)
//             {
//                 vel = tarvel;
//                 stage = 1;
//             }
//             break;

//         case 1:
//             if (!change_flag)
//             {
//                 sword.Arm1.SetTarVelKpKi(2.0f, 0.01f);
//                 sword.Arm2.SetTarVelKpKi(1.8f, 0.01f);
//                 change_flag = true;
//             }
//             vel = tarvel;
//             if (s_ref >= s_end)
//             {
//                 stage = 2;
//             }
//             break;

//         case 2:
//             vel = 0.0f;
//             sword.Arm1.SetTarPara(0.0f, 0.0f, 0.0f);
//             sword.Arm2.SetTarPara(0.0f, 0.0f, 0.0f);
//             return;

//         default:
//             break;
//     }

//     const float vel_ff_target = (stage == 0) ? (pre_tt * a) : 0.0f;
//     vel_ff += 0.2f * (vel_ff_target - vel_ff);

//     float arm1_vel = d * (vel + vel_ff) + kw * ds1 - kc * ds;
//     float arm2_vel = -d * (vel + vel_ff) + kw * ds2 - kc * ds;
//     arm1_vel = fmaxf(-tarvel - 0.5f, fminf(arm1_vel, tarvel + 0.5f));
//     arm2_vel = fmaxf(-tarvel - 0.5f, fminf(arm2_vel, tarvel + 0.5f));

//     sword.Arm1.SetTarPara(arm1_vel, 0.0f, 0.0f);
//     sword.Arm2.SetTarPara(arm2_vel, 0.0f, 0.0f);

//     if (stage < 2)
//     {
//         s_ref += vel * dt;
//     }
//     if ((stage == 1) && (s_ref >= s_end))
//     {
//         stage = 2;
//     }
// }



//
// case leg_pvt:
//         {
//             if (t1 <= 2.0f)
//             {
//                 float vel = 0.0f;
//                 float pos = 0.01f;
//                 // if (t1 <= 1.0f)
//                 // {
//                 //     pos = t1 * 0.167f;
//                 // }
//                 // else
//                 // {
//                 //     pos = 0.167f;
//                 // }
//                 // if  (t1 >= 1.9f && t1 <= 2.0f)
//                 // {
//                 //     vel = 1.5f;
//                 //     pos = 0.2f;
//                 // }
//                 float angle = pos * 60.0f ;
//                 // const std::array<double,4> outputDeg={{(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f)}};
//                 int errorCode = fourarm2::OK;
//                 auto torque = fourarm2::solve(angle, angle, &errorCode, false);
//                 if (errorCode != fourarm2::OK) 
//                 {
//                     for ( int i = 0; i <= 3; i++)
//                     {
//                         torque[i] = 0;
//                     }
//                     this->logger()->info("leg tor fail {}", errorCode);
//                 } 
//                 leg.LegOne.SetTarPara(vel, pos, torque[i]);
//                 leg.LegTwo.SetTarPara(vel, pos, torque[i]);
//                 leg.LegThree.SetTarPara(vel, pos, torque[i]);
//                 leg.LegFour.SetTarPara(vel, pos, torque[i]);
                
//                 leg.LegOne.SetTarVelKpKi(20, 0);
//                 leg.LegTwo.SetTarVelKpKi(20, 0);
//                 leg.LegThree.SetTarVelKpKi(20, 0);
//                 leg.LegFour.SetTarVelKpKi(20, 0);

//                 leg.LegOne.SetTarPosKpKd(0, 0.5);
//                 leg.LegTwo.SetTarPosKpKd(0, 0.5);
//                 leg.LegThree.SetTarPosKpKd(0, 0.5);
//                 leg.LegFour.SetTarPosKpKd(0, 0.5);
//                 if (t1 <= 1.5f && t1 >= 1.0f)
//                 {
//                      leg.LegOne.SetTarVelKpKi(5, 0);
//                     leg.LegTwo.SetTarVelKpKi(5, 0);
//                     leg.LegThree.SetTarVelKpKi(5, 0);
//                     leg.LegFour.SetTarVelKpKi(5, 0);
//                     leg.LegOne.SetTarPosKpKd(0, 0);
//                     leg.LegTwo.SetTarPosKpKd(0, 0);
//                     leg.LegThree.SetTarPosKpKd(0, 0);
//                     leg.LegFour.SetTarPosKpKd(0, 0);
//                 }
//                 else if (t1 <= 1.9f && t1 >= 1.5f)
//                 {
//                     leg.LegOne.SetTarVelKpKi(0, 0);
//                     leg.LegTwo.SetTarVelKpKi(0, 0);
//                     leg.LegThree.SetTarVelKpKi(0, 0);
//                     leg.LegFour.SetTarVelKpKi(0, 0);
//                     leg.LegOne.SetTarPosKpKd(0, 0);
//                     leg.LegTwo.SetTarPosKpKd(0, 0);
//                     leg.LegThree.SetTarPosKpKd(0, 0);
//                     leg.LegFour.SetTarPosKpKd(0, 0);
//                 }
//                 else if ( t1 >= 1.9f && t1 <= 2.0f)
//                 {
//                     leg.LegOne.SetTarVelKpKi(0, 0);
//                     leg.LegTwo.SetTarVelKpKi(0, 0);
//                     leg.LegThree.SetTarVelKpKi(0, 0);
//                     leg.LegFour.SetTarVelKpKi(0, 0);
//                     leg.LegOne.SetTarPosKpKd(0, 1.5);
//                     leg.LegTwo.SetTarPosKpKd(0, 1.5);
//                     leg.LegThree.SetTarPosKpKd(0, 1.5);
//                     leg.LegFour.SetTarPosKpKd(0, 1.5);
//                 }
               
//             }
//             else 
//             {
//                 t1 = t1 - 2.0f;
//                 float vel = leg.LegNight.MiGetMotorVelByT(t1);
//                 float pos0 = leg.GetHByTheta(leg.LegNight.MiGetMotorRevsByT(t1) * 3.1415/3);
//                 float pos1 = leg.GetRevsByH(pos0 + leg.LegOne.GetDelta());
//                 float pos2 = leg.GetRevsByH(pos0 + leg.LegTwo.GetDelta());
//                 float pos3 = leg.GetRevsByH(pos0 + leg.LegThree.GetDelta());
//                 float pos4 = leg.GetRevsByH(pos0 + leg.LegFour.GetDelta());


//                 // float vel1 = leg.LegOne.MiGetMotorVelByT(t1);
//                 // float vel2 = leg.LegTwo.MiGetMotorVelByT(t1);
//                 // float vel3 = leg.LegThree.MiGetMotorVelByT(t1);
//                 // float vel4 = leg.LegFour.MiGetMotorVelByT(t1);
// //
//             // //
//             //     // float pos1 = leg.LegOne.MiGetMotorRevsByT(t1) + 0.0063f;
//             //     float pos2 = leg.LegTwo.MiGetMotorRevsByT(t1) - 0.021f;
//             // //
//             //     float pos1 = leg.LegOne.MiGetMotorRevsByT(t1) ;
//             //     // float pos2 = leg.LegTwo.MiGetMotorRevsByT(t1) ;
//             //     float pos3 = leg.LegThree.MiGetMotorRevsByT(t1);
//             //     float pos4 = leg.LegFour.MiGetMotorRevsByT(t1);
// //
//                 // if ( vel <= 1.5 && t1 <= 0.1f)
//                 // {
//                 //     vel = 1.5;
//                 // }
//                 // if (pos <= 0.35 && t1 <= 0.1f)
//                 // {
//                 //     pos = 0.35;
//                 // }

//                 // float vel = leg.SinGetMotorVelByT(t1);
//                 // float pos = leg.SinGetMotorRevsByT(t1);
//                 // float vel = 0;
//                 // float pos = 0;
//                 // float kp = 0;
//                 // float kd = 0;
//                 int errorCode = fourarm2::OK;
//                 auto torque = fourarm2::solve(pos1 * 60, pos2 * 60, pos3 * 60, pos4 * 60, &errorCode, true);
//                 if (errorCode != fourarm2::OK) 
//                 {
//                     for ( int i = 0; i <= 3; i++)
//                     {
//                         torque[i] = 0;
//                     }
//                     this->logger()->info("leg tor fail {}", errorCode);
//                 } 
//                 // const std::array<double,4> outputDeg={{pos1 * 60.0, pos2 * 60.0,
//                 //                                        pos3 * 60.0, pos4 * 60.0}};
//                 // // const std::array<double,4> outputDeg={{(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f),(leg.LegOne.GetActPos() * 60.f)}};
                
//                 // // const std::array<double,4> outputDeg={{(leg.LegOne.GetActPos() * 60.f),(leg.LegTwo.GetActPos() * 60.f),(leg.LegThree.GetActPos() * 60.f),(leg.LegFour.GetActPos() * 60.f)}};
//                 // fourarm::Result r=solver.solve(outputDeg,state);
//                 // if(!r.valid) 
//                 // { 
//                 //     r.holdingMotorNm[0] = 0;
//                 //     r.holdingMotorNm[1] = 0;
//                 //     r.holdingMotorNm[2] = 0;    
//                 //     r.holdingMotorNm[3] = 0;
//                 //     this->logger()->info(
//                 //         "leg pvt: invalid solution status:{} inputDeg:[{},{},{},{}] "
//                 //         "maxPositionM:{} maxAngleRad:{}",
//                 //         r.status,
//                 //         outputDeg[0], outputDeg[1], outputDeg[2], outputDeg[3],
//                 //         r.maxPositionM, r.maxAngleRad);
//                 // }
//                 // this->logger()->info("leg pvt t: t1:{} 2:{} 3:{} 4:{}" , r.holdingMotorNm[0], r.holdingMotorNm[1], r.holdingMotorNm[2], r.holdingMotorNm[3]);

        
//                 // float cur = leg.PartPara(t1, 30, 30, 30, 30, 30);
//                 // float kp = leg.PartPara(t1, 4.5, 4.5, 4.5, 4.5, 4.5);
//                 // float a = 40;
//                 // float b = 0.1;
//                 // float kp = leg.PartPara(t1, a, a, a, a, a);
//                 // float kp1 = leg.PartPara(t1, 55, 20, 0.4, 5, 10);
//                 // float kd1 = leg.PartPara(t1, 0.5, 0.1, 1.7, 0.1, 1);
//                 // float kp2 = leg.PartPara(t1, 65, 20, 0.4, 5, 10);
//                 // float kd2 = leg.PartPara(t1, 0.5, 0.1, 1.7, 0.1, 1);
//                 // float kp3 = leg.PartPara(t1, 25, 20, 0.4, 5, 10);
//                 // float kd3 = leg.PartPara(t1, 0.5, 0.1, 1.7, 0.1, 1);
//                 // float kp4 = leg.PartPara(t1, 65, 20, 0.4, 5, 10);
//                 // float kd4 = leg.PartPara(t1, 0.5, 0.1, 1.7, 0.1, 1);
//                 //  float kp1 = leg.PartPara(t1, 25, 20, 0.4, 5, 10);
//                 // float kd1 = leg.PartPara(t1, 1.9, 0.1, 1.7, 0.1, 1);
//                 // float kp2 = leg.PartPara(t1, 25, 20, 0.4, 5, 10);
//                 // float kd2 = leg.PartPara(t1, 1.9, 0.1, 1.7, 0.1, 1);
//                 // float kp3 = leg.PartPara(t1, 25, 20, 0.4, 5, 10);
//                 // float kd3 = leg.PartPara(t1, 2.05, 0.1, 1.7, 0.1, 1);
//                 // float kp4 = leg.PartPara(t1, 25, 20, 0.4, 5, 10);
//                 // float kd4 = leg.PartPara(t1, 1.9, 0.1, 1.7, 0.1, 1);
//                 // // float kd = leg.PartPara(t1, b, b, b, b, b);
// //1225下午之前，电流基本顶着走，发现莫名的|跟上|事件，决定增大d
//                 float kp1 = leg.LegOne.PartPara2(t1, 60, 20, 0.4, 15, 10, 60, 35);
//                 float kd1 = leg.LegOne.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 0.4, 1.5);
//                 float kp2 = leg.LegTwo.PartPara2(t1, 60, 20, 0.4, 15, 10, 60, 35);
//                 float kd2 = leg.LegTwo.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 0.4, 1.5);
//                 float kp3 = leg.LegThree.PartPara2(t1, 60, 20, 0.4, 15, 10, 60, 35);
//                 float kd3 = leg.LegThree.PartPara2(t1, 1.8, 0.1, 1.7, 0.1, 1, 0.4, 1.5);
//                 float kp4 = leg.LegFour.PartPara2(t1, 60, 20, 0.4, 15, 10, 60, 35);
//                 float kd4 = leg.LegFour.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 0.4, 1.5);
// //
//  //wo bu ming bai 
//                 // float kp1 = leg.LegOne.PartPara2(t1, 60, 20, 0.4, 15, 10, 40, 35);
//                 // float kd1 = leg.LegOne.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 1.9, 1.5);
//                 // float kp2 = leg.LegTwo.PartPara2(t1, 60, 20, 0.4, 15, 10, 40, 35);
//                 // float kd2 = leg.LegTwo.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 1.9, 1.5);
//                 // float kp3 = leg.LegThree.PartPara2(t1, 60, 20, 0.4, 15, 10, 40, 35);
//                 // float kd3 = leg.LegThree.PartPara2(t1, 1.8, 0.1, 1.7, 0.1, 1, 1.9, 1.5);
//                 // float kp4 = leg.LegFour.PartPara2(t1, 60, 20, 0.4, 15, 10, 40, 35);
//                 // float kd4 = leg.LegFour.PartPara2(t1, 1.85, 0.1, 1.7, 0.1, 1, 1.9, 1.5);
// //
//                 leg.LegNight.SetActPara(vel, pos0, 0);
//                 leg.LegOne.SetTarPara(vel, pos1, torque[0]);
//                 leg.LegTwo.SetTarPara(vel, pos2, torque[1]);
//                 leg.LegThree.SetTarPara(vel, pos3, torque[2]);
//                 leg.LegFour.SetTarPara(vel, pos4, torque[3]);

//                 // leg.LegOne.SetTarPara(vel, pos, cur);
//                 // leg.LegTwo.SetTarPara(vel, pos, cur);
//                 // leg.LegThree.SetTarPara(vel, pos, cur);
//                 // leg.LegFour.SetTarPara(vel, pos, cur);

//                 leg.LegOne.SetTarVelKpKi(kp1, 0);
//                 leg.LegTwo.SetTarVelKpKi(kp2, 0);
//                 leg.LegThree.SetTarVelKpKi(kp3, 0);
//                 leg.LegFour.SetTarVelKpKi(kp4, 0);

//                 leg.LegOne.SetTarPosKpKd(0, kd1);
//                 leg.LegTwo.SetTarPosKpKd(0, kd2);
//                 leg.LegThree.SetTarPosKpKd(0, kd3);
//                 leg.LegFour.SetTarPosKpKd(0, kd4);
//             }
//             this->logger()->info("leg test: t1:{} pos:{} vel:{}", t1, leg.LegOne.GetActPos(), leg.LegOne.GetTarVel());
//             break;
//         }