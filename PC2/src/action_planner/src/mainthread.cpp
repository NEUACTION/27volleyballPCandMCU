/*
 * @Author: 於悦�?yuyueyang2468@163.com
 * @Date: 2025-11-03 22:28:09
 * @LastEditors: NoCarrot06 1543640290@qq.com
 * @LastEditTime: 2025-11-30 22:44:17
 * @FilePath: /ROBOCON2026_base/src/action_planner/src/mainthread.cpp
 * @Description: 
 * 
 * Copyright (c) 2025 by Action, All Rights Reserved. 
 */

// ==================== 区域：头文件包含 开�?====================
#include <cstdio>
// 标准输入输出头文�?
#include <chrono>
// C++ 时间库，用于休眠和时间相关操�?
#include <cstdint>
#include <thread>
// 线程库，用于当前线程休眠
#include "action_planner/action_planner_node.hpp"
// 动作规划节点主头文件

// 机器人对象定�?
#include "action_planner/task.hpp"
// 任务定义
#include "action_planner/leg.hpp"
// 腿部控制定义
#include "action_planner/wheel_motor.hpp"
// 轮电机控制定�?
#include "action_planner/sword.hpp"
// 躯干控制定义



// ==================== 区域：头文件包含 结束 ====================

// ==================== 区域：前置函数声====================
void CopyData();
// 声明反馈数据拷贝函数
void AutoCtl();
// 声明自动控制函数
void LegInit(double maxvel, double delta1, double delta2, double travel_angle_deg);
// 声明腿部初始化函数
void SendToCtrl();
// 声明发送控制数据函数
void RecordData();
// 声明数据记录函数
// ==================== 区域：前置函数声�?结束 ====================

// ==================== 区域：全局同步====================
std::mutex mtx;

// 全局互斥锁，用于保护主线程和反馈数据之间的共享数�?
// ==================== 区域：全局同步?结束 ====================



void actionPlannerNode::mainThread()
{

  // ==================== 区域：按运行模式初始化任务状态：run 开�?====================
  if (plannerNode->mode == "run")
  {

  }
  // ==================== 区域：按运行模式初始化任务状态：run 结束 ====================
  SetMode(CtrlModeForUpperTask(plannerNode->UpperTask));
  plannerNode->logger()->info(
      "upper_task={} now_mode={}",
      plannerNode->upper_task_param_,
      GetMode());
    static int waitForReset = 0;

  // ==================== 区域：主循环 开�?====================
  while(1)
  // 主线程无限循�?
  {
    // ==================== 区域�?ms 周期触发判断 开�?====================
    if (time_5msFlag.exchange(false, std::memory_order_acq_rel))
    // 如果 5ms 标志被置位，则进入本周期处理，并原子清除标志
    {
      // ==================== 区域：加锁拷贝反馈数�?开�?====================
      mtx.lock();
      CopyData();
      // 拷贝底层反馈数据到规划器内部对象
      mtx.unlock();
      // ==================== 区域：加锁拷贝反馈数� ====================

      // ==================== 区域：等待雷达位置====================
 
      // ==================== 区域：等待雷达位置 ====================
      SendToCtrl();
      // 发送控制数据到底层
      RecordData();
      // 记录数据
      if ( needinit == 1)
      {
        if ((plannerNode->UpperTask == leg_pos || plannerNode->UpperTask == leg_pvt || 
          plannerNode->UpperTask == leg_vel || plannerNode->UpperTask == leg_test ) && leginit_ok == 0)
        {
          LegInit(1000, 10, 0, 60.0);  // 规划总行程（度），范围 [60, 82)，越界回退到 60
          this->logger()->info("leg init ok");
          leginit_ok = 1;
        }
        needinit = 0;
      }
      // // ==================== 区域：reset 就绪====================
      if (!plannerNode->myFlags.reset_flag)
      {
        if (plannerNode->UpperTask == arm  || plannerNode->UpperTask == serve)
        {
            // sword.Arm1.SetTarPosKpKd(2.5, 0.0005);
            // sword.Arm2.SetTarPosKpKd(2.5, 0.0005);
            // sword.Arm1.SetTarVelKpKi(1, 0.1);
            // sword.Arm2.SetTarVelKpKi(1, 0.1);
            static float slide_pos = SLIDETARPOS;
            sword.Slide.SetTarPara(0.0f, slide_pos, 0.0f);
            if (waitForReset <= 200)
            {
              waitForReset++;
            }
            else
            {
              if(ARMSTARTPOS1 >= 0)
              {
                static float r = 0.0f;
                if(r > -ARMSTARTPOS1)
                {
                  r = r - 0.05f;
                  if(r <= -ARMSTARTPOS1)
                    {
                      r = -ARMSTARTPOS1;
                    }
                }
                if(r <= -ARMSTARTPOS1)
                {
                  r=-ARMSTARTPOS1;
                }
                sword.Arm1.SetTarPara(0, r - 0.01f, 0);
                sword.Arm2.SetTarPara(0, -r + 0.02f, 0);//0.01575
              }
              if(ARMSTARTPOS1 < 0)
              {
                static float r = 0;
                
                if(r < -ARMSTARTPOS1)
                {
                  r = r + 0.05f;
                  if(r >= -ARMSTARTPOS1)
                  {
                    r = -ARMSTARTPOS1; 
                  }
                }
                if(r >= -ARMSTARTPOS1)
                {
                  r = -ARMSTARTPOS1;
                }
                sword.Arm1.SetTarPara(0, r - 0.01f, 0);
                sword.Arm2.SetTarPara(0, -r, 0);
              }
            }
          if(plannerNode->UpperTask == serve)
          {
              
          }
            protection_arm = false;
        }
        plannerNode->logger()->info("waiting for reset...");
        continue;
      }
      // ==================== 区域：等reset 就绪 结束 ====================
     
    // ==================== 区域：自动控制执====================
      start = 1;
      plannerNode->UpperTaskF();
    // 执行上层任务控制
    // plannerNode->ChassisTaskF();
    // 执行底盘任务控制
      // ==================== 区域：自动控制执�?结束 ====================
      plannerNode->logger()->info("mode={}", GetMode());

    }
    else
    {
      // ==================== 区域：非 5ms 周期休眠 ====================
      // 避免空转占满 CPU，同时降低线程调度抖动
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      // 当前线程休眠 1ms
      // ==================== 区域：非 5ms 周期休眠 结束 ====================
    }
  }
  // ==================== 区域：主循环 结束 ====================
}


void CopyData()
{
  // ==================== 区域：拷贝腿电机反馈 开�?====================
  leg.LegOne.SetActPara(
    plannerNode->feedBackFromCtrl.actleg1.motor_vel,
    plannerNode->feedBackFromCtrl.actleg1.motor_pos,
    plannerNode->feedBackFromCtrl.actleg1.motor_cur
  );
  // 设置�?1 的实际速度、位置、电�?

  leg.LegTwo.SetActPara(
    plannerNode->feedBackFromCtrl.actleg2.motor_vel,
    plannerNode->feedBackFromCtrl.actleg2.motor_pos,
    plannerNode->feedBackFromCtrl.actleg2.motor_cur
  );
  // 设置�?2 的实际速度、位置、电�?

  leg.LegThree.SetActPara(
    plannerNode->feedBackFromCtrl.actleg3.motor_vel,
    plannerNode->feedBackFromCtrl.actleg3.motor_pos,
    plannerNode->feedBackFromCtrl.actleg3.motor_cur
  );
  // 设置�?3 的实际速度、位置、电�?

  leg.LegFour.SetActPara(
    plannerNode->feedBackFromCtrl.actleg4.motor_vel,
    plannerNode->feedBackFromCtrl.actleg4.motor_pos,
    plannerNode->feedBackFromCtrl.actleg4.motor_cur
  );
  // 设置�?4 的实际速度、位置、电�?
  // ==================== 区域：拷贝腿电机反馈 结束 ====================

  // ==================== 区域：拷�?sword(�? 电机反馈 开�?====================
  sword.Slide.SetActPara(
    plannerNode->feedBackFromCtrl.actslide.motor_vel,
    plannerNode->feedBackFromCtrl.actslide.motor_pos,
    plannerNode->feedBackFromCtrl.actslide.motor_cur
  );
  // 设置 Slide 的实际速度、位置、电�?

  sword.Plate.SetActPara(
    plannerNode->feedBackFromCtrl.actplate.motor_vel,
    plannerNode->feedBackFromCtrl.actplate.motor_pos,
    plannerNode->feedBackFromCtrl.actplate.motor_cur
  );
  // 设置 Plate 的实际速度、位置、电�?

  sword.Arm1.SetActPara(
    plannerNode->feedBackFromCtrl.actarm1.motor_vel,
    plannerNode->feedBackFromCtrl.actarm1.motor_pos,
    plannerNode->feedBackFromCtrl.actarm1.motor_cur
  );
  // 设置 Arm1 的实际速度、位置、电�?

  sword.Arm2.SetActPara(
    plannerNode->feedBackFromCtrl.actarm2.motor_vel,
    plannerNode->feedBackFromCtrl.actarm2.motor_pos,
    plannerNode->feedBackFromCtrl.actarm2.motor_cur
  );
  // 设置 Arm2 的实际速度、位置、电�?
  // ==================== 区域：拷�?sword 电机反馈 结束 ====================
  wheel[1].ActRunVel = plannerNode->feedBackFromCtrl.actwheel1.vel;
  wheel[1].ActTurnPos = plannerNode->feedBackFromCtrl.actwheel1.pos;
  wheel[2].ActRunVel = plannerNode->feedBackFromCtrl.actwheel2.vel;
  wheel[2].ActTurnPos = plannerNode->feedBackFromCtrl.actwheel2.pos;
  wheel[3].ActRunVel = plannerNode->feedBackFromCtrl.actwheel3.vel;
  wheel[3].ActTurnPos = plannerNode->feedBackFromCtrl.actwheel3.pos;
  wheel[4].ActRunVel = plannerNode->feedBackFromCtrl.actwheel4.vel;
  wheel[4].ActTurnPos = plannerNode->feedBackFromCtrl.actwheel4.pos;

  wheel[1].TarRunVel = plannerNode->feedBackFromCtrl.tarwheel1.vel;
  wheel[1].TarTurnPos = plannerNode->feedBackFromCtrl.tarwheel1.pos;
  wheel[2].TarRunVel = plannerNode->feedBackFromCtrl.tarwheel2.vel;
  wheel[2].TarTurnPos = plannerNode->feedBackFromCtrl.tarwheel2.pos;
  wheel[3].TarRunVel = plannerNode->feedBackFromCtrl.tarwheel3.vel;
  wheel[3].TarTurnPos = plannerNode->feedBackFromCtrl.tarwheel3.pos;
  wheel[4].TarRunVel = plannerNode->feedBackFromCtrl.tarwheel4.vel;
  wheel[4].TarTurnPos = plannerNode->feedBackFromCtrl.tarwheel4.pos;
  // ==================== 区域：拷贝心跳包数据 开�?====================
  plannerNode->heartBags.leg1_hb = plannerNode->feedBackFromCtrl.heartbag.leg1_hb;
  // �?1 2 3 4心跳�?
  plannerNode->heartBags.leg2_hb = plannerNode->feedBackFromCtrl.heartbag.leg2_hb;
  plannerNode->heartBags.leg3_hb = plannerNode->feedBackFromCtrl.heartbag.leg3_hb;
  plannerNode->heartBags.leg4_hb = plannerNode->feedBackFromCtrl.heartbag.leg4_hb;

  plannerNode->heartBags.slide_hb = plannerNode->feedBackFromCtrl.heartbag.slide_hb;
  // 拷贝 Slide 心跳�?
  plannerNode->heartBags.plate_hb = plannerNode->feedBackFromCtrl.heartbag.plate_hb;
  // 拷贝 Plate 心跳�?
  plannerNode->heartBags.arm1_hb = plannerNode->feedBackFromCtrl.heartbag.arm1_hb;
  // 拷贝 Arm1 心跳�?
  plannerNode->heartBags.arm2_hb = plannerNode->feedBackFromCtrl.heartbag.arm2_hb;
  // 拷贝 Arm2 心跳�?

  plannerNode->heartBags.wheel1_hb = plannerNode->feedBackFromCtrl.heartbag.wheel1_hb;
  plannerNode->heartBags.wheel2_hb = plannerNode->feedBackFromCtrl.heartbag.wheel2_hb;
  plannerNode->heartBags.wheel3_hb = plannerNode->feedBackFromCtrl.heartbag.wheel3_hb;
  plannerNode->heartBags.wheel4_hb = plannerNode->feedBackFromCtrl.heartbag.wheel4_hb;


  plannerNode->heartBags.mcu_hb = plannerNode->feedBackFromCtrl.heartbag.mcu_hb;
  // 拷贝 MCU 心跳�?
  plannerNode->heartBags.mcu_to_pc_hb = plannerNode->feedBackFromCtrl.heartbag.mcu_to_pc_hb;
  // 拷贝 MCU �?PC 心跳�?

  // ==================== 区域：拷贝心跳包数据 结束 ====================


  // ==================== 区域：拷�?PPS 姿态与 reset 就绪标志 开�?====================
  // plannerNode->ppsPos.yaw = plannerNode->posData.yaw;
  // 拷贝 PPS 偏航�?

  plannerNode->myFlags.reset_flag = plannerNode->feedBackFromCtrl.mcuflag.reset_flag;

  // 拷贝 reset 就绪标志
  plannerNode->myFlags.only_need_start_flag = plannerNode->feedBackFromCtrl.mcuflag.only_need_start_flag;
  plannerNode->myFlags.serve_button_flag = plannerNode->feedBackFromCtrl.mcuflag.serve_button_flag;
  plannerNode->myFlags.serve_state = plannerNode->feedBackFromCtrl.mcuflag.serve_state;
  plannerNode->myFlags.serve_error = plannerNode->feedBackFromCtrl.mcuflag.serve_error;
  // ==================== 区域：拷�?PPS 姿态与 reset 就绪标志 结束 ====================
}

void LegInit(double maxvel, double delta1, double delta2, double travel_angle_deg)
{
  LEG_MOTOR::SetTravelAngleDeg(travel_angle_deg);
  leg.SetPlateMaxVel(maxvel);
  // leg.LegOne.MiInit(0.01f);
  // leg.LegTwo.MiInit(0.01f);
  // leg.LegThree.MiInit(0.01f);
  // leg.LegFour.MiInit(0.01f);
  leg.LegNight.MiInit(0.33f);
  leg.LegOne.SetDeltaAndStartTime(delta1, 0.5);
  leg.LegTwo.SetDeltaAndStartTime(delta2, 0.5);//时间按秒
  leg.LegThree.SetDeltaAndStartTime(-delta1, 0.5);
  leg.LegFour.SetDeltaAndStartTime(-delta2, 0.5);

}
