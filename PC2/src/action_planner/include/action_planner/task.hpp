/*
 * @Author: 於悦洋 yuyueyang2468@163.com
 * @Date: 2025-11-03 22:04:43
 * @LastEditors: NoCarrot06 1543640290@qq.com
 * @LastEditTime: 2025-11-30 14:57:21
 * @FilePath: /ROBOCON2026_base/src/action_planner/include/action_planner/task.hpp
 * @Description: 
 * 
 * Copyright (c) 2025 by Action, All Rights Reserved. 
 */
#ifndef _TASK_H
#define _TASK_H

#include <rclcpp/rclcpp.hpp>

#define TURN_TOR_TO_CUR  (25.2)

enum upper_task
{
    plate,
    slide,
    arm,
	leg_pos,
	leg_pvt,
    leg_vel,
    leg_test,
    serve,

};

// enum chassis_task
// {
// };

// enum upper_work
// {
// };

// enum chassis_work
// {
// };

// enum step
// {
// };


#endif
