#include "user_control.h"
#include "user_usart.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_task.h"
#include "chassis.h"


#include <math.h>

/* 全局变量：设备心跳计数；接收回调清零，周期逻辑递增。 */
Heart_t HB;

/* 全局反馈：以下消息对象由对应驱动器接收解析更新。 */
driverMsg_t leg1Msg, /* 腿部电机 1 反馈；当前接收分支更新。 */
            leg2Msg, /* 腿部电机 2 反馈；当前接收分支更新。 */
            leg3Msg, /* 腿部电机 3 反馈；当前接收分支更新。 */
            leg4Msg, /* 腿部电机 4 反馈；当前接收分支更新。 */
            slideMsg, /* 肩部反馈；接收解析分支当前屏蔽。 */
            plateMsg, /* 肘部反馈；接收解析分支当前屏蔽。 */
            arm1Msg, /* 腕部反馈；接收解析分支当前屏蔽。 */
            arm2Msg; /* 腕部反馈；接收解析分支当前屏蔽。 */

/* 全局目标：以下对象由任务填写，电机控制路径读取。 */
motorTarget_t leg1Tar, /* 腿部电机 1 目标； */
              leg2Tar, /* 腿部电机 2 目标；*/
              leg3Tar, /* 腿部电机 3 目标； */
              leg4Tar, /* 腿部电机 4 目标；*/
              slideTar, plateTar, arm1Tar, arm2Tar;
SteeringWheelTar_t
              wheel1Tar, /* 轮子 1 目标； */
              wheel2Tar, /* 轮子 2 目标； */
              wheel3Tar, /* 轮子 3 目标；。 */
              wheel4Tar; /* 轮子 4 目标；。 */
SteeringWheelMsg_t 
              wheel1Msg, /* 轮子 1 实际； */
              wheel2Msg, /* 轮子 2 ； */
              wheel3Msg, /* 轮子 3 ； */
              wheel4Msg; /* 轮子 4 ；不知道是哪个轮 */             
/* 全局快照：保存一组驱动反馈及采样时刻；由快照接口写入，调用方读取。 */
DriverMsgsSnapshot_t driverMsgs;

/* 全局机器人状态：供各控制任务共享机器人模式与状态；当前启用。 */
gRobot_t gRobot;
float legTarVel = 0;
volatile bool firstok = 0;
// volatile bool  armok = 0;
// volatile bool plateok = 0;
// volatile bool serveok = 0;
// volatile bool legok = 0;
// volatile bool wheelok = 0;
/* 全局电调输出比较值；由 EscControl 写入 TIM8 通道 4，当前启用。 */
int esc = 0;

/* 函数：在临界区内复制驱动反馈并记录系统 Tick；空输出指针时不操作。 */
void User_Control_GetDriverMsgsSnapshot(DriverMsgsSnapshot_t *out)
{
	if (out == NULL)
	{
		return;
	}

	/* 关中断拷贝，避免结构体撕裂（rxTask 正在更新时被读到一半） */
	taskENTER_CRITICAL();
	{
		/* tick 记录快照复制时的 RTOS 时间，供上层判断数据新鲜度。 */
		out->leg1Msg  = leg1Msg;
        out->leg2Msg  = leg2Msg;
        out->leg3Msg  = leg3Msg;
        out->leg4Msg  = leg4Msg;
        out->wheel1Msg  = wheel1Msg;
        out->wheel2Msg  = wheel2Msg;
        out->wheel3Msg  = wheel3Msg;
        out->wheel4Msg  = wheel4Msg;
        out->wheelHB[0] = HB.wheel1;
        out->wheelHB[1] = HB.wheel2;
        out->wheelHB[2] = HB.wheel3;
        out->wheelHB[3] = HB.wheel4;
        out->slideMsg  = slideMsg;
        out->plateMsg  = plateMsg;
        out->arm1Msg  = arm1Msg;
        out->arm2Msg  = arm2Msg;
		out->tick = (uint32_t)xTaskGetTickCount();
	}
	taskEXIT_CRITICAL();
}

/**
 * @brief 初始化
 */
/**
 * @brief 机器人初始化函数
 * 该函数用于初始化机器人各个部件的状态和模式
 * 包括腿部、轮子、肩部、肘部和腕部的初始设置
 */
/* 函数：初始化腿、轮和上肢驱动的使能/模式/清理状态；腿轮默认禁用，上肢关节默认位置模式。 */
void RobotInit(void)
{

    // 初始化腿部1的状态和模式
    leg1Msg.enableState = DISABLE;    // 禁用使能状态
    leg1Msg.driverMode  = DISABLE;    // 禁用驱动模式
    leg1Tar.mode = DISABLE;           // 设置目标模式为禁用
    leg1Tar.last_mode = DISABLE;      // 设置上次模式为禁用
    leg1Msg.enable_error = 0;         // 清除使能错误
    leg1Tar.clean = 0;                // 清除标志位



    // 初始化腿部2的状态和模式
    leg2Msg.enableState = DISABLE;    // 禁用使能状态
    leg2Msg.driverMode  = DISABLE;    // 禁用驱动模式
    leg2Tar.mode = DISABLE;           // 设置目标模式为禁用
    leg2Tar.last_mode = DISABLE;      // 设置上次模式为禁用
    leg2Msg.enable_error = 0;         // 清除使能错误
    leg2Tar.clean = 0;

    leg3Msg.enableState = DISABLE;
    leg3Msg.driverMode  = DISABLE;
    leg3Tar.mode = DISABLE;
    leg3Tar.last_mode = DISABLE;
    leg3Msg.enable_error = 0;
    leg3Tar.clean = 0;
    
    leg4Msg.enableState = DISABLE;
    leg4Msg.driverMode  = DISABLE;
    leg4Tar.mode = DISABLE;
    leg4Tar.last_mode = DISABLE;
    leg4Msg.enable_error = 0;
    leg4Tar.clean = 0;



    slideMsg.enableState = DISABLE;//AsK
    slideMsg.driverMode  = POS_MODE;
    slideTar.mode = POS_MODE;
    slideTar.last_mode = POS_MODE;
    slideMsg.enable_error = 0;
    slideTar.clean = 0;

    plateMsg.enableState = DISABLE;
    plateMsg.driverMode  = POS_MODE;
    plateTar.mode = POS_MODE;
    plateTar.last_mode = POS_MODE;
    plateTar.clean = 0;

    arm1Msg.enableState = DISABLE;
    arm1Msg.driverMode  = POS_MODE;
    arm1Tar.mode = POS_MODE;
    arm1Tar.last_mode = POS_MODE;
    arm1Tar.clean = 0;

    arm2Msg.enableState = DISABLE;
    arm2Msg.driverMode  = POS_MODE;
    arm2Tar.mode = POS_MODE;
    arm2Tar.last_mode = POS_MODE;
    arm2Tar.clean = 0;
}

/**
 * @brief IO口控制
 */
/* 函数：GPIO 控制预留入口；当前函数体为空，未执行具体输出控制。 */
void GPIOControl(void)
{

}

/**
 * @brief damiao控制指令
 * @param hfdcan CAN总线
 * @param driverNum 驱动器ID
 * @param driverTarget 驱动器期望
 */
/* 函数：按目标模式变化切换达妙电机使能状态，否则发送位置/速度目标；当前用于达妙驱动路径。 */
// void DMControl(FDCAN_HandleTypeDef *hfdcan, uint32_t driverNum, motorTarget_t *driverTarget)
// {
//     if(driverTarget->mode != driverTarget->last_mode)
//     {
//         if(driverTarget->mode == 0)
//         {
//             DMDisable(hfdcan, driverNum, DM_POS_MODE);
//         }
//         else
//         {
//             DMEnable(hfdcan, driverNum, DM_POS_MODE);
//         }
//         driverTarget->last_mode = driverTarget->mode;
//     }
//     else
//     {
//         DMPosCtrl(hfdcan, driverNum, driverTarget->pos, driverTarget->vel);
//     }
// }

/* One owner for all wheel targets. Never send generic motor SILENCE to wheels. */
static bool SendWheels(void)
{
    static const uint8_t id[] = {WHEEL1, WHEEL2, WHEEL3, WHEEL4};
    SteeringWheelTar_t *tar[] = {&wheel1Tar, &wheel2Tar, &wheel3Tar, &wheel4Tar};
    bool ok = true;
    for (int i = 0; i < 4; ++i)
    {
        tar[i]->vel = chassis.out[i].rps;
        tar[i]->pos = chassis.out[i].deg;
        tar[i]->hsv = (HSV_Cmd){chassis.state == CH_FAULT ? 0 : 60, 255, 80};
        if (SteeringWheelCtrl(&hfdcan1, id[i], tar[i]->vel, tar[i]->pos, tar[i]->hsv))
            ok = false;
    }
    return ok;
}

/* 每周期返回是否由底盘接管。返回 true 时，主任务跳过本周期上层机构控制。 */
bool ChassisControl(void)
{
    static uint32_t last_tick;
    /* acquired 记录是否已接管，local 记录接管时是否为独立调试，跨周期保留。 */
    static bool acquired, local;
    /* stopping 是剩余停车发送次数，held 的低四位分别记录四轮是否已锁定初始车轮航向角。 */
    static uint8_t stopping, held;
    const SteeringWheelMsg_t *m[] = {&driverMsgs.wheel1Msg, &driverMsgs.wheel2Msg, &driverMsgs.wheel3Msg, &driverMsgs.wheel4Msg};
    ChWheel a[4];
    bool fresh = true;
    uint32_t now = driverMsgs.tick;
    taskENTER_CRITICAL();
    /* 读取控制模式、安全保护和启动标志，供本周期判断。 */
    const bool standalone = !gRobot.pc_seen && gRobot.mode == 0;
    const bool pc_wheel = gRobot.mode == WHEEL && gRobot.pc_seen;
    const bool pc_ok = pc_wheel && HB.PC <= 20;
    const bool safe = !gRobot.protectionActive;
#if RUN_MODE == ROBOT_MODE
    const bool start = gRobot.start == 1;
#endif
    taskEXIT_CRITICAL();

    /* 1. 当前不是独立调试或PC舵轮模式时，把控制权交回上层任务。 */
    if (!acquired && !standalone && !pc_wheel)
    {
        chassis_cmd.enable = chassis_cmd.go = 0;
        return false;
    }
    /* 2. 底盘未使能时清除新目标；PC舵轮模式下仍阻止上层机构同时控制。 */
    if (!acquired && chassis_cmd.enable != 1)
    {
        chassis_cmd.go = 0;
        if (pc_wheel) firstok = gRobot.reset_flag = false;
        return pc_wheel;
    }
    if (!acquired)
    {
        if (!safe || (!standalone && !pc_ok))
        {
            chassis_cmd.enable = chassis_cmd.go = 0;
            firstok = gRobot.reset_flag = false;
            return true;
        }
        /* 首次接管前检查保护和PC心跳；通过后记录控制来源。 */
        local = standalone;
        acquired = true;
        held = 0;
        last_tick = now;
    }
    /* 控制来源切换或正在停车时，先撤销底盘使能。 */
    if ((local && !standalone) || (!local && !pc_wheel))
    {
        chassis_cmd.enable = 0;
    }
    if (stopping) chassis_cmd.enable = 0;

    for (int i = 0; i < 4; ++i)
    {
        /* 3. 按轮号读取四轮反馈；有一轮未收到新鲜的角度和转速反馈，就不使用整组数据。 */
        a[i] = (ChWheel){m[i]->pos, m[i]->vel};
        if (!m[i]->valid || now - m[i]->rx_tick > pdMS_TO_TICKS(CHASSIS_FEEDBACK_MS))
            fresh = false;
    }

    /* 4. 运行或独立倒计时期间，控制周期超过 10 ms 就停止。 */
    ChState before = chassis.state;
    bool checkPeriod = before == CH_RUN;
#if RUN_MODE == CHASSIS_TEST
    checkPeriod = checkPeriod || before == CH_READY;
#endif
    if (checkPeriod && now - last_tick > pdMS_TO_TICKS(10))
    {
        ChassisFault(CH_TIMING);
    }
    last_tick = now;
    /* 5. 独立模式回零后倒计时，整车模式按原启动信号控制。 */
#if RUN_MODE == CHASSIS_TEST
    bool beep = ChassisTestStep(a, fresh, safe && standalone, now * portTICK_PERIOD_MS);
#else
    ChassisStep(a, fresh, safe && (local ? standalone : pc_ok), local || start);
#endif
    /* 准备时保存各轮当前航向；关闭或故障时也保持最后的实测航向。 */
    for (int i = 0; i < 4; ++i)
    {
        bool capture = chassis.state == CH_PREPARE && !(held & (1U << i));
        bool stopping_now = before != chassis.state && (chassis.state == CH_OFF || chassis.state == CH_FAULT);
        if ((capture || stopping_now) && m[i]->valid && now - m[i]->rx_tick <= pdMS_TO_TICKS(CHASSIS_FEEDBACK_MS) &&
            fabsf(a[i].deg) <= 60000)
        {
            chassis.out[i].deg = a[i].deg;
            /* 将第 i 位置 1，准备期间不再反复覆盖该轮的初始车轮航向角。 */
            held |= 1U << i;
        }
    }

    /* 6. 发送四轮目标；关闭后继续发送约100ms零轮速，再释放底盘控制权。 */
    if (chassis.state == CH_OFF && !stopping) stopping = 20;
    if (!SendWheels())
    {
        /* 发送失败时清零轮速并记录故障，再尝试发送停车指令。 */
        ChassisFault(CH_QUEUE);
        SendWheels();
    }
    else if (stopping && --stopping == 0)
    {
        acquired = false;
    }
#if RUN_MODE == CHASSIS_TEST
    /* PC6 高电平响。倒计时结束、撤销使能或发生故障时立即关闭。 */
    if (beep && chassis.state == CH_READY) BEEP_ON;
    else BEEP_OFF;
#endif
    firstok = gRobot.reset_flag = chassis.state == CH_READY ||
              chassis.state == CH_RUN || chassis.state == CH_DONE;
    return true;
}


/**
 * @brief 驱动器控制指令
 * @param hfdcan CAN总线
 * @param driverNum 驱动器ID
 * @param driverTarget 驱动器期望
 * @param driverMsg 驱动器消息
 */
/* 函数：处理普通驱动器使能和速度/位置/PVT命令；mode 0-3 选择禁用、速度、位置、PVT，旧的备选逻辑保持屏蔽。 */
void DriverControl(FDCAN_HandleTypeDef *hfdcan, uint32_t driverNum, motorTarget_t *driverTarget, driverMsg_t *driverMsg)
{
	HAL_StatusTypeDef debug_tx_status = HAL_OK;
	uint8_t debug_action = 0U;
    
	/* 当前 mode 与 last_mode 用于模式切换；反馈 enableState 和错误计数决定是否重发使能状态。 */
	if(driverTarget->mode != driverTarget->last_mode)
	{
        //控制状态切换
		if(driverTarget->mode == 0)
		{
			debug_tx_status = SetStateAndPosCtrl(hfdcan, PTP_MODE, driverNum, DISABLE, driverTarget->pos  );
			debug_action = 1U;
		}
		if(driverTarget->last_mode == 0)
		{
			debug_tx_status = SetStateAndPosCtrl(hfdcan, PTP_MODE, driverNum, ENABLE, driverTarget->pos  );
			debug_action = 2U;
		}

        //控制模式切换
        if (driverTarget->mode == 1)
        {
			debug_tx_status = SetDriverMode(hfdcan, PTP_MODE, driverNum, VEL_MODE, driverTarget->pos  );
			debug_action = 3U;
        }
        if (driverTarget->mode == 2)
        {
			debug_tx_status = SetDriverMode(hfdcan, PTP_MODE, driverNum, POS_MODE, driverTarget->pos  );
			debug_action = 3U;
        }
        if (driverTarget->mode == 3)
        {
			debug_tx_status = SetDriverMode(hfdcan, PTP_MODE, driverNum, PVT_MODE, driverTarget->pos );
			debug_action = 3U;
        }

		driverTarget->last_mode = driverTarget->mode;
	}
    else if (driverMsg->enableState == 0 && driverTarget->mode != 0)
    {
        driverMsg->enable_error++;
		debug_tx_status = SetStateAndPosCtrl(hfdcan, PTP_MODE, driverNum, ENABLE, driverTarget->pos  );
		debug_action = 2U;
    }
    else if (driverMsg->enableState == 1 && driverTarget->mode == 0)
    {
		debug_tx_status = SetStateAndPosCtrl(hfdcan, PTP_MODE, driverNum, DISABLE, driverTarget->pos  );
		debug_action = 1U;
    }
    else
    {
        switch (driverTarget->mode)
        {
            case 0:
            {
				debug_tx_status = ReadPVT(hfdcan, PTP_MODE, driverNum);
				debug_action = 8U;
                break;
            }
            case 1:
            {
                // if (driverMsg->enableState == 0)//AsK
                // {
                //     SetDriverState(hfdcan, PTP_MODE, driverNum, ENABLE);
                // }
                // else
                // {
                //     if (driverTarget->vel_kp != driverTarget->last_vel_kp || driverTarget->vel_ki != driverTarget->last_vel_ki)
                //     {
                //         SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget->vel_kp, driverTarget->vel_ki);
                //         driverTarget->last_vel_kp = driverTarget->vel_kp;
                //         driverTarget->last_vel_ki = driverTarget->vel_ki;
                //     }
                //     else
                //     {
                //         VelCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget->vel * 4096.f), driverTarget->tor);
                //     }
                // }
                if (driverTarget->vel_kp != driverTarget->last_vel_kp || driverTarget->vel_ki != driverTarget->last_vel_ki)
                {
					debug_tx_status = SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget->vel_kp, driverTarget->vel_ki, driverTarget->clean);//AsK
					debug_action = 4U;
                    driverTarget->last_vel_kp = driverTarget->vel_kp;
                    driverTarget->last_vel_ki = driverTarget->vel_ki;
                }
                else
                {
					debug_tx_status = VelCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget->vel * 4096.f), driverTarget->tor, driverTarget->clean);//AsK
					debug_action = 5U;
                }
                break;
            }
            case 2:
            {
                // if (driverMsg->enableState == 0)
                // {
                //     SetDriverState(hfdcan, PTP_MODE, driverNum, ENABLE);
                // }
                // else
                // {
                //     if (driverTarget->vel_kp != driverTarget->last_vel_kp || driverTarget->vel_ki != driverTarget->last_vel_ki)
                //     {
                //         SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget->vel_kp, driverTarget->vel_ki);
                //         driverTarget->last_vel_kp = driverTarget->vel_kp;
                //         driverTarget->last_vel_ki = driverTarget->vel_ki;
                //     }
                //     else
                //     {
                //         PosCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget->pos * 4096.f), driverTarget->pos_kp, driverTarget->pos_kd);
                //     }
                // }

                if (driverTarget->vel_kp != driverTarget->last_vel_kp || driverTarget->vel_ki != driverTarget->last_vel_ki)
                {
					debug_tx_status = SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget->vel_kp, driverTarget->vel_ki, driverTarget->clean);
					debug_action = 4U;
                    driverTarget->last_vel_kp = driverTarget->vel_kp;
                    driverTarget->last_vel_ki = driverTarget->vel_ki;
                }
                else
                {
					debug_tx_status = PosCtrl(hfdcan, PTP_MODE, driverNum, driverTarget->pos, driverTarget->pos_kp, driverTarget->pos_kd);
					debug_action = 6U;
                }
                break;
            }
            case 3:
            {
				debug_tx_status = PVTCtrl(hfdcan, driverNum, driverTarget->pos, driverTarget->vel, driverTarget->mit_kp, driverTarget->mit_kd, driverTarget->tor);
				debug_action = 7U;
                break;
            }
            default:
            {
                
                break;
            }
        }

    }

	if (driverNum == PLATE)
	{
		static uint32_t debug_count = 0U;
		if ((++debug_count % 20U) == 0U || debug_tx_status != HAL_OK)
		{
			UserFDCAN_TxStats_t fd3_stats = {0};
			User_FDCAN_GetTxStats(&fd3_stats);
			// DEBUG("PLATE_CTRL,act=%u,tx=%d,robot=%u,start=%u,firstok=%u,mode=%u/%u,en=%u,fbmode=%u,enerr=%u,vel=%.3f,cmd=%ld,fbpos=%ld,fbvel=%ld,kp=%.3f,ki=%.3f,lastkp=%.3f,lastki=%.3f,err=%u,fd3q=%lu,qdrop=%lu,halok=%lu,halerr=%lu,halcode=0x%08lx,state=%lu,busoff=%lu,txfree=%lu,tec=%lu,rec=%lu,recpass=%lu,lec=%lu,dlec=%lu,actv=%lu,warn=%lu,protooff=%lu,failid=0x%03lx\r\n",
			// 	  (unsigned int)debug_action, (int)debug_tx_status,
			// 	  (unsigned int)gRobot.mode, (unsigned int)gRobot.start, (unsigned int)firstok,
			// 	  (unsigned int)driverTarget->mode, (unsigned int)driverTarget->last_mode,
			// 	  (unsigned int)driverMsg->enableState, (unsigned int)driverMsg->driverMode,
			// 	  (unsigned int)driverMsg->enable_error, (double)driverTarget->vel,
			// 	  (long)((int32_t)(driverTarget->vel * 4096.f)), (long)((int32_t)driverMsg->pos),
			// 	  (long)((int32_t)driverMsg->vel), (double)driverTarget->vel_kp,
			// 	  (double)driverTarget->vel_ki, (double)driverTarget->last_vel_kp,
			// 	  (double)driverTarget->last_vel_ki, (unsigned int)driverMsg->error,
			// 	  (unsigned long)fd3_stats.queued, (unsigned long)fd3_stats.queue_dropped,
			// 	  (unsigned long)fd3_stats.hal_ok, (unsigned long)fd3_stats.hal_failed,
			// 	  (unsigned long)fd3_stats.hal_error, (unsigned long)fd3_stats.hal_state,
			// 	  (unsigned long)fd3_stats.bus_off_events, (unsigned long)fd3_stats.tx_fifo_free,
			// 	  (unsigned long)fd3_stats.tx_error_count, (unsigned long)fd3_stats.rx_error_count,
			// 	  (unsigned long)fd3_stats.rx_error_passive, (unsigned long)fd3_stats.last_protocol_error,
			// 	  (unsigned long)fd3_stats.data_protocol_error, (unsigned long)fd3_stats.protocol_activity,
			// 	  (unsigned long)fd3_stats.protocol_warning, (unsigned long)fd3_stats.protocol_bus_off,
			// 	  (unsigned long)fd3_stats.last_failed_std_id);
		}
	}
}

/**
 * @brief 心跳包计数
 */
/* 函数：将所有执行器和通信心跳计数饱和递增至 201；周期调用以便接收侧清零。 */
void HB_Add(void)
{
	if(HB.leg1 <= 200)HB.leg1 ++;
    if(HB.leg2 <= 200)HB.leg2 ++;
    if(HB.leg3 <= 200)HB.leg3 ++;
    if(HB.leg4 <= 200)HB.leg4 ++;
    if(HB.wheel1 <= 200)HB.wheel1 ++;
    if(HB.wheel2 <= 200)HB.wheel2 ++;
    if(HB.wheel3 <= 200)HB.wheel3 ++;
    if(HB.wheel4 <= 200)HB.wheel4 ++;
    if(HB.slide <= 200)HB.slide ++;
    if(HB.plate <= 200)HB.plate ++;
    if(HB.arm1 <= 200)HB.arm1 ++;
    if(HB.arm2 <= 200)HB.arm2 ++;
	if(HB.PC <= 200)HB.PC ++;
    if(HB.op <= 200)HB.op ++;
}

/**
 * @brief 驱动器复位
 * @return 是否复位完成（可以开始正常控制了）
 */
/* 函数：轮询四条腿的回零完成标志；旧的直接复位及肘腕回零代码处于注释屏蔽状态。 */
bool reset_control(void)
{
    switch (gRobot.mode)
    {
        //所有分支都使用静态 reset_stage；切换机器人模式后，某些分支的阶段不会重置。
        //反馈标志可能保留之前的成功状态，开始复位时未主动清零，存在旧状态误判风险
        case LEGPVT://都是腿，顺延用
        case LEGVEL:
        case LEGPOSE:
        {
            static uint8_t reset_stage = 0U;
            static uint32_t reset_poll_count = 0U;
            HAL_StatusTypeDef reset_enable_status1 = HAL_OK, reset_enable_status2 = HAL_OK, reset_enable_status3 = HAL_OK, reset_enable_status4 = HAL_OK;
            HAL_StatusTypeDef reset_query_status1 = HAL_OK, reset_query_status2 = HAL_OK, reset_query_status3 = HAL_OK, reset_query_status4 = HAL_OK;
        
            if (reset_stage == 0U)
            {
                reset_enable_status1 = SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                reset_enable_status2 = SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                reset_enable_status3 = SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                reset_enable_status4 = SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);
                if (reset_enable_status1 == HAL_OK && reset_enable_status2 == HAL_OK && reset_enable_status3 == HAL_OK && reset_enable_status4 == HAL_OK) reset_stage = 2U;
            }
            else if((!leg1Msg.reset_pos_ok_flag || !leg2Msg.reset_pos_ok_flag || !leg3Msg.reset_pos_ok_flag || !leg4Msg.reset_pos_ok_flag )&& reset_stage == 2U)
            {
                
                reset_query_status1 = IfResetOkFlag(&hfdcan1,PTP_MODE,LEG1);
                reset_query_status2 = IfResetOkFlag(&hfdcan1,PTP_MODE,LEG2);
                reset_query_status3 = IfResetOkFlag(&hfdcan1,PTP_MODE,LEG3);
                reset_query_status4 = IfResetOkFlag(&hfdcan1,PTP_MODE,LEG4);
            }

            
            // if ((++reset_poll_count % 20U) == 0U)
            // {
            //     DEBUG("LEGPOSE_RESET_TX,count=%lu,stage=%u,can=0x%03X,en1_tx=%d,en2_tx=%d,en3_tx=%d,en4_tx=%d,query1_tx=%d,query2_tx=%d,query3_tx=%d,query4_tx=%d,fb1=%u,fb2=%u,fb3=%u,fb4=%u\r\n",
            //         (unsigned long)reset_poll_count,
            //         (unsigned int)reset_stage,
            //         (unsigned int)0x301U,          /* 请按实际 LEG 对应的 CAN ID 修改 */
            //         (int)reset_enable_status1, (int)reset_enable_status2, (int)reset_enable_status3, (int)reset_enable_status4,
            //         (int)reset_query_status1, (int)reset_query_status2, (int)reset_query_status3, (int)reset_query_status4,
            //         (unsigned int)leg1Msg.reset_pos_ok_flag,
            //         (unsigned int)leg2Msg.reset_pos_ok_flag,
            //         (unsigned int)leg3Msg.reset_pos_ok_flag,
            //         (unsigned int)leg4Msg.reset_pos_ok_flag);
            // }
            
            if(leg1Msg.reset_pos_ok_flag && leg2Msg.reset_pos_ok_flag && leg3Msg.reset_pos_ok_flag && leg4Msg.reset_pos_ok_flag)
            {
                SetDriverState(&hfdcan1, PTP_MODE, LEG1, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG2, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG3, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG4, DISABLE);
                return true;
            }
            else 
            {
                return false;
            } 
        }
        case ARM:
        {
            static uint8_t reset_stage = 0U;
            HAL_StatusTypeDef reset_enable_status1 = HAL_OK, reset_enable_status2 = HAL_OK;
            HAL_StatusTypeDef reset_query_status1 = HAL_OK, reset_query_status2 = HAL_OK;
        
            if (reset_stage == 0U)
            {
                reset_enable_status1 = SetDriverState(&hfdcan3, PTP_MODE, ARM1, ENABLE);
                reset_enable_status2 = SetDriverState(&hfdcan3, PTP_MODE, ARM2, ENABLE);
                if (reset_enable_status1 == HAL_OK && reset_enable_status2 == HAL_OK) reset_stage = 2U;
            }
            else if((!arm1Msg.reset_pos_ok_flag || !arm2Msg.reset_pos_ok_flag )&& reset_stage == 2U)
            {
                reset_query_status1 = IfResetOkFlag(&hfdcan3, PTP_MODE, ARM1);
                // reset_query_status2 = IfResetOkFlag(&hfdcan3, PTP_MODE, ARM2);
            }
            static uint32_t reset_poll_count = 0U;
            if ((++reset_poll_count % 20U) == 0U)
            {
                // DEBUG("ARM_RESET_TX,count=%lu,stage=%u,can=0x303,en1_tx=%d,en2_tx=%d,query1_tx=%d,query2_tx=%d,fb1=%u,fb2=%u\r\n",
                //     (unsigned long)reset_poll_count,
                //     (unsigned int)reset_stage,
                //     (int)reset_enable_status1, (int)reset_enable_status2,
                //     (int)reset_query_status1, (int)reset_query_status2,
                //     (unsigned int)arm1Msg.reset_pos_ok_flag,
                //     (unsigned int)arm2Msg.reset_pos_ok_flag);
            }
            if(arm1Msg.reset_pos_ok_flag )//&& arm2Msg.reset_pos_ok_flag
            {
                SetDriverZero(&hfdcan3, PTP_MODE, ARM2);
                return true;
            }
            else 
            {
                return false;
            } 

        }
        case OSLIDE:
        {
            static uint8_t reset_stage = 0U;
            HAL_StatusTypeDef reset_enable_status = HAL_OK;
            HAL_StatusTypeDef reset_cmd_status = HAL_OK;
            
            HAL_StatusTypeDef reset_query_status = HAL_OK;
            if (reset_stage == 0U)
            {
                reset_enable_status = SetDriverState(&hfdcan3, PTP_MODE, SLIDE, ENABLE);
                if (reset_enable_status == HAL_OK) reset_stage = 1U;
            }
            else if (reset_stage == 1U)
            {
                reset_cmd_status = ResetDriver(&hfdcan3, PTP_MODE, SLIDE);
                if (reset_cmd_status == HAL_OK) reset_stage = 2U;
            }
            else if(!slideMsg.reset_pos_ok_flag && reset_stage == 2U)
            {
                reset_query_status = IfResetOkFlag(&hfdcan3,PTP_MODE, SLIDE);
            }
            if(slideMsg.reset_pos_ok_flag)
            {
                return true;
            }
            else 
            {
                return false;
            } 
        }
        case OPLATE:
        {
            static uint8_t reset_stage = 0U;
            HAL_StatusTypeDef reset_enable_status = HAL_OK;
            HAL_StatusTypeDef reset_cmd_status = HAL_OK;
            
            HAL_StatusTypeDef reset_query_status = HAL_OK;
            if (reset_stage == 0U)
            {
                reset_enable_status = SetDriverState(&hfdcan3, PTP_MODE, PLATE, ENABLE);
                if (reset_enable_status == HAL_OK) reset_stage = 1U;
            }
            else if (reset_stage == 1U)
            {
                reset_cmd_status = ResetDriver(&hfdcan3, PTP_MODE, PLATE);
                if (reset_cmd_status == HAL_OK) reset_stage = 2U;
            }
            else if(!plateMsg.reset_pos_ok_flag && reset_stage == 2U)
            {
                reset_query_status = IfResetOkFlag(&hfdcan3,PTP_MODE, PLATE);
            }

            // static uint32_t reset_poll_count = 0U;
            // if ((++reset_poll_count % 200U) == 0U)
            // {
            //     DEBUG("PLATE_RESET_TX,count=%lu,stage=%u,can=0x303,en_tx=%d,reset_tx=%d,query_tx=%d,feedback=%u\r\n",
            //           (unsigned long)reset_poll_count,
            //           (unsigned int)reset_stage,
            //           (int)reset_enable_status, (int)reset_cmd_status,
            //           (int)reset_query_status,
            //           (unsigned int)plateMsg.reset_pos_ok_flag);
            // }
            
            if(plateMsg.reset_pos_ok_flag)
            {
                return true;
            }
            else 
            {
                return false;
            } 
        }
        case SERVE:
        {
            static uint8_t reset_stage = 0U;
            DEBUG("%d %d %d\r\n", reset_stage, arm1Msg.reset_pos_ok_flag, arm2Msg.reset_pos_ok_flag);
            if (reset_stage == 0U)
            {
                if (!plateMsg.enableState)
                {
                    SetDriverState(&hfdcan3, PTP_MODE, PLATE, ENABLE);
                }
                if (!arm1Msg.enableState)
                {
                    SetDriverState(&hfdcan3, PTP_MODE, ARM1, ENABLE);
                }
                if (!arm2Msg.enableState)
                {
                    SetDriverState(&hfdcan3, PTP_MODE, ARM2, ENABLE);
                }

                if (plateMsg.enableState && arm1Msg.enableState &&
                    arm2Msg.enableState)
                {
                    reset_stage = 1U;
                }

                return false;
            }
            else if (reset_stage == 1U)
            {
                if (ResetDriver(&hfdcan3, PTP_MODE, PLATE) == HAL_OK)
                {
                    reset_stage = 2U;
                }

                return false;
            }
            else if (reset_stage == 2U)
            {
                if (!plateMsg.reset_pos_ok_flag)
                {
                    IfResetOkFlag(&hfdcan3, PTP_MODE, PLATE);
                }
                if (!arm1Msg.reset_pos_ok_flag)
                {
                    IfResetOkFlag(&hfdcan3, PTP_MODE, ARM1);
                }

                if (plateMsg.reset_pos_ok_flag && arm1Msg.reset_pos_ok_flag)
                {
                    if(SetDriverZero(&hfdcan3, PTP_MODE, ARM2) == HAL_OK)
                    {
                        static uint8_t cnt_3 = 0;
                        cnt_3++;
                        if(cnt_3 >= 100)
                        {
                            cnt_3 = 100;
                            return true;
                        }
                    }

                }

                return false;
            }

            return false;
        }
        default:
        {
            return false;
        }
    }
}
void changeMode()
{   
    if (firstok == 0)
    {
        switch (gRobot.mode)
        {
            case LEGVEL:
            {
                static bool waiting_flag = 0;
                static uint32_t waiting_cnt = 0;
                if(!waiting_flag)//不确定必要性
                {
                    waiting_cnt++;
                    if(waiting_cnt > 100)
                    {
                        waiting_flag = 1;
                    }//SILICEN在循环里
                }
                else
                {
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , VEL_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , VEL_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , VEL_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , VEL_MODE ,0);

                    
                    SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);

                    // SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    // SetDriverState(&hfdcan1, PTP_MODE, LEG2, DISABLE);
                    // SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    // SetDriverState(&hfdcan1, PTP_MODE, LEG4, DISABLE);
                    
                    firstok = 1;
                }
                break;
            }
            case LEGPVT:
            {
                static bool waiting_flag = 0;
                static uint32_t waiting_cnt = 0;
                if(!waiting_flag)//不确定必要性
                {
                    waiting_cnt++;
                    if(waiting_cnt > 100)
                    {
                        waiting_flag = 1;
                    }
                }
                else
                {
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , PVT_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , PVT_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , PVT_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , PVT_MODE ,0);

                    
                    SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);
                  
                    firstok = 1;
                }
                break;

            }
            case LEGPOSE:
            {
                static bool waiting_flag = 0;
                static uint32_t waiting_cnt = 0;
                if(!waiting_flag)//不确定必要性
                {
                    waiting_cnt++;
                    if(waiting_cnt > 100)
                    {
                        waiting_flag = 1;
                    }
                }
                else
                {
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , POS_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , POS_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , POS_MODE ,0);
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , POS_MODE ,0);

                    
                    SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);
                    
                    firstok = 1;
                }
                break;
            }
            case ARM:
            {
                // DriverControl(&hfdcan3, ARM1, &arm1Tar, &arm1Msg);
                // DriverControl(&hfdcan3, ARM2, &arm2Tar, &arm2Msg);
                
                PosCtrl(&hfdcan3, PTP_MODE, ARM1, arm1Tar.pos, 1.2f, -1);
                PosCtrl(&hfdcan3, PTP_MODE, ARM2, arm2Tar.pos, 1.2f, -1);
                // DEBUG("TARPOS%f %f %f %f %d %d\r\n", arm1Tar.pos, arm2Tar.pos, arm1Msg.pos, arm2Msg.pos, arm1Msg.reset_pos_ok_flag, arm2Msg.reset_pos_ok_flag);
                static uint32_t waiting_cnt = 0;
                if (fabs(arm1Msg.pos - arm1Tar.pos) <= 0.02f)
                {
                    waiting_cnt++;
                    if (waiting_cnt >= 200)
                    {
                        waiting_cnt = 201;
                        arm1Tar.mode = VEL_MODE;
                        arm2Tar.mode = VEL_MODE;
                        SetDriverMode(&hfdcan3, PTP_MODE, ARM1, VEL_MODE, 0.0f);
                        SetDriverMode(&hfdcan3, PTP_MODE, ARM2, VEL_MODE, 0.0f);
                        if(arm1Msg.driverMode == 1 && arm2Msg.driverMode ==1)
                        {
                            firstok = 1;
                            SetBeep(100);
                        }
                        else
                        {
                            arm1Tar.mode = VEL_MODE;
                            arm2Tar.mode = VEL_MODE;
                            SetDriverMode(&hfdcan3, PTP_MODE, ARM1, VEL_MODE, 0.0f);
                            SetDriverMode(&hfdcan3, PTP_MODE, ARM2, VEL_MODE, 0.0f);
                        }
                    }
                }

                break;
            }

            case OSLIDE:
            {
            
                firstok = 1;
                break;
            }
            case OPLATE:
            {

                static bool waiting_flag = 0;
                static uint32_t waiting_cnt = 0;
                if(!waiting_flag)
                {
                    waiting_cnt++;
                    if(waiting_cnt > 1000)
                    {
                        waiting_flag = 1;

                    }
                }
                else
                {
                    firstok = 1;
                    plateTar.mode = 1;
                }
                DriverControl(&hfdcan3, PLATE, &plateTar, &plateMsg);
                break;
            }
            case SERVE:
            {
                
                PosCtrl(&hfdcan3, PTP_MODE, ARM1, arm1Tar.pos, 1.2f, -1);
                PosCtrl(&hfdcan3, PTP_MODE, ARM2, arm2Tar.pos, 1.2f, -1);
            
                static uint32_t waiting_cnt = 0;
                static bool waiting_flag = 0;
                static int startCount = 0;
                if (gRobot.change_mode)
                {
                    waiting_cnt = 0;
                    waiting_flag = 0;
                    startCount = 0;
                }
                if(!waiting_flag)
                {
                    if (fabs(arm1Msg.pos - arm1Tar.pos) <= 0.03f)
                    {
                        waiting_cnt++;
                        if (waiting_cnt >= 200)
                        {
                            waiting_cnt = 201;
                            waiting_flag = 1;
                            SetBeep(100);
                        }
                    }
                }

                if (waiting_flag)
                {
                    static uint32_t cnt_2 = 0U;         
                    static uint8_t stableCount = 0U;     
                    static uint8_t stage = 0U;          

                    const bool isReset =(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_RESET);

                    if (stage == 0U)
                    {
                       
                        firstok = 0;
                        SetBeep(0U);
                        cnt_2 = 0U;

                        if (isReset)
                        {
                            stableCount++;

                            if (stableCount >= 10U)
                            {
                                stableCount = 0U;
                                stage = 1U;      
                            }
                        }
                        else
                        {
                            stableCount = 0U;
                            static uint16_t cnt_3 = 0;
                            cnt_3++;
                            if(cnt_3 <= 100)
                            {
                                SetBeep(2);
                            }
                            else if(cnt_3 == 200)
                            {
                                cnt_3 = 0;
                            }
                        }
                    }
                    else if (stage == 1U)
                    {
                     
                        firstok = 0;
                        SetBeep(0U);
                        cnt_2 = 0U;

                        if (!isReset)            
                        {
                            stableCount++;

                            if (stableCount >= 10U)
                            {
                                stableCount = 0U;
                                stage = 2U;
                                SetBeep(2U);    
                            }
                        }
                        else
                        {
                            stableCount = 0U;
                        }
                    }
                    else if (stage == 2U)
                    {
                  
                        firstok = 0;
                        SetBeep(2U);
                        cnt_2 = 0U;

                        if (isReset)
                        {
                            stableCount++;

                            if (stableCount >= 10U)
                            {
                                stableCount = 0U;
                                cnt_2 = 0U;
                                stage = 3U;      
                            }
                        }
                        else
                        {
                            stableCount = 0U;
                        }
                    }
                    else if (stage == 3U)
                    {
                      
                        firstok = 0;
                        SetBeep(0U);

                        if (!isReset)
                        {
                            stableCount++;

                            if (stableCount >= 10U)
                            {
                               
                                stableCount = 0U;
                                cnt_2 = 0U;
                                stage = 2U;
                            }
                        }
                        else
                        {
                            stableCount = 0U;
                        }

                        if (stage == 3U)
                        {
                            cnt_2++;

                            if (cnt_2 >= 1000U)   
                            {
                                cnt_2 = 1000U;
                                firstok = 1;
                                SetBeep(0U);      
                                stage = 4U;
                            }
                        }
                    }
                    else
                    {
                        firstok = 1;
                        SetBeep(0U);
                    }
                DEBUG("%d\r\n", cnt_2);
                }
                break;
            }
        
            default:
            {
                break;
            }
        }
    }
}

void MotorControl(void)
{
    static bool disableflag = 0;
    if ( gRobot.mode != 9)
    {
        disableflag = 0;
    }
    switch (gRobot.mode)
    {
        case LEGRESTART:
        {
            
            if ( disableflag == 0)
            {
                leg1Tar.vel = leg2Tar.vel = leg3Tar.vel = leg4Tar.vel = 0.0f;
                DriverControl(&hfdcan1, LEG1, &leg1Tar, &leg1Msg);
                DriverControl(&hfdcan1, LEG2, &leg2Tar, &leg2Msg);
                DriverControl(&hfdcan1, LEG3, &leg3Tar, &leg3Msg);
                DriverControl(&hfdcan1, LEG4, &leg4Tar, &leg4Msg);
                SetDriverState(&hfdcan1, PTP_MODE, LEG1, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG2, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG3, DISABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG4, DISABLE);
                disableflag = 1;
            }

           
            static uint32_t restart_count = 0;
            
            if ( restart_count <= 200)
            {
                restart_count++;
                Silence();
            }
            else 
            {
                SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);

                SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , VEL_MODE ,0);
                SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , VEL_MODE ,0);
                SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , VEL_MODE ,0);
                SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , VEL_MODE ,0);
            }
            static bool beep1 = false, beep2 = false, beep3 = false, beep4 = false;
            if (fabs(leg1Tar.pos - 0.0f) <= 0.02f && beep1 == 0)
            {
                SetBeep(100);
                beep1 = 1;
                Silence();
            }
            if (fabs(leg2Tar.pos - 0.0f) <= 0.02f && beep2 == 0)
            {
                SetBeep(100);
                beep2 = 1;
                Silence();
            }
            if (fabs(leg3Tar.pos - 0.0f) <= 0.02f && beep3 == 0)
            {
                SetBeep(100);
                beep3 = 1;
                Silence();
            }
            if (fabs(leg4Tar.pos - 0.0f) <= 0.02f && beep4 == 0)
            {
                SetBeep(100);
                beep4 = 1;
                Silence();
            }
            break;
        }
        case LEGPVT:
        {
            LegPVTCtrl();
            break;

        }

        case LEGPOSE:
        {
            Leg_PosCtrl();
            break;

        }
         case LEGVEL:
        {
            Leg_VelCtrl();
            break;
        }
        case ARM:
        {  
                if(!gRobot.protectionActive)
                {
                    DriverControl(&hfdcan3, ARM1, &arm1Tar, &arm1Msg);
                    DriverControl(&hfdcan3, ARM2, &arm2Tar, &arm2Msg);
                }

                else
                {
                    SetDriverState(&hfdcan3, PTP_MODE, ARM1, DISABLE);
                    SetDriverState(&hfdcan3, PTP_MODE, ARM2, DISABLE);
                }
                break;
        }

        case OSLIDE:
        {
            PosCtrl(&hfdcan3, PTP_MODE, SLIDE, slideTar.pos, 1.f, 0.005f);
            break;
        }
        case OPLATE:
        {

                DriverControl(&hfdcan3, PLATE, &plateTar, &plateMsg);
                break;
            }
        case SERVE:
        {
            plateTar.mode = VEL_MODE;
            DriverControl(&hfdcan3, PLATE, &plateTar, &plateMsg);

            if(!gRobot.protectionActive)
            {
                if (gRobot.start == 1)
                {
                    arm1Tar.mode = VEL_MODE;
                    arm2Tar.mode = VEL_MODE;
                    DriverControl(&hfdcan3, ARM1, &arm1Tar, &arm1Msg);
                    DriverControl(&hfdcan3, ARM2, &arm2Tar, &arm2Msg);
                }
                else
                {
                    PosCtrl(&hfdcan3, PTP_MODE, ARM1, arm1Tar.pos, 1.2f, -1);
                    PosCtrl(&hfdcan3, PTP_MODE, ARM2, arm2Tar.pos, 1.2f, -1);
                }
            }
            else
            {
                SetDriverState(&hfdcan3, PTP_MODE, ARM1, DISABLE);
                SetDriverState(&hfdcan3, PTP_MODE, ARM2, DISABLE);
            }
            break;
        }
        default:
        {
            break;
        }
    }
}

/* 函数：按顺序发送气阀、GPIO、电机和电调控制；当前机器人控制调度入口。 */
void RobotControl(void)
{
    SendValve();
    GPIOControl();
    MotorControl();
    EscControl();
}

/**
 * @brief 紧急停车
 */
void ErrorStop(void)
{
    chassis_cmd.enable = 0;
}

/**
 * @brief 紧急失能
 */
/* 函数：全局失能预留接口；当前函数体为空，不执行失能动作。 */
void DisableAll(void)
{
    
}
