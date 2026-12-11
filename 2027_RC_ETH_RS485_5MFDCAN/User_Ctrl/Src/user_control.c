#include "user_control.h"
#include "user_usart.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_task.h"
#include <math.h>

Heart_t HB;
/* 全局反馈：以下消息对象由对应驱动器接收解析更新。 */
driverMsg_t leg1Msg, 
            leg2Msg, 
            leg3Msg, 
            leg4Msg, 
            slideMsg, 
            plateMsg, 
            arm1Msg, 
            arm2Msg; 

/* 全局目标：以下对象由任务填写，电机控制路径读取。 */
motorTarget_t leg1Tar, 
              leg2Tar, 
              leg3Tar, 
              leg4Tar,
              slideTar, 
              plateTar, 
              arm1Tar, 
              arm2Tar; 
SteeringWheelTar_t
              wheel1Tar, /* 轮子 11 目标； */
              wheel2Tar, /* 轮子 12 目标； */
              wheel3Tar, /* 轮子 9 目标 */
              wheel4Tar; /* 轮子 10 目标 */
SteeringWheelMsg_t 
              wheel1Msg, /* 轮子 11 实际； */
              wheel2Msg, /* 轮子 12 ； */
              wheel3Msg, /* 轮子 9 ； */
              wheel4Msg; /* 轮子 10 ；*/             
/* 全局快照：保存一组驱动反馈及采样时刻；由快照接口写入，调用方读取。 */
DriverMsgsSnapshot_t driverMsgs;

gRobot_t gRobot;

int esc = 0;
volatile bool firstok = 0;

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

void RobotInit(void)
{

    // 初始化腿部1的状态和模式
    leg1Msg.enableState = DISABLE;    // 禁用使能状态
    leg1Msg.driverMode  = DISABLE;    // 禁用驱动模式
    leg1Tar.mode = DISABLE;           // 设置目标模式为禁用
    leg1Tar.last_mode = DISABLE;      // 设置上次模式为禁用
    leg1Tar.clean = 0;                // 清除标志位



    // 初始化腿部2的状态和模式
    leg2Msg.enableState = DISABLE;    // 禁用使能状态
    leg2Msg.driverMode  = DISABLE;    // 禁用驱动模式
    leg2Tar.mode = DISABLE;           // 设置目标模式为禁用
    leg2Tar.last_mode = DISABLE;      // 设置上次模式为禁用
    leg2Tar.clean = 0;

    leg3Msg.enableState = DISABLE;
    leg3Msg.driverMode  = DISABLE;
    leg3Tar.mode = DISABLE;
    leg3Tar.last_mode = DISABLE;
    leg3Tar.clean = 0;
    
    leg4Msg.enableState = DISABLE;
    leg4Msg.driverMode  = DISABLE;
    leg4Tar.mode = DISABLE;
    leg4Tar.last_mode = DISABLE;
    leg4Tar.clean = 0;



    slideMsg.enableState = DISABLE;//AsK
    slideMsg.driverMode  = POS_MODE;
    slideTar.mode = POS_MODE;
    slideTar.last_mode = POS_MODE;
    slideTar.clean = 0;

    plateMsg.enableState = DISABLE;
    plateMsg.driverMode  = VEL_MODE;
    plateTar.mode = VEL_MODE;
    plateTar.last_mode = DISABLE;
    plateTar.clean = 0;

    arm1Msg.enableState = DISABLE;
    arm1Msg.driverMode  = POS_MODE;
    arm1Tar.mode = POS_MODE;
    arm1Tar.last_mode = DISABLE;
    arm1Tar.clean = 0;

    arm2Msg.enableState = DISABLE;
    arm2Msg.driverMode  = POS_MODE;
    arm2Tar.mode = POS_MODE;
    arm2Tar.last_mode = DISABLE;
    arm2Tar.clean = 0;
}


/**
 * @brief IO口控制
 */
void GPIOControl(void)
{

}

void DriverStateChange(motorTarget_t *TarMotor, FDCAN_HandleTypeDef FDCAN_NUM, int motornum)
{
	if(TarMotor->mode != TarMotor->last_mode)
	{
        //控制状态切换
		if(TarMotor->mode == 0)
		{
			SetDriverState(&FDCAN_NUM, PTP_MODE, motornum, DISABLE);
		}
		if(TarMotor->last_mode == 0)
		{
			SetDriverState(&FDCAN_NUM, PTP_MODE, motornum, ENABLE);
		}

        //控制模式切换
        if (TarMotor->mode == 1)
        {
            SetDriverMode(&FDCAN_NUM, PTP_MODE, motornum, VEL_MODE);
        }
        if (TarMotor->mode == 2)
        {
            SetDriverMode(&FDCAN_NUM, PTP_MODE, motornum, POS_MODE);
        }
        if (TarMotor->mode == 3)
        {
            SetDriverMode(&FDCAN_NUM, PTP_MODE, motornum, PVT_MODE);
        }

		TarMotor->last_mode = TarMotor->mode;
	}
}

void DriverStateControl(void)
{	
	DriverStateChange(&leg1Tar,FDCAN_R,LEG1);
	DriverStateChange(&leg2Tar,FDCAN_R,LEG2);
	DriverStateChange(&leg3Tar,FDCAN_R,LEG3);
	DriverStateChange(&leg4Tar,FDCAN_R,LEG4);

	DriverStateChange(&arm1Tar,FDCAN_L,ARM1);
	DriverStateChange(&arm2Tar,FDCAN_L,ARM2);

	DriverStateChange(&slideTar,FDCAN_L,SLIDE);

	DriverStateChange(&plateTar,FDCAN_L,PLATE);
}

/**
 * @brief 驱动器控制指令
 * @param hfdcan CAN总线
 * @param driverNum 驱动器ID
 * @param driverTarget 驱动器期望
 */
void DriverControl(FDCAN_HandleTypeDef *hfdcan, uint32_t driverNum, motorTarget_t driverTarget)
{
    switch (driverTarget.mode)
    {
        case 1:
        {
        
            if (driverTarget.vel_kp != driverTarget.last_vel_kp || driverTarget.vel_ki != driverTarget.last_vel_ki)
                {
					SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget.vel_kp, driverTarget.vel_ki, driverTarget.clean);
                    driverTarget.last_vel_kp = driverTarget.vel_kp;
                    driverTarget.last_vel_ki = driverTarget.vel_ki;
                }
                else
                {
					VelCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget.vel * 4096.f), driverTarget.tor, driverTarget.clean);
					
                }
            break;
        }
        case 2:
        {
            if (driverTarget.vel_kp != driverTarget.last_vel_kp || driverTarget.vel_ki != driverTarget.last_vel_ki)
            {
                SetVelKpKi(hfdcan, PTP_MODE, driverNum, driverTarget.vel_kp, driverTarget.vel_ki, driverTarget.clean);
                driverTarget.last_vel_kp = driverTarget.vel_kp;
                driverTarget.last_vel_ki = driverTarget.vel_ki;
            }
            else
            {
                PosCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget.pos * 4096.f), driverTarget.pos_kp, driverTarget.pos_kd);
            }
            break;
        }
        case 3:
        {
            PVTCtrl(hfdcan, driverNum, driverTarget.pos, driverTarget.vel, driverTarget.mit_kp, driverTarget.mit_kd, driverTarget.tor);
            break;
        }
        default:
        {
            break;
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
// bool reset_control(void)
// {
//     static bool leg_first_flag = 0;

// 	if(!leg_first_flag)
// 	{
// 		ResetDriver(&FDCAN_WL,PTP_MODE,LEG1);
//         ResetDriver(&FDCAN_WL,PTP_MODE,LEG2);
//         ResetDriver(&FDCAN_WL,PTP_MODE,LEG3);
//         ResetDriver(&FDCAN_WL,PTP_MODE,LEG4);
// 		leg_first_flag = 1;
// 	}
//     else
//     {
//         if(!leg1Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG1);
// 	    if(!leg2Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG2);
// 	    if(!leg3Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG3);
// 	    if(!leg4Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG4);
//     }
	
//     if(leg1Msg.reset_pos_ok_flag && leg2Msg.reset_pos_ok_flag && leg3Msg.reset_pos_ok_flag && leg4Msg.reset_pos_ok_flag)
//     {
//         return true;
//     }
//     else 
//     {
//         return false;
//     } 
// }

bool reset_control(void)
{
    switch (gRobot.mode)
    {
        //所有分支都使用静态 reset_stage；切换机器人模式后，某些分支的阶段不会重置。
        //反馈标志可能保留之前的成功状态，开始复位时未主动清零，存在旧状态误判风险
        case LEGPVT://都是腿，顺延用
        case LEGVEL:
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
                static bool waiting_flag = 0;
                static uint32_t waiting_cnt = 0;
                if(!waiting_flag)
                {
                    waiting_cnt++;
                    if(waiting_cnt > 100)
                    {
                        waiting_flag = 1;
                    }
                }
                else
                {
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , VEL_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , VEL_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , VEL_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , VEL_MODE );

                    
                    SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);
                    leg1Tar.mode = 1;
                    leg2Tar.mode = 1;
                    leg3Tar.mode = 1;
                    leg4Tar.mode = 1;
                    firstok = 1;
                    return true;
                }
                
            }
            else 
            {
                return false;
            } 
             
        }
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
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , PVT_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , PVT_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , PVT_MODE );
                    SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , PVT_MODE );

                    
                    SetDriverState(&hfdcan1, PTP_MODE, LEG1, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG2, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG3, ENABLE);
                    SetDriverState(&hfdcan1, PTP_MODE, LEG4, ENABLE);
                  
                    firstok = 1;
                    return true;
                }
                
            }
            else 
            {
                return false;
            } 
        }
        case WHEEL:
        {
            // SetDriverState(&hfdcan3, PTP_MODE, WHEEL1, ENABLE);
            // SetDriverState(&hfdcan3, PTP_MODE, WHEEL2, ENABLE);
            // SetDriverState(&hfdcan3, PTP_MODE, WHEEL3, ENABLE);
            // SetDriverState(&hfdcan3, PTP_MODE, WHEEL4, ENABLE);
            // if(!wheel1Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,WHEEL1);
            // if(!wheel2Msg.reset_pos_ok_flag)IfResetOkFlag(,PTP_MODE,WHEEL2);
            // if(!wheel3Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,WHEEL3);
            // if(!wheel4Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,WHEEL4);
            
            // if(wheel1Msg.reset_pos_ok_flag && wheel2Msg.reset_pos_ok_flag && wheel3Msg.reset_pos_ok_flag && wheel4Msg.reset_pos_ok_flag)
            // {
            //     return true;
            // }
            // else 
            // {
            //     return false;
            // } 
            return true;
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
            // static uint32_t reset_poll_count = 0U;
            // if ((++reset_poll_count % 20U) == 0U)
            // {
            //     DEBUG("ARM_RESET_TX,count=%lu,stage=%u,can=0x303,en1_tx=%d,en2_tx=%d,query1_tx=%d,query2_tx=%d,fb1=%u,fb2=%u\r\n",
            //         (unsigned long)reset_poll_count,
            //         (unsigned int)reset_stage,
            //         (int)reset_enable_status1, (int)reset_enable_status2,
            //         (int)reset_query_status1, (int)reset_query_status2,
            //         (unsigned int)arm1Msg.reset_pos_ok_flag,
            //         (unsigned int)arm2Msg.reset_pos_ok_flag);
            // }
            if(arm1Msg.reset_pos_ok_flag )//&& arm2Msg.reset_pos_ok_flag
            {
                SetDriverZero(&hfdcan3, PTP_MODE, ARM2);
                PosCtrl(&hfdcan3, PTP_MODE, ARM1, (int)arm1Tar.pos * 1024,
                            1.2f, -1);
                PosCtrl(&hfdcan3, PTP_MODE, ARM2, (int)arm2Tar.pos * 1024,
                            1.2f, -1);
                // DEBUG("TARPOS%f %f %f %f %d %d\r\n", arm1Tar.pos, arm2Tar.pos, arm1Msg.pos, arm2Msg.pos, arm1Msg.reset_pos_ok_flag, arm2Msg.reset_pos_ok_flag);
                static uint32_t waiting_cnt = 0;
                if (fabs(arm1Msg.pos - arm1Tar.pos) <=
                    0.02f)
                {
                    waiting_cnt++;
                    if (waiting_cnt >= 1000)
                    {
                        waiting_cnt = 1001;
                        SetBeep(100);
                        arm1Tar.mode = 1;
                        arm2Tar.mode = 1;
                        firstok = 1;
                        return true;
                    }
                }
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
                firstok = 1;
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
                firstok = 1;
                plateTar.mode = 1;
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
            HAL_StatusTypeDef reset_enable_status1 = HAL_OK, reset_enable_status2 = HAL_OK, 
                                reset_enable_status3 = HAL_OK;
            HAL_StatusTypeDef reset_cmd_status = HAL_OK, reset_cmd_status2 = HAL_OK,
                                 reset_cmd_status3 = HAL_OK;
            HAL_StatusTypeDef reset_query_status1 = HAL_OK, reset_query_status2 = HAL_OK,
                     reset_query_status3 = HAL_OK ;
            if (reset_stage == 0U)
            {
                reset_enable_status1 = SetDriverState(&hfdcan3, PTP_MODE, PLATE, ENABLE);         
                reset_enable_status2 = SetDriverState(&hfdcan3, PTP_MODE, ARM1, ENABLE);
                reset_enable_status3 = SetDriverState(&hfdcan3, PTP_MODE, ARM2, ENABLE);

                if (reset_enable_status1 == HAL_OK && reset_enable_status2 == HAL_OK && reset_enable_status3 == HAL_OK) reset_stage = 1U;
            }
            else if (reset_stage == 1U)
            {
                reset_cmd_status = ResetDriver(&hfdcan3, PTP_MODE, PLATE);
                if (reset_cmd_status == HAL_OK) reset_stage = 2U;
            }
            else if((!plateMsg.reset_pos_ok_flag || !arm1Msg.reset_pos_ok_flag ||
                !arm2Msg.reset_pos_ok_flag )&& reset_stage == 2U)
            {
                reset_query_status1 = IfResetOkFlag(&hfdcan3,PTP_MODE, PLATE);
                reset_query_status2 = IfResetOkFlag(&hfdcan3,PTP_MODE, ARM1);
                reset_query_status3 = IfResetOkFlag(&hfdcan3,PTP_MODE, ARM2);
            }

            if(plateMsg.reset_pos_ok_flag && arm1Msg.reset_pos_ok_flag && arm2Msg.reset_pos_ok_flag)
            {
                PosCtrl(&hfdcan3, PTP_MODE, ARM1, (int)arm1Tar.pos * 1024,
                            1.2f, -1);
                PosCtrl(&hfdcan3, PTP_MODE, ARM2, (int)arm2Tar.pos * 1024,
                            1.2f, -1);
            
                static uint32_t waiting_cnt = 0;
                if (fabs(arm1Msg.pos - arm1Tar.pos) <=
                    0.02f  && fabs(arm2Msg.pos - arm2Tar.pos) <= 0.02f && waiting_cnt != 2001)
                {
                    waiting_cnt++;
                    if (waiting_cnt >= 2000)
                    {
                        waiting_cnt = 2001;
                        SetBeep(100);
                    }
                }
                static uint32_t startCount = 0;
                
                // DEBUG("x %d \r\n",ps_num[3]);
                if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET)
                {
                    startCount++;
                }
                else
                {
                    startCount = 0;
                }
                if (startCount >= 1000)
                {
                    startCount = 1001;
                    SetBeep(400);
                    arm1Tar.mode = 1;
                    arm2Tar.mode = 1;
                    plateTar.mode = 1;
                    firstok = 1;
                    return true;
                }
                
               
            }
            else 
            {
                return false;
            } 
        }
        default:
        {
            return false;
        }
    }
    
}
/**
 * @brief 电机控制
 */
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
                DriverControl(&hfdcan1, LEG1, leg1Tar);
                DriverControl(&hfdcan1, LEG2, leg2Tar);
                DriverControl(&hfdcan1, LEG3, leg3Tar);
                DriverControl(&hfdcan1, LEG4, leg4Tar);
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

                SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , VEL_MODE );
                SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , VEL_MODE );
                SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , VEL_MODE );
                SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , VEL_MODE );
            }
            static bool beep1 = false, beep2 = false, beep3 = false, beep4 = false;
            if (fabs(leg1Tar.pos - 0.0f) <= 0.02f && beep1 == 0)
            {
                SetBeep(100);
                beep1 = 1;
            }
            if (fabs(leg2Tar.pos - 0.0f) <= 0.02f && beep2 == 0)
            {
                SetBeep(100);
                beep2 = 1;
            }
            if (fabs(leg3Tar.pos - 0.0f) <= 0.02f && beep3 == 0)
            {
                SetBeep(100);
                beep3 = 1;
            }
            if (fabs(leg4Tar.pos - 0.0f) <= 0.02f && beep4 == 0)
            {
                SetBeep(100);
                beep4 = 1;
            }
            break;
        }
        default:
        {
            DriverControl(&FDCAN_L, ARM1, arm1Tar);
            DriverControl(&FDCAN_L, ARM2, arm2Tar);
            DriverControl(&FDCAN_L, SLIDE, slideTar);
            DriverControl(&FDCAN_L, PLATE, plateTar);

            DriverControl(&FDCAN_R, LEG1, leg1Tar);
            DriverControl(&FDCAN_R, LEG2, leg2Tar);
            DriverControl(&FDCAN_R, LEG3, leg3Tar);
            DriverControl(&FDCAN_R, LEG4, leg4Tar);
            break;
        }
    }

}

void RobotControl(void)
{
    GetPSNum();
    SendValve();
    GPIOControl();
    DriverStateControl();
    MotorControl();
}

/**
 * @brief 紧急停车
 */
void ErrorStop(void)
{

}

/**
 * @brief 紧急失能
 */
void DisableAll(void)
{
    
}

void Silence(void)
{


    SILENCE(&FDCAN_L, PTP_MODE, ARM1);
    SILENCE(&FDCAN_L, PTP_MODE, ARM2);
    SILENCE(&FDCAN_L, PTP_MODE, SLIDE);
    SILENCE(&FDCAN_L, PTP_MODE, PLATE);

    SILENCE(&FDCAN_R, PTP_MODE, LEG1);
    SILENCE(&FDCAN_R, PTP_MODE, LEG2);
    SILENCE(&FDCAN_R, PTP_MODE, LEG3);
    SILENCE(&FDCAN_R, PTP_MODE, LEG4);

    SILENCE(&FDCAN_R, PTP_MODE, WHEEL1);
    SILENCE(&FDCAN_R, PTP_MODE, WHEEL2);
    SILENCE(&FDCAN_L, PTP_MODE, WHEEL3);
    SILENCE(&FDCAN_L, PTP_MODE, WHEEL4);
}