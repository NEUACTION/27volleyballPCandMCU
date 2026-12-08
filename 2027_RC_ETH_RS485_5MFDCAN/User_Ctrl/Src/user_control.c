#include "user_control.h"
#include "user_usart.h"

Heart_t HB;

driverMsg_t leg1Msg, leg2Msg, leg3Msg, leg4Msg, wheel1Msg, wheel2Msg, wheel3Msg, wheel4Msg, shoulderMsg, elbowMsg, wristMsg;

motorTarget_t leg1Tar, leg2Tar, leg3Tar, leg4Tar, wheel1Tar, wheel2Tar, wheel3Tar, wheel4Tar, shoulderTar, elbowTar, wristTar;

DriverMsgsSnapshot_t driverMsgs;

gRobot_t gRobot;

int esc = 0;

void User_Control_GetDriverMsgsSnapshot(DriverMsgsSnapshot_t *out)
{
	if (out == NULL)
	{
		return;
	}

	/* 关中断拷贝，避免结构体撕裂（rxTask 正在更新时被读到一半） */
	taskENTER_CRITICAL();
	{
		out->leg1Msg  = leg1Msg;
        out->leg2Msg  = leg2Msg;
        out->leg3Msg  = leg3Msg;
        out->leg4Msg  = leg4Msg;
        out->wheel1Msg  = wheel1Msg;
        out->wheel2Msg  = wheel2Msg;
        out->wheel3Msg  = wheel3Msg;
        out->wheel4Msg  = wheel4Msg;
        out->shoulderMsg  = shoulderMsg;
        out->elbowMsg  = elbowMsg;
        out->wristMsg  = wristMsg;
		out->tick = (uint32_t)xTaskGetTickCount();
	}
	taskEXIT_CRITICAL();
}

/**
 * @brief 初始化
 */
void RobotInit(void)
{
    leg1Msg.enableState = ENABLE;
    leg1Msg.driverMode  = VEL_MODE;

    leg2Msg.enableState = ENABLE;
    leg2Msg.driverMode  = VEL_MODE;

    leg3Msg.enableState = ENABLE;
    leg3Msg.driverMode  = VEL_MODE;

    leg4Msg.enableState = ENABLE;
    leg4Msg.driverMode  = VEL_MODE;

    wheel1Msg.enableState = ENABLE;
    wheel1Msg.driverMode  = VEL_MODE;

    wheel2Msg.enableState = ENABLE;
    wheel2Msg.driverMode  = VEL_MODE;

    wheel3Msg.enableState = ENABLE;
    wheel3Msg.driverMode  = VEL_MODE;

    wheel4Msg.enableState = ENABLE;
    wheel4Msg.driverMode  = VEL_MODE;

    shoulderMsg.enableState = ENABLE;
    shoulderMsg.driverMode  = VEL_MODE;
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
	DriverStateChange(&leg1Tar,FDCAN_WL,LEG1);
	DriverStateChange(&leg2Tar,FDCAN_WL,LEG2);
	DriverStateChange(&leg3Tar,FDCAN_WL,LEG3);
	DriverStateChange(&leg4Tar,FDCAN_WL,LEG4);

	DriverStateChange(&wheel1Tar,FDCAN_WL,WHEEL1);
	DriverStateChange(&wheel2Tar,FDCAN_WL,WHEEL2);
	DriverStateChange(&wheel3Tar,FDCAN_WL,WHEEL3);
	DriverStateChange(&wheel4Tar,FDCAN_WL,WHEEL4);
	
	DriverStateChange(&shoulderTar,FDCAN_TK,SHOULDER);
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
            VelCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget.vel * 4096.f), driverTarget.vel_kp, driverTarget.vel_ki);
            break;
        }
        case 2:
        {
            PosCtrl(hfdcan, PTP_MODE, driverNum, (int32_t)(driverTarget.pos * 4096.f), driverTarget.pos_kp, driverTarget.pos_kd);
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
    if(HB.shoulder <= 200)HB.shoulder ++;
    if(HB.elbow <= 200)HB.elbow ++;
    if(HB.wrist <= 200)HB.wrist ++;
	if(HB.PC <= 200)HB.PC ++;
}

/**
 * @brief 驱动器复位
 * @return 是否复位完成（可以开始正常控制了）
 */
bool reset_control(void)
{
    static bool leg_first_flag = 0;

	if(!leg_first_flag)
	{
		ResetDriver(&FDCAN_WL,PTP_MODE,LEG1);
        ResetDriver(&FDCAN_WL,PTP_MODE,LEG2);
        ResetDriver(&FDCAN_WL,PTP_MODE,LEG3);
        ResetDriver(&FDCAN_WL,PTP_MODE,LEG4);
		leg_first_flag = 1;
	}
    else
    {
        if(!leg1Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG1);
	    if(!leg2Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG2);
	    if(!leg3Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG3);
	    if(!leg4Msg.reset_pos_ok_flag)IfResetOkFlag(&FDCAN_WL,PTP_MODE,LEG4);
    }
	
    if(leg1Msg.reset_pos_ok_flag && leg2Msg.reset_pos_ok_flag && leg3Msg.reset_pos_ok_flag && leg4Msg.reset_pos_ok_flag)
    {
        return true;
    }
    else 
    {
        return false;
    } 
}

/**
 * @brief 电机控制
 */
void MotorControl(void)
{
    DriverControl(&FDCAN_WL, WHEEL1, wheel1Tar);
    DriverControl(&FDCAN_WL, WHEEL2, wheel2Tar);
    DriverControl(&FDCAN_WL, WHEEL3, wheel3Tar);
    DriverControl(&FDCAN_WL, WHEEL4, wheel4Tar);

    DriverControl(&FDCAN_WL, LEG1, leg1Tar);
    DriverControl(&FDCAN_WL, LEG2, leg2Tar);
    DriverControl(&FDCAN_WL, LEG3, leg3Tar);
    DriverControl(&FDCAN_WL, LEG4, leg4Tar);

    DriverControl(&FDCAN_TK, SHOULDER, shoulderTar);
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