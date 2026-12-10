#ifndef USER_CONTROL_H
#define USER_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "chassis_driver.h"
#include "user_FDCAN.h"

//各电机ID宏定义
#define WHEEL1          (0x0B)//11
#define WHEEL2          (0x0C)//12
#define WHEEL3          (9)//9
#define WHEEL4          (0x0A)//10

#define LEG1			 (5)
/* 宏：腿部电机 2 的驱动器 ID；当前启用并用于上层 CAN 的控制与解析。 */
#define LEG2			 (6)
/* 宏：腿部电机 3 的驱动器 ID；当前启用并用于上层 CAN 的控制与解析。 */
#define LEG3			 (7)
/* 宏：腿部电机 4 的驱动器 ID；当前启用并用于上层 CAN 的控制与解析。 */
#define LEG4			 (8)

#define SLIDE		 	 (4)
#define PLATE			 (3)
#define ARM1			 (1)
#define ARM2			 (2)


/* 宏:mode */

#define WHEEL     	(1)
#define ARM     	(2)
#define OSLIDE    	(3)//指only
#define OPLATE    	(4)
#define SERVE    	(5)
#define LEGPVT    	(6)
#define LEGPOSE   	(7)
#define LEGVEL    	(8)
#define LEGRESTART  (9)


//上下层对应的can号
#define FDCAN_L        (hfdcan3)
#define FDCAN_R     (hfdcan1)

// 电机期望
typedef struct
{
    uint8_t status;
    uint8_t mode;
	uint8_t last_mode;
	bool clean;
	float vel;
	float pos;
	float tor;
	float mit_kp;
	float mit_kd;
    float pos_kp;
    float pos_kd;
	float vel_kp;
	float vel_ki;
	float last_vel_kp;
	/* 最近一次使用的速度积分增益；用于判断是否需要更新驱动器增益。 */
	float last_vel_ki;
}motorTarget_t;

// 心跳包
/* 结构体：各电机、PC 和操作端的心跳计数；收到对应数据后由接收处理清零。 */
typedef struct
{
	uint8_t wheel1;
	uint8_t wheel2;
	uint8_t wheel3;
	uint8_t wheel4;
	uint8_t leg1;
	uint8_t leg2;
	uint8_t leg3;
	uint8_t leg4;
	uint8_t slide;
	uint8_t plate;
	uint8_t arm1;
	uint8_t arm2;
	uint8_t PC;
	uint8_t op;
}Heart_t;

typedef struct
{
	uint8_t mode;
	uint8_t start;
    bool runSucceedFlag;
	uint32_t periodCntPC;
	bool reset_flag;

}	gRobot_t;

extern Heart_t HB;

extern gRobot_t gRobot;

extern driverMsg_t leg1Msg, 
            leg2Msg, 
            leg3Msg, 
            leg4Msg, 
            slideMsg, 
            plateMsg, 
            arm1Msg, 
            arm2Msg; 
extern motorTarget_t leg1Tar, /* 腿部电机 1 目标； */
              leg2Tar, /* 腿部电机 2 目标；*/
              leg3Tar, /* 腿部电机 3 目标； */
              leg4Tar, /* 腿部电机 4 目标；*/
              slideTar, 
              plateTar, 
              arm1Tar, 
              arm2Tar; 
extern SteeringWheelTar_t
              wheel1Tar, /* 轮子 1 目标； */
              wheel2Tar, /* 轮子 2 目标； */
              wheel3Tar, /* 轮子 3 目标；。 */
              wheel4Tar; /* 轮子 4 目标；。 */
extern SteeringWheelMsg_t 
              wheel1Msg, /* 轮子 1 实际； */
              wheel2Msg, /* 轮子 2 ； */
              wheel3Msg, /* 轮子 3 ； */
              wheel4Msg; /* 轮子 4 ； */      

extern int esc;

/* ------------------------------------------------------------
 * Driver message snapshot
 * - 在任务上下文调用
 * - 内部用临界区一次性拷贝，避免读到“半更新”的结构体
 * ------------------------------------------------------------ */
typedef struct
{
	
	driverMsg_t leg1Msg;
	driverMsg_t leg2Msg;
	driverMsg_t leg3Msg;
	driverMsg_t leg4Msg;
	SteeringWheelMsg_t wheel1Msg;
	SteeringWheelMsg_t wheel2Msg;
	SteeringWheelMsg_t wheel3Msg;
	SteeringWheelMsg_t wheel4Msg;
	driverMsg_t slideMsg;
	driverMsg_t plateMsg;
	driverMsg_t arm1Msg;
	driverMsg_t arm2Msg;
	
	/* 快照复制时的 RTOS Tick 时间戳，用于判断数据新旧。 */
	uint32_t tick;
} DriverMsgsSnapshot_t;
extern DriverMsgsSnapshot_t driverMsgs;

void User_Control_GetDriverMsgsSnapshot(DriverMsgsSnapshot_t *out);

// 常用控制函数
void RobotInit(void);
void GPIOControl(void);
void DriverControl(FDCAN_HandleTypeDef *hfdcan, uint32_t driverNum, motorTarget_t driverTarget);
void MotorControl(void);
void ChassisControl(void);
void ErrorStop(void);
void DisableAll(void);
void HB_Add(void);
bool reset_control(void);
void DriverStateControl(void);
void RobotControl(void);
void Silence(void);

#ifdef __cplusplus
}
#endif

#endif //  USER_CONTROL_H
