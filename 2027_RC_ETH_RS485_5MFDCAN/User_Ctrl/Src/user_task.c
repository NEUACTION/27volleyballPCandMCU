#include "user_task.h"
#include "user_control.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_usart.h"
#include "user_rs485.h"
#include "vofa.h"

/* 驱动器回报帧 StdId 规则：StdId = 0x280 + DriverNum */
// static int Fdcan_ReportStdIdToDriverNum(uint32_t stdId, uint8_t *outDriverNum)
// {
// 	if (outDriverNum == NULL)
// 	{
// 		return -1;
// 	}
// 	if (stdId <= DRIVER_CLIENT_BASE_ID)
// 	{
// 		return -1;
// 	}
// 	const uint32_t dn = stdId - DRIVER_CLIENT_BASE_ID;
// 	if ((dn < 1U) || (dn > 64U))
// 	{
// 		return -1;
// 	}
// 	*outDriverNum = (uint8_t)dn;
// 	return 0;
// }
static int Fdcan_ReportStdIdToDriverNum(uint32_t stdId, uint8_t *outDriverNum)
{
	if (outDriverNum == NULL)
	{
		return -1;
	}
	
	const uint32_t dn = stdId - DRIVER_CLIENT_BASE_ID;
		if ((dn < 1U) || (dn > 64U))
		{
			return -1;
		}
		*outDriverNum = (uint8_t)dn;
		return 0;
	
}
/* RXtask 上下文解析：FDCAN1 / FDCAN3 解析函数不同也没问题，在这里分发即可 */
static void User_FDCAN_RxTaskParse(const UserFDCAN_RxMsg_t *msg)
{
	if ((msg == NULL) || (msg->bus == NULL))
	{
		return;
	}

	/* dn 是由回报帧标识解出的驱动器号，供总线分发 switch 使用。 */
	uint8_t dn = 0U;
	if (Fdcan_ReportStdIdToDriverNum(msg->header.Identifier, &dn) != 0)
	{
		return;
	}

	/* frame_num 按每个 8 字节子帧计数；msg_data 指向当前子帧起始位置。 */
	int frame_num = msg->data_len / 8;
	for (int i = 0; i < frame_num; i++)
	{
		const uint8_t *msg_data = msg->data + i * 8;
		/* FDCAN1: 上层 CAN（UP_FDCAN）解析：TURN/ROLLER */
		if (msg->bus == &hfdcan1)
		{
			switch (dn)
			{
				case WHEEL1://11
				{
					GetSteeringWheelMsg(&wheel1Msg, msg_data);
					HB.wheel1 = 0;	// 收到消息就把对应心跳包清零
					break;
				}
				case WHEEL2://12
				{
					GetSteeringWheelMsg(&wheel2Msg, msg_data);
					HB.wheel2 = 0;
					break;
				}
				
				case LEG1:
				{
					GetDriverMsg(&leg1Msg, msg_data);
					HB.leg1 = 0;
					break;
				}
				case LEG2:
				{
					GetDriverMsg(&leg2Msg, msg_data);
					HB.leg2 = 0;
					break;
				}
				case LEG3:
				{
					GetDriverMsg(&leg3Msg, msg_data);
					HB.leg3 = 0;
					break;
				}
				case LEG4:
				{
					GetDriverMsg(&leg4Msg, msg_data);
					HB.leg4 = 0;
					break;
				}
				
				default:
				{
					break;
				}
			}
		}
	
		/* FDCAN1: 轮子 CAN（WHEEL_FDCAN） */
		if (msg->bus == &hfdcan3)
		{
			switch (dn)
			{
				case WHEEL3://9
				{
					GetSteeringWheelMsg(&wheel3Msg, msg_data);
					HB.wheel3 = 0;
					break;
				}
				case WHEEL4://10
				{
					GetSteeringWheelMsg(&wheel4Msg, msg_data);
					HB.wheel4 = 0;
					break;
				}
				case SLIDE:
				{
					GetDriverMsg(&slideMsg, msg_data);
					HB.slide = 0;
					break;
				}
				case PLATE:
				{
					GetDriverMsg(&plateMsg, msg_data);
					HB.plate = 0;
					break;
				}
				case ARM1:
				{
					GetDriverMsg(&arm1Msg, msg_data);
					HB.arm1 = 0;
					break;
				}
				case ARM2:
				{
					GetDriverMsg(&arm2Msg, msg_data);
					HB.arm2 = 0;
					break;
				}
				default:
				{
					break;
				}
			}
		}
	}

}

osThreadId_t user_task = NULL;
TaskHandle_t user_task_handle = NULL;

/**
 * @brief 将毫秒转换为系统节拍数
 * @param timeout_ms 超时时间，单位毫秒
 * @retval TickType_t 对应的系统节拍数
 */
TickType_t ms_to_ticks(uint32_t timeout_ms)
{
	if (timeout_ms == 0U)
	{
		return 0;
	}
	if (timeout_ms == 0xFFFFFFFFU)
	{
		return portMAX_DELAY;
	}
	return pdMS_TO_TICKS(timeout_ms);
}

uint8_t Beep(uint32_t time)
{
	static uint8_t flag = 0;
	static uint32_t lastTime = 0;
	static uint32_t beep_Cnt = 0;
	
	if (lastTime != time) flag = 0;//如果跟上次不一样，重新计时

	lastTime = time;

	if (!flag)//判断是否为第一次进入
	{
		flag = 1;
		beep_Cnt = 0;//清零计时器
	}
	
	if (beep_Cnt < time) BEEP_ON;
	else if (beep_Cnt < time * 2) BEEP_OFF;
	else 
	{
		BEEP_OFF;
		flag = 0;//清零等待下一次进入
		return 1;//响完一轮返回1
	}
	return 0;
}

void Start_Info(void)
{
	static uint8_t i = 0;
	if (i < 2 && gRobot.runSucceedFlag)
	{
		if (Beep(100) == 1) i++;		//定时器响两声表示上位机运行正常
	}
}

/**
 * @brief 初始化
 */
void User_Task_Init(void)
{	
	// FDCAN 初始化
	FDCAN_ENABLE();
	// 光电串口初始化
	USART_ENABLE();
	User_RS485_Init();
	// 注册FDCAN回调
	User_FDCAN_RegisterRxCallback(User_FDCAN_RxTaskParse);

	// 设置驱动器初始状态
	RobotInit();

	SendPs();

	BEEP_ON;
	osDelay(500);
	BEEP_OFF;
	osDelay(2000);
	BEEP_ON;
	osDelay(500);
	BEEP_OFF;

	/* 开启主线程 */
	if ((user_task == NULL) && (user_task_handle == NULL))
	{
		const osThreadAttr_t userTask_attributes = {
			.name = "user_task",
			.stack_size = 1024U * 4U,
			.priority = osPriorityAboveNormal
		};
		user_task = osThreadNew(User_Task, NULL, &userTask_attributes);
	}
}

/**
 * @brief 主任务
 * @param argument 任务参数
 */
void User_Task(void *argument)
{
	(void)argument;
	user_task_handle = xTaskGetCurrentTaskHandle();

	TickType_t last_wake = xTaskGetTickCount();
	const TickType_t period = pdMS_TO_TICKS(5);

	uint32_t cnt = 0;
	uint32_t colorcnt = 0;

	static bool reset_flag = false;

	for (;;)
	{
		vTaskDelayUntil(&last_wake, period);
		/* 这里写每 5ms 需要执行的逻辑 */

		// 心跳包自增
		HB_Add();
		

		User_Control_GetDriverMsgsSnapshot(&driverMsgs);
		/* 机器人控制 */
		if(!reset_flag)
		{
			// DEBUG("%d ", gRobot.mode);
			reset_flag = reset_control();
			// continue;
			
		} // 复位完成后才执行正常控制逻辑
		/*一阶段，成功返回ok,舵轮到常位，腿使能和控制模式，臂抬起且等完，放好球，按下开关*/
		if (reset_flag)
		{
			changeMode();
		}
		
		gRobot.reset_flag = reset_flag && firstok;
		if (gRobot.start == 1)
		{
		    MotorControl();//说是电机，其实舵轮也在里面
	
		}
		
		/* 获取驱动器最新消息 */

		cnt++;
		colorcnt++;
		cnt %= 200;
		colorcnt %= 1800;
	}
}
