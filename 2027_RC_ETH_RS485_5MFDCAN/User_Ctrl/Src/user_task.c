#include "user_task.h"
#include "user_control.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_usart.h"
#include "user_rs485.h"
#include "vofa.h"

/* 回调：在 FDCAN 接收任务上下文解析腿部反馈；当前仅 FDCAN_WL 的 LEG1-LEG4 分支启用，轮和 FDCAN_TK 解析保持屏蔽。 */
/* 驱动器回报帧 StdId 规则：StdId = 0x280 + DriverNum */
/* 函数：将反馈帧标准 ID 转换为驱动器编号；肘腕直接取 ID，其余按基址偏移，非法范围返回错误。 */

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
/* 回调：在 FDCAN 接收任务上下文解析腿部反馈；当前仅 FDCAN_WL 的 LEG1-LEG4 分支启用，轮和 FDCAN_TK 解析保持屏蔽。 */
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
		// if ((msg->bus == &hfdcan3) && (dn == PLATE) &&
		// 	(msg_data[0] == (IDENTIFIER_READ_RESET + IDENTIFIER_READ_OFFSET)))
		// {
		// 	static uint32_t plate_reset_rx_count = 0U;
		// 	if ((++plate_reset_rx_count % 20U) == 0U)
		// 	{
		// 		DEBUG("PLATE_RESET_RX,count=%lu,can=0x%03lx,len=%u,id=0x%02x,b1=0x%02x,b2=0x%02x,b3=0x%02x,b4=0x%02x,b5=0x%02x,b6=0x%02x,b7=0x%02x,flag=%u\r\n",
		// 			  (unsigned long)plate_reset_rx_count,
		// 			  (unsigned long)msg->header.Identifier,
		// 			  (unsigned int)msg->data_len,
		// 			  (unsigned int)msg_data[0], (unsigned int)msg_data[1],
		// 			  (unsigned int)msg_data[2], (unsigned int)msg_data[3],
		// 			  (unsigned int)msg_data[4], (unsigned int)msg_data[5],
		// 			  (unsigned int)msg_data[6], (unsigned int)msg_data[7],
		// 			  (unsigned int)(msg_data[1] & 0x0FU));
		// 	}
		// }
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
/* 全局变量：待执行蜂鸣的剩余节拍计数；Beep_Control 每次调用递减。 */
uint32_t Beep_Time = 0;
/* 函数：设置蜂鸣剩余节拍数；调用后由周期任务执行 Beep_Control 消耗。 */
void SetBeep(uint32_t time)
{
    Beep_Time = time;
}
/* 函数：根据 Beep_Time 控制蜂鸣器 GPIO；当前由用户任务周期调用。 */
void Beep_Control(void)
{
    if(Beep_Time > 0)
    {
        BEEP_ON;
        Beep_Time --;
    }
    else
    {
        BEEP_OFF;
    }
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
	gRobot.start = 0;//初始化保险
	// reset_flag = 0;
	gRobot.reset_flag = 0;
	firstok = 0;
	static bool reset_flag = false;

	for (;;)
	{
		vTaskDelayUntil(&last_wake, period);
		/* 这里写每 5ms 需要执行的逻辑 */

		// 心跳包自增
		HB_Add();
		Beep_Control();
		
		

		User_Control_GetDriverMsgsSnapshot(&driverMsgs);
		/* 机器人控制 */
		if(!reset_flag)
		{
			// DEBUG("%d ", gRobot.mode);
			reset_flag = reset_control();
			// continue;
			
		} // 复位完成后才执行正常控制逻辑
		gRobot.reset_flag = reset_flag && firstok;
		/*一阶段，成功返回ok,舵轮到常位，腿使能和控制模式，臂抬起且等完，放好球，按下开关*/
	
	
		if ( gRobot.reset_flag == 1)
		{
			if (gRobot.start == 1)
			{
				MotorControl();//说是电机，其实舵轮也在里面
		
			}
			else
			{
				Silence();
			}
		}
		
		/* 获取驱动器最新消息 */

		cnt++;
		colorcnt++;
		cnt %= 200;
		colorcnt %= 1800;
	}
}
void hsvctrl()
{
	//0：绿色  60：红色  80：黄色  147:浅蓝
	int h,s,v;
	h = 0;
	s = 0;
	v = 0;
	//主控——小电脑断通信（黄色)
	if(HB.PC > 20){
		h = 80;
		s = 255;
		v = 255;
		wheel1Tar.vel = 0;
		wheel2Tar.vel = 0;
		wheel3Tar.vel = 0;
		wheel4Tar.vel = 0;
	}
	//有轮似了，全体亮鲜绿色
	if(HB.wheel1 > 20 || HB.wheel2 > 20 || HB.wheel3 > 20){
		h = 60;
		s = 255;
		v = 255;
		//顺手把车停了
		wheel1Tar.vel = 0;
		wheel2Tar.vel = 0;
		wheel3Tar.vel = 0;
		wheel4Tar.vel = 0;
	}

	// static uint32_t cnt = 0;
	// cnt++;
	// cnt %= 1800;

	wheel1Tar.hsv.h = h;
	wheel1Tar.hsv.s = s;
	wheel1Tar.hsv.v = v;
	wheel2Tar.hsv.h = h;
	wheel2Tar.hsv.s = s;
	wheel2Tar.hsv.v = v;
	wheel3Tar.hsv.h = h;
	wheel3Tar.hsv.s = s;
	wheel3Tar.hsv.v = v;
	wheel4Tar.hsv.h = h;
	wheel4Tar.hsv.s = s;
	wheel4Tar.hsv.v = v;

}