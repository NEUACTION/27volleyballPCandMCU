#include "user_task.h"
#include "user_control.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_usart.h"
#include "vofa.h"
#include "zlr_math.h"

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

/* 全局句柄：CMSIS 用户任务 ID；User_Task_Init 成功创建后有效。 */
osThreadId_t user_task = NULL;
/* 全局句柄：FreeRTOS 用户任务句柄；任务入口启动后写入，供任务通知等用途。 */
TaskHandle_t user_task_handle = NULL;

/**
 * @brief 将毫秒转换为系统节拍数
 * @param timeout_ms 超时时间，单位毫秒
 * @retval TickType_t 对应的系统节拍数
 */
/* 函数：将毫秒超时转换为 RTOS Tick；零超时不等待，0xFFFFFFFF 表示永久等待。 */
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

/* 函数：按调用次数产生指定时长的蜂鸣开关节拍；返回 1 表示蜂鸣周期结束。 */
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

	beep_Cnt++;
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
/* 函数：运行成功后提示蜂鸣两次；当前函数保留，主任务调用点已注释。 */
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
/* 函数：启动 UART、FDCAN、USB 及用户控制任务；系统启动时调用一次。 */
void User_Task_Init(void)
{
	/* UART8：TX 用 VOFA，RX 用 DMA+IDLE */
	(void)User_UART8_RxDmaStart();
	
	// FDCAN 初始化
	FDCAN_ENABLE();
	// 光电串口初始化
	USART_ENABLE();
	// USB通信初始化
	User_Communication_Init();

	// 注册FDCAN回调
	User_FDCAN_RegisterRxCallback(User_FDCAN_RxTaskParse);
	// 注册USB回调：在 UsbRxTask 上下文解析PC帧
	UsbRx_RegisterCallback(GetPCMsg);

	// 设置驱动器初始状态
	RobotInit();

	SendPs();

	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);
	__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, 1010);

	valve_num[12] = 1;//灯带常亮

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
/* 函数：每 5 ms 执行控制周期任务；当前负责复位、腿部目标更新及调试输出。 */
void User_Task(void *argument)
{
	(void)argument;
	user_task_handle = xTaskGetCurrentTaskHandle();

	/* last_wake/period 用于固定 5 ms 周期；cnt/colorcnt 为循环内调试节拍计数。 */
	TickType_t last_wake = xTaskGetTickCount();
	const TickType_t period = pdMS_TO_TICKS(5);

	uint32_t cnt = 0;
	uint32_t colorcnt = 0;
	gRobot.start = 0;//初始化保险
	// reset_flag = 0;
	gRobot.reset_flag = 0;
	firstok = 0;



	/* reset_flag 保存跨周期复位状态。 */
	static bool reset_flag = false;

	for (;;)
	{
		vTaskDelayUntil(&last_wake, period);

		/* 蜂鸣器：每个 5ms 节拍都要执行一次，Beep_Time 才会递减到 0 */
		Beep_Control();

		/* 这里写每 5ms 需要执行的逻辑 */
		/* 获取驱动器最新消息 */
		User_Control_GetDriverMsgsSnapshot(&driverMsgs);
		SendPCMsg();
    	// PosCtrl(&hfdcan3, PTP_MODE, SLIDE,100.f, 1.f, 1.f)  ;                                                                                                                                                                                                                                                                                                                                                                           
		// 心跳包自增
		HB_Add();
		// Silence();
		static int cntTest = 0;
		cntTest++;
		// GetPSNum();
		// if(gRobot.runSucceedFlag)
		// {
		// wheel1Tar.vel = wheel2Tar.vel = wheel3Tar.vel = wheel4Tar.vel = 0.f;
		// wheel1Tar.pos = wheel2Tar.pos = wheel3Tar.pos = wheel4Tar.pos = 0.f;

		// {
		// Silence();
		// 	SteeringWheelCtrl(&hfdcan1, WHEEL1, wheel1Tar.vel, wheel1Tar.pos, wheel1Tar.hsv);
		// 	SteeringWheelCtrl(&hfdcan1, WHEEL2, wheel3Tar.vel, wheel3Tar.pos, wheel3Tar.hsv);
		// 	SteeringWheelCtrl(&hfdcan3, WHEEL3, wheel2Tar.vel, wheel2Tar.pos, wheel2Tar.hsv); 
		// 	SteeringWheelCtrl(&hfdcan3, WHEEL4, wheel4Tar.vel, wheel4Tar.pos, wheel4Tar.hsv);
		// }
/*阶段0复位*/
		// DEBUG("mode%d",gRobot.mode);
		if(!reset_flag)
		{
			
			reset_flag = reset_control();
			
			// continue;
			
		} // 复位完成后才执行正常控制逻辑
		/*一阶段，成功返回ok,舵轮到常位，腿使能和控制模式，臂抬起且等完，放好球，按下开关*/
		if (reset_flag)
		{
			changeMode();
		}
		
		gRobot.reset_flag = reset_flag && firstok;
		DEBUG("%f %f %f %f %f %f", arm1Tar.vel, arm1Tar.vel_kp, arm1Tar.vel_ki, arm2Tar.vel, arm2Tar.vel_kp, arm2Tar.vel_ki);
			// DEBUG("%d %d /r /n", gRobot.reset_flag, plateMsg.reset_pos_ok_flag);
		// DEBUG("%d ", gRobot.mode);	
		// 		// gethit_pos();
		// 		getHitPos();
		// 		Leg_PosCtrl();
			
		// 		// PosCtrl(&FDCAN_WL, PTP_MODE, LEG1, (int32_t)(leg1Tar.pos * 4096.f), 2.0, 0.15);
		// 		// PosCtrl(&FDCAN_WL, PTP_MODE, LEG2, (int32_t)(leg2Tar.pos * 4096.f), 2.0, 0.15);
		// 		// PosCtrl(&FDCAN_WL, PTP_MODE, LEG3, (int32_t)(leg3Tar.pos * 4096.f), 2.0, 0.15);
		// 		// PosCtrl(&FDCAN_WL, PTP_MODE, LEG4, (int32_t)(leg4Tar.pos * 4096.f), 2.0, 0.15);
			
		// tarVel = (lastTarPos1 - leg1Tar.pos) / 0.005;
		// lastTarPos1 = leg1Tar.pos;
		// DEBUG("%d %f  %f %f %f %f %f %f %f %f %f %f %f %f %f %d %d %d %d\r\n" , cntTest, -leg1Tar.pos,
		// 		-leg1Msg.pos, leg2Msg.pos, -leg3Msg.pos, leg4Msg.pos,
		// 		tarVel,-leg1Msg.vel, leg2Msg.vel, -leg3Msg.vel,
		// 		leg4Msg.vel, leg1Msg.currQ, leg2Msg.currQ, leg3Msg.currQ, leg4Msg.currQ,
		// 		leg1Msg.error, leg2Msg.error, leg3Msg.error, leg4Msg.error);

		/* 机器人控制 */
		// gRobot.reset_flag = 1;
		// Start_Info();
		// DEBUG("restart2 pos%f vel%f \r\n", leg1Tar.pos, leg1Tar.vel);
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
		// DEBUG("pvt %f %f %f %f")
		
		// if ((cnt % 200U) == 0U)
		// {
		// 	DEBUG("RESET_STATE,done=%u,plate_reset_ok=%u,mode=%u,firstok=%u,reported_reset=%u,start=%u,motorcontrol=%u,plate_mode=%u,plate_vel=%.3f,logdrop=%lu\r\n",
		// 		  (unsigned int)reset_flag,
		// 		  (unsigned int)plateMsg.reset_pos_ok_flag,
		// 		  (unsigned int)gRobot.mode,
		// 		  (unsigned int)firstok,
		// 		  (unsigned int)gRobot.reset_flag,
		// 		  (unsigned int)gRobot.start,
		// 		  (unsigned int)(gRobot.start == 1U),
		// 		  (unsigned int)plateTar.mode,
		// 		  (double)plateTar.vel,
		// 		  (unsigned long)User_UART8_GetTxDropped());
		// }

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

// /* 函数：以梯形速度曲线生成四腿位置目标；当前主任务未调用此旧实现。 */
// void gethit_pos()
// {
// 	static int stage = 0;
// 	static float tarvel = 1.0f;
// 	static float vel = 0;//速度
// 	static float dt = 0.005;//周期
// 	static float POS = 0;//当前路程
// 	static float s1 = 0.33;//加速段路程
// 	static float s2 = 0.34;//匀速段路程
// 	static float s3 = 0.33;//减速段
// 	static float a1 = 0;//加速度
// 	static float a2 = 0; //减速度
// 	a1 = tarvel * tarvel / 2 / s1;
// 	a2 = tarvel * tarvel / 2 / s3;

// 	switch(stage)
// 	{
// 		case 0:
// 		{
// 			vel += a1 * dt;
// 			leg1Tar.pos_kp = 1.5f;
// 			leg1Tar.pos_kd = 0.0005f;
// 			leg2Tar.pos_kp = 1.5f;
// 			leg2Tar.pos_kd = 0.0005f;
// 			leg3Tar.pos_kp = 1.5f;
// 			leg3Tar.pos_kd = 0.0005f;
// 			leg4Tar.pos_kp = 1.5f;
// 			leg4Tar.pos_kd = 0.0005f;

// 			POS += vel * dt;

// 			leg1Tar.pos = -POS - 0.020f;
// 			leg2Tar.pos = POS;
// 			leg3Tar.pos = -POS;
// 			leg4Tar.pos = POS;
// 			if(POS >= s1)
// 			{
// 				vel = tarvel;
// 				stage = 1;
// 			}
// 			break;
// 		}
		
// 		case 1:
// 		{
// 			vel = tarvel;
// 			leg1Tar.pos_kp = 1.5f;
// 			leg1Tar.pos_kd = 0.0005f;
// 			leg2Tar.pos_kp = 1.5f;
// 			leg2Tar.pos_kd = 0.0005f;
// 			leg3Tar.pos_kp = 1.5f;
// 			leg3Tar.pos_kd = 0.0005f;
// 			leg4Tar.pos_kp = 1.5f;
// 			leg4Tar.pos_kd = 0.0005f;

// 			POS += vel * dt;

// 			leg1Tar.pos = -POS - 0.025f;
// 			leg2Tar.pos = POS;
// 			leg3Tar.pos = -POS - 0.005f;
// 			leg4Tar.pos = POS;
// 			if(POS >= s1 + s2)
// 			{
// 				stage = 2;
// 			}
// 			break;
// 		}
// 		case 2:
// 		{
// 			leg1Tar.pos_kp = 1.5f;
// 			leg1Tar.pos_kd = 0.0005f;
// 			leg2Tar.pos_kp = 1.5f;
// 			leg2Tar.pos_kd = 0.0005f;
// 			leg3Tar.pos_kp = 1.5f;
// 			leg3Tar.pos_kd = 0.0005f;
// 			leg4Tar.pos_kp = 1.5f;
// 			leg4Tar.pos_kd = 0.0005f;

// 			POS += vel * dt;

// 			leg1Tar.pos = -POS - 0.030f;
// 			leg2Tar.pos = POS;
// 			leg3Tar.pos = -POS - 0.010f;
// 			leg4Tar.pos = POS;
// 			vel -= a2 * dt;
// 			if(POS > s1 + s2 + s3)
// 			{
// 				stage = 3;
// 			}
// 			break;
// 		}
// 		default:
// 			break;

// 	}

// 	// pos = pos + 0.005f;
// 	// if(pos >= 0.75f)
// 	// {
// 	// 	pos = 0.75f;
// 	// }
// 	// return pos;
// }

// /* 函数：按角度域规划计算四腿位置与位置增益；当前存在同名重复定义，须由工程维护者确认意图。 */
// void getHitPos()
// {
// 	static float pos = 0.0f;
	
// 	static double dt = 0.005;//周期
// 	static double t = 0.0;
// 	static double t_total;
// 	static bool initialized = false;
// 	if (!initialized)
//     { 
//         // init_motion_profile();
// 		init_theta_profile();
//         t_total = tp.t_acc + tp.t_const + tp.t_dec;
//         initialized = true;
//     }
// 	// double revs = get_motor_revs_at_time(t);
// 	double revs = get_motor_revs_theta_plan(t);
// 	if ( t < t_total)
// 	{
		
// 		t += dt;
// 	}

// 	pos = (float) revs;
// 	leg1Tar.pos = -pos;
// 	leg2Tar.pos = pos;
// 	leg3Tar.pos = -pos;
// 	leg4Tar.pos = pos;
// 	if (t <= tp.t_acc) 
// 	{
//         // 加速段 5次多项式
//     	leg1Tar.pos_kp = 12.0f;
// 		leg1Tar.pos_kd = 0.0005f;
// 		leg2Tar.pos_kp = 11.8f;
// 		leg2Tar.pos_kd = 0.0005f;
// 		leg3Tar.pos_kp = 10.8f;
// 		leg3Tar.pos_kd = 0.0005f;
// 		leg4Tar.pos_kp = 11.5f;
// 		leg4Tar.pos_kd = 0.0005f;
//     } 
//     else if (t <= tp.t_acc + tp.t_const) 
// 	{
//         // 匀速段
//     	leg1Tar.pos_kp = 10.5f;
// 		leg1Tar.pos_kd = 0.0005f;
// 		leg2Tar.pos_kp = 9.8f;
// 		leg2Tar.pos_kd = 0.0005f;
// 		leg3Tar.pos_kp = 10.0f;
// 		leg3Tar.pos_kd = 0.0005f;
// 		leg4Tar.pos_kp = 10.5f;
// 		leg4Tar.pos_kd = 0.0005f;
//     } 
//     else if (t <= tp.t_acc + tp.t_const + tp.t_dec) 
// 	{
//         // 减速段 5次多项式
//     	leg1Tar.pos_kp = 9.0f;
// 		leg1Tar.pos_kd = 0.0005f;
// 		leg2Tar.pos_kp = 8.8f;
// 		leg2Tar.pos_kd = 0.0005f;
// 		leg3Tar.pos_kp = 9.0f;
// 		leg3Tar.pos_kd = 0.0005f;
// 		leg4Tar.pos_kp = 9.5f;
// 		leg4Tar.pos_kd = 0.0005f;
//     } 
//     else 
// 	{
//      	leg1Tar.pos_kp = 9.0f;
// 		leg1Tar.pos_kd = 0.0005f;
// 		leg2Tar.pos_kp = 8.8f;
// 		leg2Tar.pos_kd = 0.0005f;
// 		leg3Tar.pos_kp = 9.0f;
// 		leg3Tar.pos_kd = 0.0005f;
// 		leg4Tar.pos_kp = 9.5f;
// 		leg4Tar.pos_kd = 0.0005f;
//     }
// }

// /* 函数：按角度域规划计算速度与 MIT 增益；该同名定义与前一函数冲突，当前调用状态不确定。 */
// void getHitPosPVT()
// {
// 	static float pos = 0.0f;
// 	static float vel = 0.0f;
// 	static double dt = 0.005;//周期
// 	static double t = 0.0;
// 	static double t_total;
// 	static bool initialized = false;
// 	if (!initialized)
//     { 
//         // init_motion_profile();
// 		init_theta_profile();
//         t_total = tp.t_acc + tp.t_const + tp.t_dec;
//         initialized = true;
//     }
// 	// double revs = get_motor_revs_at_time(t);
// 	double revs = get_motor_revs_theta_plan(t);
// 	double vel1 = get_motor_vel_at_time(t);
// 	// float tor = 
// 	if ( t < t_total)
// 	{
		
// 		t += dt;
// 	}

// 	pos = (float) revs;
// 	leg1Tar.pos = -pos;
// 	leg2Tar.pos = pos;
// 	leg3Tar.pos = -pos;
// 	leg4Tar.pos = pos;
// 	vel = (float) vel1;
// 	leg1Tar.vel = -vel;
// 	leg2Tar.vel = vel;
// 	leg3Tar.vel = -vel;
// 	leg4Tar.vel = vel;
// 	if (t <= tp.t_acc) 
// 	{
//         // 加速段 5次多项式
//     	leg1Tar.mit_kp = 1.0f;
// 		leg1Tar.mit_kd = 1.0f;
// 		leg2Tar.mit_kp = 1.0f;
// 		leg2Tar.mit_kd = 1.0f;
// 		leg3Tar.mit_kp = 1.0f;
// 		leg3Tar.mit_kd = 1.0f;
// 		leg4Tar.mit_kp = 1.0f;
// 		leg4Tar.mit_kd = 1.0f;
//     } 
//     else if (t <= tp.t_acc + tp.t_const) 
// 	{
//         // 匀速段
//     	leg1Tar.mit_kp = 1.0f;
// 		leg1Tar.mit_kd = 1.0f;
// 		leg2Tar.mit_kp = 1.0f;
// 		leg2Tar.mit_kd = 1.0f;
// 		leg3Tar.mit_kp = 1.0f;
// 		leg3Tar.mit_kd = 1.0f;
// 		leg4Tar.mit_kp = 1.0f;
// 		leg4Tar.mit_kd = 1.0f;
//     } 
//     else if (t <= tp.t_acc + tp.t_const + tp.t_dec) 
// 	{
//         // 减速段 5次多项式
//     	leg1Tar.mit_kp = 1.0f;
// 		leg1Tar.mit_kd = 1.0f;
// 		leg2Tar.mit_kp = 1.0f;
// 		leg2Tar.mit_kd = 1.0f;
// 		leg3Tar.mit_kp = 1.0f;
// 		leg3Tar.mit_kd = 1.0f;
// 		leg4Tar.mit_kp = 1.0f;
// 		leg4Tar.mit_kd = 1.0f;
//     } 
//     else 
// 	{
//     	leg1Tar.mit_kp = 1.0f;
// 		leg1Tar.mit_kd = 1.0f;
// 		leg2Tar.mit_kp = 1.0f;
// 		leg2Tar.mit_kd = 1.0f;
// 		leg3Tar.mit_kp = 1.0f;
// 		leg3Tar.mit_kd = 1.0f;
// 		leg4Tar.mit_kp = 1.0f;
// 		leg4Tar.mit_kd = 1.0f;
//     }
// }
/* 函数：限幅并向四腿下发位置目标；当前主任务调用。 */
void Leg_PosCtrl(void)
{
	static float TAR_LIMIT = 1.05f;
	bool safe_flag = true;
	static int LEGS[4] = {LEG1, LEG2, LEG3, LEG4};
	float LegsPos[4] = {leg1Tar.pos, leg2Tar.pos, leg3Tar.pos, leg4Tar.pos};

	for(int i = 0; i < 4; i++)
	{
		if(LegsPos[i] > TAR_LIMIT)
		{
			LegsPos[i] = TAR_LIMIT;
		}
		else if(LegsPos[i] < -TAR_LIMIT)
		{
			LegsPos[i] = -TAR_LIMIT;
		}
	}

	// if(fabsf(leg1Msg.pos - leg3Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG1, DISABLE);
	// 	safe_flag = false;
	// }

	// if(fabsf(leg2Msg.pos - leg4Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG2, DISABLE);
	// 	safe_flag = false;
	// }

	if(safe_flag)
	{
		SetLimits(&hfdcan1, PTP_MODE, LEGS[0],
        -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[1],
        -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[2],
        -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[3],
        -1, -1, 68.0f);
		PosCtrl(&hfdcan1, PTP_MODE, LEGS[0], LegsPos[0], leg1Tar.pos_kp , leg1Tar.pos_kd);
		PosCtrl(&hfdcan1, PTP_MODE, LEGS[1], LegsPos[1], leg2Tar.pos_kp , leg2Tar.pos_kd);
		PosCtrl(&hfdcan1, PTP_MODE, LEGS[2], LegsPos[2], leg3Tar.pos_kp , leg3Tar.pos_kd);
		PosCtrl(&hfdcan1, PTP_MODE, LEGS[3], LegsPos[3], leg4Tar.pos_kp , leg4Tar.pos_kd);
	}
}
void Leg_VelCtrl(void)
{
	// static float TAR_LIMIT = 1.05f;
	bool safe_flag = true;
	static int LEGS[4] = {LEG1, LEG2, LEG3, LEG4};
	motorTarget_t *legTar[4] = {&leg1Tar, &leg2Tar, &leg3Tar, &leg4Tar};
	driverMsg_t *legMsg[4] = {&leg1Msg, &leg2Msg, &leg3Msg, &leg4Msg};


	// for(int i = 0; i < 4; i++)
	// {
	// 	if(LegsVel[i] > TAR_LIMIT)
	// 	{
	// 		LegsVel[i] = TAR_LIMIT;
	// 	}
	// 	else if(LegsVel[i] < -TAR_LIMIT)
	// 	{
	// 		LegsVel[i] = -TAR_LIMIT;
	// 	}
	// }

	// if(fabsf(leg1Msg.pos - leg3Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG1, DISABLE);
	// 	safe_flag = false;
	// }

	// if(fabsf(leg2Msg.pos - leg4Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG2, DISABLE);
	// 	safe_flag = false;
	// }

	if(safe_flag)
	{
		// SetLimits(&hfdcan1, PTP_MODE, LEGS[0],
        // -1, -1, 68.0f);
		// SetLimits(&hfdcan1, PTP_MODE, LEGS[1],
        // -1, -1, 68.0f);
		// SetLimits(&hfdcan1, PTP_MODE, LEGS[2],
        // -1, -1, 68.0f);
		// SetLimits(&hfdcan1, PTP_MODE, LEGS[3],
        // -1, -1, 68.0f);
		for (int i = 0; i < 4; i++) 
		{
			legTar[i]->mode = 1;
    		DriverControl(&hfdcan1, LEGS[i], legTar[i], legMsg[i]);
		}
		// DriverControl(&hfdcan1, LEGS[0], legTar[0], legMsg[0]);
		// DriverControl(&hfdcan1, LEGS[1], legTar[1], legMsg[1]);
		// DriverControl(&hfdcan1, LEGS[3], legTar[3], legMsg[3]);
		
		// // SetDriverState(&hfdcan1, PTP_MODE, LEG2, DISABLE);
		
		// SetDriverState(&hfdcan1, PTP_MODE, LEG3, DISABLE);
		// VelCtrl(&hfdcan1, PTP_MODE, LEGS[0], LegsVel[0], -1, -1);
		// VelCtrl(&hfdcan1, PTP_MODE, LEGS[1], LegsVel[1], leg2Tar.pos_kp , leg2Tar.pos_kd);
		// VelCtrl(&hfdcan1, PTP_MODE, LEGS[2], LegsVel[2], leg3Tar.pos_kp , leg3Tar.pos_kd);
		// VelCtrl(&hfdcan1, PTP_MODE, LEGS[3], LegsVel[3], leg4Tar.pos_kp , leg4Tar.pos_kd);
	}
}
/*注意限幅*/
/* 函数：限幅四腿位置与速度并下发 PVT 控制；当前声明供上层动作流程使用。 */
void LegPVTCtrl(void)
{
	const float TAR_LIMIT = 1.05f;
	const float VEL_LIMIT = 20.05f;
	const float RAD_PER_REV = 2.0f * PI;
	bool safe_flag = true;
	static const uint8_t LEGS[4] = {LEG1, LEG2, LEG3, LEG4};
	float LegsPos[4] = {leg1Tar.pos, leg2Tar.pos, leg3Tar.pos, leg4Tar.pos};
	float LegsVel[4] = {leg1Tar.vel, leg2Tar.vel, leg3Tar.vel, leg4Tar.vel};

	for(int i = 0; i < 4; i++)
	{
		if(LegsPos[i] > TAR_LIMIT)
		{
			LegsPos[i] = TAR_LIMIT;
		}
		else if(LegsPos[i] < -TAR_LIMIT)
		{
			LegsPos[i] = -TAR_LIMIT;
		}

		if(LegsVel[i] > VEL_LIMIT)
		{
			LegsVel[i] = VEL_LIMIT;
		}
		else if(LegsVel[i] < -VEL_LIMIT)
		{
			LegsVel[i] = -VEL_LIMIT;
		}
	}

	// if(fabsf(leg1Msg.pos - leg3Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG1, DISABLE);
	// 	safe_flag = false;
	// }

	// if(fabsf(leg2Msg.pos - leg4Msg.pos) > DLimitPos)
	// {
	// 	SetDriverState(&hfdcan3, PTP_MODE, LEG2, DISABLE);
	// 	safe_flag = false;
	// }

	if(safe_flag)
	{
		PVTCtrl(&hfdcan1, LEGS[0], LegsPos[0] * RAD_PER_REV, LegsVel[0] * RAD_PER_REV, leg1Tar.mit_kp, leg1Tar.mit_kd, leg1Tar.tor);
		PVTCtrl(&hfdcan1, LEGS[1], LegsPos[1] * RAD_PER_REV, LegsVel[1] * RAD_PER_REV, leg2Tar.mit_kp, leg2Tar.mit_kd, leg2Tar.tor);
		PVTCtrl(&hfdcan1, LEGS[2], LegsPos[2] * RAD_PER_REV, LegsVel[2] * RAD_PER_REV, leg3Tar.mit_kp, leg3Tar.mit_kd, leg3Tar.tor);
		PVTCtrl(&hfdcan1, LEGS[3], LegsPos[3] * RAD_PER_REV, LegsVel[3] * RAD_PER_REV, leg4Tar.mit_kp, leg4Tar.mit_kd, leg4Tar.tor);
	}
}
void Silence(void)
{


    SILENCE(&hfdcan3, PTP_MODE, ARM1);
    SILENCE(&hfdcan3, PTP_MODE, ARM2);
    SILENCE(&hfdcan3, PTP_MODE, SLIDE);
    SILENCE(&hfdcan3, PTP_MODE, PLATE);

    SILENCE(&hfdcan1, PTP_MODE, LEG1);
    SILENCE(&hfdcan1, PTP_MODE, LEG2);
    SILENCE(&hfdcan1, PTP_MODE, LEG3);
    SILENCE(&hfdcan1, PTP_MODE, LEG4);

    SILENCE(&hfdcan1, PTP_MODE, WHEEL1);
    SILENCE(&hfdcan1, PTP_MODE, WHEEL2);
    SILENCE(&hfdcan3, PTP_MODE, WHEEL3);
    SILENCE(&hfdcan3, PTP_MODE, WHEEL4);
}