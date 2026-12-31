#include "user_task.h"
#include "chassis.h"
#include "user_control.h"
#include "motor_driver.h"
#include "chassis_driver.h"
#include "user_usart.h"
#include "vofa.h"
#include "zlr_math.h"
#include <math.h>
#include <stdio.h>
#include <string.h>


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

/* RXtask 上下文解析：按接收总线与驱动器 ID 分发舵轮及其他执行器反馈。 */
/* 回调：FDCAN1 处理四个舵轮和腿部反馈；FDCAN3 处理上肢等驱动反馈。 */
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

    /* 同一帧 32 字节反馈中，车轮航向角和轮向转速各占一个 8 字节数据块，二者齐全才刷新心跳。 */
    if (msg->bus == &hfdcan1)
	{
        SteeringWheelMsg_t *wheel = NULL;
        uint8_t *hb = NULL;
        switch (dn)
		{
            case WHEEL1: wheel = &wheel1Msg; hb = &HB.wheel1; break;
            case WHEEL2: wheel = &wheel2Msg; hb = &HB.wheel2; break;
            case WHEEL3: wheel = &wheel3Msg; hb = &HB.wheel3; break;
            case WHEEL4: wheel = &wheel4Msg; hb = &HB.wheel4; break;
            default: break;
        }
        if (wheel)
		{
            if (msg->header.IdType != FDCAN_STANDARD_ID || msg->header.RxFrameType != FDCAN_DATA_FRAME) return;
            taskENTER_CRITICAL();
            bool valid = GetSteeringWheelMsg(wheel, msg->data, msg->data_len);
            if (valid)
            {
                wheel->rx_tick = xTaskGetTickCount();
                wheel->valid = true;
                *hb = 0;
            }

            taskEXIT_CRITICAL();
            return;
        }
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
		/* FDCAN1：这里只解析四个腿部电机的反馈，舵轮反馈已在上方处理。 */
		if (msg->bus == &hfdcan1)
		{
			switch (dn)
			{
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
	
		/* FDCAN3：当前仅分发滑台、击球盘与击球臂反馈。 */
		if (msg->bus == &hfdcan3)
		{
			switch (dn)
			{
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

#if RUN_MODE == CHASSIS_TEST
/* CHASSIS_TEST 下，CAN3 的击球臂驱动器编号为 1 至 4。启动阶段重复下发失能，覆盖驱动器启动较慢的情况。 */
static void DisableHitArms(void)
{
    bool queued_all = true;
    for (unsigned attempt = 0U; attempt < 5U; ++attempt)
    {
        for (uint8_t id = 1U; id <= 4U; ++id)
        {
            if (SetDriverState(&hfdcan3, PTP_MODE, id, DISABLE) != HAL_OK)
                queued_all = false;
        }
        if (attempt + 1U < 5U)
            osDelay(100U);
    }
    DEBUG("CAN3 hit-arm disable %s (queued, not driver-state confirmation)\r\n",
          queued_all ? "queued" : "queue error");
}
#endif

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
	/* 独立调试跳过上层驱动器、阀、PWM 和 PC 控制。 */
#if RUN_MODE != ROBOT_MODE
    BEEP_OFF;
    User_UART8_TxInit();
    FDCAN_ENABLE();
    User_FDCAN_RegisterRxCallback(User_FDCAN_RxTaskParse);
#if RUN_MODE == CHASSIS_TEST
    DisableHitArms();
#endif
#else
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
#endif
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
			.name = "user_task", .stack_size = (RUN_MODE == CHASSIS_TEST ? 6144U : 4096U),
			.priority = osPriorityAboveNormal
		};
		user_task = osThreadNew(User_Task, NULL, &userTask_attributes);
	}
}

#if RUN_MODE == CHASSIS_TEST
#if CHASSIS_UART8_FORMAT == UART8_TEXT
/* 用整数拆出小数部分，避免精简版 printf 未开启浮点格式时丢失数据。 */
static void FormatValue(char buf[20], float value, unsigned scale)
{
    if (!isfinite(value) || fabsf(value) > 1000000.0f)
    {
        strcpy(buf, "invalid");
        return;
    }
    unsigned n = (unsigned)(fabsf(value) * scale + 0.5f);
    snprintf(buf, 20, "%s%u.%0*u", value < 0 && n ? "-" : "", n / scale, scale == 10U ? 1 : 3, n % scale);
}
#endif

/* 手动解析毫米数，避开 newlib-nano 默认未启用的 scanf 浮点输入。最多接受三位小数。 */
static bool ParseMmValue(const char **cursor, float *value)
{
    const char *p = *cursor;
    bool negative = false;
    if (*p == '-' || *p == '+')
    {
        negative = (*p == '-');
        ++p;
    }
    if (*p < '0' || *p > '9') return false;

    int32_t whole = 0;
    while (*p >= '0' && *p <= '9')
    {
        int32_t digit = *p++ - '0';
        if (whole > 1500 || whole * 10 + digit > 1500) return false;
        whole = whole * 10 + digit;
    }

    int32_t fraction = 0;
    unsigned fraction_digits = 0U;
    if (*p == '.')
    {
        ++p;
        while (*p >= '0' && *p <= '9')
        {
            if (fraction_digits >= 3U) return false;
            fraction = fraction * 10 + (*p++ - '0');
            ++fraction_digits;
        }
        if (fraction_digits == 0U) return false;
    }
    while (fraction_digits < 3U)
    {
        fraction *= 10;
        ++fraction_digits;
    }

    int32_t milli_mm = whole * 1000 + fraction;
    *value = (negative ? -(float)milli_mm : (float)milli_mm) / 1000.0f;
    *cursor = p;
    return true;
}

static bool ParseXYCommand(const char *text, float *x_mm, float *y_mm)
{
    if (text[0] != 'X' || text[1] != 'Y' || text[2] != ' ') return false;
    const char *p = text + 2;
    while (*p == ' ') ++p;
    if (!ParseMmValue(&p, x_mm) || *p != ' ') return false;
    while (*p == ' ') ++p;
    if (!ParseMmValue(&p, y_mm)) return false;
    while (*p == ' ') ++p;
    return *p == '\0';
}

/* 每 20 ms 向 UART8 队列提交一帧。心跳和实际值来自控制使用的同一份反馈快照。 */
static void SendChassisData(void)
{
    const SteeringWheelMsg_t *msg[] = {&driverMsgs.wheel1Msg, &driverMsgs.wheel2Msg, &driverMsgs.wheel3Msg, &driverMsgs.wheel4Msg};
    const SteeringWheelTar_t *tar[] = {&wheel1Tar, &wheel2Tar, &wheel3Tar, &wheel4Tar};
    int hb[4];
    for (int i = 0; i < 4; ++i)
        hb[i] = msg[i]->valid ? driverMsgs.wheelHB[i] : -1;

#if CHASSIS_UART8_FORMAT == UART8_JUSTFLOAT
    /* CH0~3 心跳，CH4~19 每轮依次为航向期望、实际、轮速期望、实际。 */
    float data[28];
    for (int i = 0; i < 4; ++i)
    {
        int k = 4 + i * 4;
        data[i] = (float)hb[i];
        data[k] = tar[i]->pos;
        data[k + 1] = msg[i]->pos;
        data[k + 2] = tar[i]->vel;
        data[k + 3] = msg[i]->vel;
    }
    data[20] = chassis_cmd.x_mm;
    data[21] = chassis.x_mm;
    data[22] = chassis_cmd.y_mm;
    data[23] = chassis.y_mm;
    data[24] = 0.0f;  // 车体目标航向始终为本次起步方向
    data[25] = chassis.yaw_rad * 57.29578f;
    data[26] = (float)chassis.state;
    data[27] = (float)chassis.fault;
    const uint8_t tail[] = {0x00, 0x00, 0x80, 0x7F};
    uint8_t frame[sizeof(data) + sizeof(tail)];
    memcpy(frame, data, sizeof(data));
    memcpy(frame + sizeof(data), tail, sizeof(tail));
    (void)User_UART8_QueueTx(frame, sizeof(frame));
#else
    /* 文本中斜杠前为期望值，后为实际值。整行入队，避免多次发送造成半行丢失。 */
    char line[512], v[5][20];
    int used = snprintf(line, sizeof(line), "HB %d %d %d %d STATE %d FAULT %d",
                        hb[0], hb[1], hb[2], hb[3], (int)chassis.state, (int)chassis.fault);
    if (used < 0 || (size_t)used >= sizeof(line)) return;
    for (int i = 0; i < 4; ++i)
    {
        FormatValue(v[0], tar[i]->pos / 360.0f, 1000U);
        FormatValue(v[1], msg[i]->pos / 360.0f, 1000U);
        FormatValue(v[2], tar[i]->vel, 1000U);
        FormatValue(v[3], msg[i]->vel, 1000U);
        int n = snprintf(line + used, sizeof(line) - used, " W%d angle turn %s %s speed rps %s %s", i+1, v[0], v[1], v[2], v[3]);
        if (n < 0 || (size_t)n >= sizeof(line) - used) return;
        used += n;
    }
    FormatValue(v[0], chassis_cmd.x_mm, 10U);
    FormatValue(v[1], chassis.x_mm, 10U);
    FormatValue(v[2], chassis_cmd.y_mm, 10U);
    FormatValue(v[3], chassis.y_mm, 10U);
    FormatValue(v[4], chassis.yaw_rad * 57.29578f, 10U);
    int n = snprintf(line + used, sizeof(line) - used, " X %s %s Y %s %s yaw 0 %s\r\n",
                     v[0], v[1], v[2], v[3], v[4]);
    if (n > 0 && (size_t)n < sizeof(line) - used)
        (void)User_UART8_QueueTx((const uint8_t *)line, (uint16_t)(used + n));
#endif
}
#endif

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

#if RUN_MODE == CHASSIS_TEST
    uint32_t lastReport = last_wake;
    static char command[64];
    static size_t command_len;
    static bool command_bad;
    uint8_t input[64];
    (void)User_UART8_RxDmaStart();
    chassis_cmd.enable = 1U;
    DEBUG("CHASSIS 921600: XY x_mm y_mm | STOP | HELP\r\n");
    for (;;)
    {
        vTaskDelayUntil(&last_wake, period);
        User_Control_GetDriverMsgsSnapshot(&driverMsgs);
        HB_Add();
        size_t n = User_UART8_Read(input, sizeof input, 0U);
        for (size_t i = 0; i < n; ++i)
        {
            uint8_t c = input[i];
            if (c == '\r' || c == '\n')
            {
                command[command_len] = 0;
                float x, y;
                bool parsed = !command_bad && ParseXYCommand(command, &x, &y);
                const SteeringWheelMsg_t *wheels[] = {
                    &driverMsgs.wheel1Msg, &driverMsgs.wheel2Msg,
                    &driverMsgs.wheel3Msg, &driverMsgs.wheel4Msg
                };
                bool wheels_stopped = true;
                for (size_t w = 0; w < 4U; ++w)
                    if (!wheels[w]->valid || fabsf(wheels[w]->vel) > CHASSIS_STOP_RPS)
                        wheels_stopped = false;
                if (parsed && hypotf(x, y) <= CHASSIS_MAX_TRAVEL_MM && wheels_stopped &&
                    (chassis.state == CH_READY || chassis.state == CH_DONE))
                {
                    chassis_cmd.x_mm = x;
                    chassis_cmd.y_mm = y;
                    chassis_cmd.enable = 1U;
                    chassis_cmd.go = 1U;
                    DEBUG("CMD XY %.1f %.1f\r\n", x, y);
                }
                else if (!command_bad && !strcmp(command, "STOP"))
                {
                    ChassisTestStop();
                    DEBUG("CMD STOP\r\n");
                }
                else if (!command_bad && !strcmp(command, "HELP"))
                    DEBUG("CHASSIS 921600: XY x_mm y_mm | STOP | HELP\r\n");
                else if (command_len)
                {
                    if (!parsed) DEBUG("ERR syntax; use XY x_mm y_mm, up to 3 decimals\r\n");
                    else if (chassis.state != CH_READY && chassis.state != CH_DONE)
                        DEBUG("ERR state=%d; XY needs READY or DONE\r\n", (int)chassis.state);
                    else if (!wheels_stopped)
                        DEBUG("ERR wheels need valid feedback and speed <=%.2f rps\r\n", (double)CHASSIS_STOP_RPS);
                    else
                        DEBUG("ERR distance %.1f mm exceeds 1500 mm\r\n", hypotf(x, y));
                }
                command_len = 0U;
                command_bad = false;
            }
            else if (c >= 32U && c <= 126U && command_len + 1U < sizeof command && !command_bad)
                command[command_len++] = (char)c;
            else
                command_bad = true;
        }
        ChassisControl();
        if (driverMsgs.tick - lastReport >= pdMS_TO_TICKS(20))
        {
            lastReport = driverMsgs.tick;
            SendChassisData();
        }
    }
#else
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

		
        /* 底盘接管控制时，直接跳过本周期剩余的上层机构控制逻辑。 */
        if (ChassisControl())
		{
            reset_flag = false;
            continue;
        }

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
//
//
		// if(firstok == 0)
		// {
		// 	SetDriverMode(&hfdcan1, PTP_MODE , LEG1 , PVT_MODE ,0);
        //     SetDriverMode(&hfdcan1, PTP_MODE , LEG2 , PVT_MODE ,0);
        //     SetDriverMode(&hfdcan1, PTP_MODE , LEG3 , PVT_MODE ,0);
        //     SetDriverMode(&hfdcan1, PTP_MODE , LEG4 , PVT_MODE ,0);
		// 	firstok = 1;
		// }

		if ( gRobot.reset_flag == 1)
		{
			static int32_t timepvt = 0;
			if( timepvt <= 0) 
			{
				timepvt++;
				Silence();
			}
			else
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
			
		}
//
		// DEBUG("pvt %f %f %f %f",leg1Tar.mit_kp, leg2Tar.mit_kp, leg3Tar.mit_kp, leg4Tar.mit_kp);
		// DEBUG("pvt %d", testData); 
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
#endif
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
		SetLimits(&hfdcan1, PTP_MODE, LEGS[0], -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[1], -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[2], -1, -1, 68.0f);
		SetLimits(&hfdcan1, PTP_MODE, LEGS[3], -1, -1, 68.0f);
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
//
	//  leg1Tar.tor = 2.0f;
	//  leg2Tar.tor = 2.0f;
	//  leg3Tar.tor = 2.0f;
	//  leg4Tar.tor = 2.0f;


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

}
