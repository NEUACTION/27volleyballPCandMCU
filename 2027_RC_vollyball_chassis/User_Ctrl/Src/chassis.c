/* 文件说明：实现四舵轮运动学、轮速里程计和相对目标点跟随。 */
#include "chassis.h"

#include <math.h>
#if CHASSIS_PID_MODE == FUZZY_PID
#include "fuzzy_pid.h"
#endif

#define CHASSIS_PI_F                 (3.14159265358979323846f)

#define CHASSIS_DEG_TO_RAD           (CHASSIS_PI_F / 180.0f)  //角度-弧度

#define CHASSIS_WHEEL_CIRC_MM        (CHASSIS_PI_F * CHASSIS_DIAMETER_MM)  //轮周长

#define CHASSIS_ALIGN_DEG            (5.0f)   // 行驶和停车时允许的车轮航向误差（度）
#define CHASSIS_STOP_RPS             (0.04f)  //轮向静止速度门限，单位 r/s

#define CHASSIS_SETTLE_CYCLES        (30U)   //到达后静止判定所需连续周期数

#define CHASSIS_PREPARE_CYCLES       (600U)   //等待四个有效静止反馈的最大周期数

#define CHASSIS_RUN_CYCLES           (4000U)  // 单次目标运动的最大控制周期数

#define CHASSIS_NO_PROGRESS_CYCLES   (400U)  //连续无进展判定周期数

#define CHASSIS_PROGRESS_MM          (2.0f)  //最小有效的目标距离改善量

/* 复位反馈为 0°，俯视顺时针为正。下列值为各轮正转沿 +X 行驶时的车轮航向角，按 WHEEL1 至 WHEEL4 排列。 */
static const float steerZeroDeg[4] = {-165.0f, -15.0f, 15.0f, -15.0f};

/* 各轮轮心相对车体中心的位置符号，轮序为左后、右后、右前、左前。 */
static const float wheelPositionSignX[4] = {-1.0f, 1.0f, 1.0f, -1.0f};
static const float wheelPositionSignY[4] = {-1.0f, -1.0f, 1.0f, 1.0f};

/* 全局调试命令，由调试器或上层控制逻辑写入。 */
volatile ChCommand chassis_cmd;

#if RUN_MODE == CHASSIS_TEST
static uint32_t readyTimeMs;  // 四轮回零且静止后开始倒计时的时刻

void ChassisTestInit(float x_mm, float y_mm)
{
  chassis_cmd = (ChCommand){.x_mm = x_mm, .y_mm = y_mm};
  if (!isfinite(x_mm) || !isfinite(y_mm) || hypotf(x_mm, y_mm) > CHASSIS_MAX_TRAVEL_MM)
  {
    ChassisFault(CH_TARGET);
    return;
  }
  chassis_cmd.enable = x_mm != 0.0f || y_mm != 0.0f;
}

bool ChassisTestStep(const ChWheel actual[4], bool fresh, bool permitted, uint32_t now_ms)
{
  ChState before = chassis.state;
  chassis_cmd.go = 0U;
  if (before == CH_PREPARE || before == CH_READY)
  {
    /* 驱动器霍尔回零后才回复完整反馈。准备和倒计时期间四轮必须在零位且静止。 */
    for (int i = 0; i < 4; i++)
    {
      if (fabsf(actual[i].deg) > CHASSIS_HOME_TOL_DEG || fabsf(actual[i].rps) > CHASSIS_STOP_RPS)
        fresh = false;
    }
  }

  /* 只有首次就绪可以触发目标。到位和故障都不会再次倒计时。 */
  if (before == CH_READY && fresh && permitted && now_ms - readyTimeMs >= CHASSIS_COUNTDOWN_S * 1000U)
    chassis_cmd.go = 1U;
  ChassisStep(actual, fresh, permitted, true);
  if (chassis.state != CH_READY)
    return false;
  if (before == CH_PREPARE)
    readyTimeMs = now_ms;
  return (now_ms - readyTimeMs) % 1000U < CHASSIS_BEEP_MS;
}
#endif
/* 全局底盘状态，由底盘算法周期更新。 */
ChMotion chassis;

/* 半轮距固定，编译时检查配置，避免正解计算角速度时分母为零。 */
_Static_assert(CHASSIS_HALF_X_MM > 0.0f && CHASSIS_HALF_Y_MM > 0.0f, "Chassis half distances must be positive");

/**
 * @brief 将车轮航向角差限制到最短转向角范围。
 * @param angleDeg 输入角度差0-360，单位 degree。
 * @return 范围为 (-180, 180] degree 的角度差。
 */
static float AngleLimit(float angleDeg)
{
  angleDeg = fmodf(angleDeg, 360.0f);  //留余数
  if (angleDeg > 180.0f)
  {
    angleDeg -= 360.0f;
  }
  if (angleDeg <= -180.0f)
  {
    angleDeg += 360.0f;
  }
  return angleDeg;
}

/**
 * @brief 选择车轮航向劣弧，转角超过 90 度时反转轮向转速。
 * @param actualDeg 当前车轮航向角，单位度。
 * @param targetDeg 目标车轮航向角，单位度。
 * @param wheelSpeed 轮向转速指针，单位 r/s，必要时原地取反。
 * @return 劣弧对应的车轮目标航向角，单位度。
 */
static float GetminorPos(float actualDeg, float targetDeg, float *wheelSpeed)
{
  float angleDifference = AngleLimit(targetDeg - actualDeg);

  if (fabsf(angleDifference) > 90.0f)
  {
    angleDifference -= copysignf(180.0f, angleDifference);
    /* 等价于 PC 的 ifChange[num] = -1，直接反转调用方的轮向转速。 */
    *wheelSpeed = -*wheelSpeed;
  }
  return actualDeg + angleDifference;
}

/**
 * @brief 根据车体速度计算四舵轮目标角度和轮速。
 * @param vx 车体 Vx，单位 mm/s。
 * @param vy 车体 Vy，单位 mm/s。
 * @param wz 车体 ω，单位 rad/s。
 * @param actual 四个舵轮当前角度和轮向转速。
 * @param goal 输出四个舵轮目标角度和轮向转速。
 * @return 输入和所需机械参数有效时返回 true。
 */
bool ChassisInverse(float vx, float vy, float wz, const ChWheel actual[4], ChWheel goal[4])
{
  /* 从允许的最大转速开始记录峰值，四轮都未超限时，最后的缩放系数为 1。 */
  float peakRps = CHASSIS_MAX_RPS;

  /* actual 和 goal 分别指向反馈和目标数组。指针为空或速度出现无穷大、NaN 时放弃本次解算。 */
  if (actual == NULL || goal == NULL || !isfinite(vx) || !isfinite(vy) || !isfinite(wz))
  {
    return false;
  }

  for (int i = 0; i < 4; i++)
  {
    /* 轮心速度等于车体平移速度加自转切向速度。轮心坐标为 (x,y) 时，切向分量为 (-wz*y,wz*x)。 */
    float wheelVx = vx - wz * wheelPositionSignY[i] * CHASSIS_HALF_Y_MM;
    float wheelVy = vy + wz * wheelPositionSignX[i] * CHASSIS_HALF_X_MM;
    /* 合速度单位为 mm/s，除以轮周长得到轮向转速的大小，正负由劣弧选择决定。 */
    float wheelSpeed = hypotf(wheelVx, wheelVy) / CHASSIS_WHEEL_CIRC_MM;

    if (!isfinite(wheelSpeed) || !isfinite(actual[i].deg))
    {
      return false;
    }

    goal[i].deg = actual[i].deg;
    goal[i].rps = 0.0f;

    /* 接近零速时保留实测车轮航向，避免停车时因速度方向不确定而调整车轮航向。 */
    if (wheelSpeed < 0.0005f)
    {
      continue;
    }

    /* atan2f 从 +X 逆时针计角，驱动器顺时针为正，因此用标定角减去运动方向角。 */
    float targetDeg = steerZeroDeg[i] - atan2f(wheelVy, wheelVx) / CHASSIS_DEG_TO_RAD;
    /* 传入转速地址，车轮目标航向调整 180 度时轮向同时反转，轮心运动方向保持不变。 */
    goal[i].deg = GetminorPos(actual[i].deg, targetDeg, &wheelSpeed);
    goal[i].rps = wheelSpeed;
    peakRps = fmaxf(peakRps, fabsf(wheelSpeed));
  }

  /* 按四轮中的最大转速统一缩放，保持各轮速度比例。 */
  for (int i = 0; i < 4; i++)
  {
    goal[i].rps *= CHASSIS_MAX_RPS / peakRps;  
  }

  return true;
}

/**
 * @brief 根据舵轮反馈估算车体V和ω。
 * @param actual 四个舵轮实际角度和轮向转速。
 * @param vx 输出车体 Vx，单位 mm/s。
 * @param vy 输出车体 Vy，单位 mm/s。
 * @param wz 输出车体 ω，单位 rad/s。
 */
void ChassisForward(const ChWheel actual[4], float *vx, float *vy, float *wz)
{
  float sumVx = 0.0f;
  float sumVy = 0.0f;
  float sumMoment = 0.0f;
  float radiusSquared;

  /* 正解通过三个指针写回速度，缺少反馈数组或任一输出地址时直接返回。 */
  if (actual == NULL || vx == NULL || vy == NULL || wz == NULL)
  {
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    /* 将顺时针为正的车轮航向反馈换算为从 +X 逆时针计量的轮向正转方向角。 */
    float wheelAngle = (steerZeroDeg[i] - actual[i].deg) * CHASSIS_DEG_TO_RAD;
    float wheelVx = actual[i].rps * CHASSIS_WHEEL_CIRC_MM * cosf(wheelAngle);
    float wheelVy = actual[i].rps * CHASSIS_WHEEL_CIRC_MM * sinf(wheelAngle);

    sumVx += wheelVx;
    sumVy += wheelVy;
    sumMoment += wheelPositionSignX[i] * CHASSIS_HALF_X_MM * wheelVy - wheelPositionSignY[i] * CHASSIS_HALF_Y_MM * wheelVx;
  }

  radiusSquared = CHASSIS_HALF_X_MM * CHASSIS_HALF_X_MM + CHASSIS_HALF_Y_MM * CHASSIS_HALF_Y_MM;
  *vx = sumVx * 0.25f;
  *vy = sumVy * 0.25f;
  *wz = sumMoment / (4.0f * radiusSquared);
}

/**
 * @brief 清除四轮的轮向目标速度。
 */
static void StopWheels(void)
{
  chassis.yaw_cmd_rad_s = 0.0f;
  chassis.yaw_i_rad_s = 0.0f;
  for (int i = 0; i < 4; i++)
  {
    chassis.out[i].rps = 0.0f;
  }
}

/**
 * @brief 记录底盘故障并清除轮向目标速度。
 * @param reason 需要记录的故障原因。
 */
void ChassisFault(ChFault reason)
{
  if (chassis.state != CH_FAULT)
  {
    chassis.fault = reason;
  }
  chassis.parking = false;
  chassis.state = CH_FAULT;
  StopWheels();
}

#if CHASSIS_PID_MODE == FUZZY_PID
typedef FuzzyPID_t PositionPID_t;
#else
/* 普通 PID 只需保存积分项，固定目标的误差变化率等于实际速度的相反数。 */
typedef struct
{
  float integral; /* 积分项对应的速度，单位 mm/s。 */
} PositionPID_t;
#endif

static PositionPID_t pidX; /* 起步坐标系 X 轴位置环。 */
static PositionPID_t pidY; /* 起步坐标系 Y 轴位置环。 */

/* 每次接受相对目标时清除上次运动的积分和自适应增益。 */
static void ResetPositionPID(void)
{
#if CHASSIS_PID_MODE == FUZZY_PID
  FuzzyPID_Init(&pidX, CHASSIS_FUZZY_KP, CHASSIS_FUZZY_KI, CHASSIS_FUZZY_KD,
                chassis.target_x, CHASSIS_FUZZY_BOOST);
  FuzzyPID_Init(&pidY, CHASSIS_FUZZY_KP, CHASSIS_FUZZY_KI, CHASSIS_FUZZY_KD,
                chassis.target_y, CHASSIS_FUZZY_BOOST);
#else
  pidX.integral = 0.0f;
  pidY.integral = 0.0f;
#endif
}

/**
 * @brief 计算单轴目标速度，输入和输出均在起步坐标系下。
 * @param pid 当前轴的位置环实例。
 * @param error 目标位置减去估计位置，单位 mm。
 * @param velocity 里程计估计的实际速度，单位 mm/s。
 * @return 限制合速度前的单轴速度，单位 mm/s。
 */
static float PositionPID(PositionPID_t *pid, float error, float velocity)
{
#if CHASSIS_PID_MODE == FUZZY_PID
  /* PC 的输出沿用轮向转速尺度，转换为逆解所需的线速度。 */
  return fuzzy_pid_compute(pid, error, -velocity) * CHASSIS_WHEEL_CIRC_MM;
#else
  pid->integral += CHASSIS_KI * error * CHASSIS_DT;
  pid->integral = fmaxf(-CHASSIS_I_LIMIT_MM_S, fminf(CHASSIS_I_LIMIT_MM_S, pid->integral));
  return CHASSIS_KP * error + pid->integral - CHASSIS_KD * velocity;
#endif
}

#if CHASSIS_PID_MODE == FUZZY_PID
/* 沿用 PC 的 Mapdirvel，将速度投影到剩余位移方向。调用时距离已超过到达门限。 */
static void Mapdirvel(float errorX, float errorY, float *vx, float *vy)
{
  float scale = (*vx * errorX + *vy * errorY) / (errorX * errorX + errorY * errorY);
  *vx = scale * errorX;
  *vy = scale * errorY;
}
#endif

/* 控制车体航向不变，误差变化率取里程计角速度的相反数。 */
static float YawPID(void)
{
  float error = chassis.yaw_error_rad;
  if (fabsf(error) <= CHASSIS_YAW_TOL_DEG * CHASSIS_DEG_TO_RAD)  //误差在容忍范围内不调
  {
    chassis.yaw_i_rad_s = 0.0f;
    return 0.0f;
  }

  float integral = chassis.yaw_i_rad_s + CHASSIS_YAW_KI * error * CHASSIS_DT;
  integral = fmaxf(-CHASSIS_YAW_I_LIMIT, fminf(CHASSIS_YAW_I_LIMIT, integral));  //限制积分项最值
  float output = CHASSIS_YAW_KP * error + integral - CHASSIS_YAW_KD * chassis.wz_rad_s;
  if (fabsf(output) <= CHASSIS_YAW_MAX_RAD_S || output * error < 0.0f)
  {
    chassis.yaw_i_rad_s = integral;
  }
  return fmaxf(-CHASSIS_YAW_MAX_RAD_S, fminf(CHASSIS_YAW_MAX_RAD_S, output));
}

/* 平移阶段检查距离，原地纠偏阶段每减少 0.2 度视为有进展。 */
static bool MotionStalled(bool positionReached)
{
  bool progress = false;
  if (positionReached)  //平移已到位
  {
    float error = fabsf(chassis.yaw_error_rad);  //看航向进展
    if (!chassis.correcting_yaw || chassis.best_yaw_rad - error >= 0.2f * CHASSIS_DEG_TO_RAD)
    {
      chassis.best_yaw_rad = error;
      progress = true;
    }
  }
  else if (chassis.correcting_yaw || chassis.best_mm - chassis.remaining_mm >= CHASSIS_PROGRESS_MM)
  {
    chassis.best_mm = chassis.remaining_mm;
    progress = true;
  }

  chassis.correcting_yaw = positionReached;
  chassis.no_progress = progress ? 0U : chassis.no_progress + 1U;
  return chassis.no_progress >= CHASSIS_NO_PROGRESS_CYCLES;  //连续无进展判定停滞
}

/**
 * @brief 更新里程计并根据目标位置生成下一周期轮目标。
 * @param actual 四轮实际反馈。
 * @param still 四轮的轮向转速是否均低于静止速度门限。
 */
static void TracePoint(const ChWheel actual[4], bool still)
{
  float deltaYaw;
  float midYaw;
  float errorX;
  float errorY;
  float distance;
  float cosYaw;
  float sinYaw;
  ChWheel goal[4];
  bool wheelsAligned = true;

  ChassisForward(actual, &chassis.vx_mm_s, &chassis.vy_mm_s, &chassis.wz_rad_s);  //四轮实际反馈估计车体速度

  /* 里程计积分*/
  deltaYaw = chassis.wz_rad_s * CHASSIS_DT;
  midYaw = chassis.yaw_rad + deltaYaw * 0.5f;  // 本次运动相对起点的估算航向中值，不是固定的车头朝向。
  chassis.x_mm += CHASSIS_DT * (cosf(midYaw) * chassis.vx_mm_s - sinf(midYaw) * chassis.vy_mm_s);  //把车体速度转到起步坐标系，再乘周期累加位移
  chassis.y_mm += CHASSIS_DT * (sinf(midYaw) * chassis.vx_mm_s + cosf(midYaw) * chassis.vy_mm_s);
  chassis.yaw_rad += deltaYaw;
  /* 起步时的车体航向为零。将目标减实际的角差折回最短转角，车头左偏时需要向右纠正。 */
  chassis.yaw_error_rad = AngleLimit(-chassis.yaw_rad / CHASSIS_DEG_TO_RAD) * CHASSIS_DEG_TO_RAD;

  /* 目标和里程计都在起步坐标系内，两个方向的剩余位移共同决定离目标还有多远。 */
  errorX = chassis.target_x - chassis.x_mm;
  errorY = chassis.target_y - chassis.y_mm;
  distance = hypotf(errorX, errorY);
  chassis.remaining_mm = distance;

  if (++chassis.cycles > CHASSIS_RUN_CYCLES)
  {
    ChassisFault(CH_TIMEOUT);
    return;
  }

  bool positionReached = distance <= CHASSIS_TOL_MM;
  bool yawReached = fabsf(chassis.yaw_error_rad) <= CHASSIS_YAW_TOL_DEG * CHASSIS_DEG_TO_RAD;
  /* 停车期间只调整车轮航向，禁止重新起步。四轮对正且仍在目标范围内才确认完成。 */
  if (chassis.parking)
  {
    StopWheels();
    for (int i = 0; i < 4; i++)
    {
      if (fabsf(chassis.out[i].deg - actual[i].deg) > CHASSIS_ALIGN_DEG)
        wheelsAligned = false;
    }
    chassis.settled = still && wheelsAligned && positionReached && yawReached ? chassis.settled + 1U : 0U;
    if (chassis.settled >= CHASSIS_SETTLE_CYCLES)
    {
      chassis.parking = false;
      chassis.state = CH_DONE;
    }
    return;
  }

  /* 位置和车体航向达标后先停轮向，连续静止 150 ms 再调整车轮航向。 */
  if (positionReached && yawReached)
  {
    chassis.correcting_yaw = false;
    StopWheels();
    chassis.settled = still ? chassis.settled + 1U : 0U;
    if (chassis.settled >= CHASSIS_SETTLE_CYCLES)
    {
      /* 停车只要求平行于 X 轴，按当前实测角选最近的方向，锁定目标避免来回翻转。 */
      chassis.parking = true;
      chassis.settled = 0U;
      for (int i = 0; i < 4; i++)
      {
        float speed = 0.0f;
        chassis.out[i].deg = GetminorPos(actual[i].deg, steerZeroDeg[i], &speed);
      }
    }
    return;
  }

  /* 平移时看剩余距离是否缩小，原地纠偏时改看角度误差，防止误报停滞。 */
  if (MotionStalled(positionReached))
  {
    ChassisFault(CH_STALLED);
    return;
  }

  chassis.settled = 0U;
  cosYaw = cosf(chassis.yaw_rad);
  sinYaw = sinf(chassis.yaw_rad);

  /* 正解得到车体速度，先转到与位置误差相同的起步坐标系。 */
  float actualVx = cosYaw * chassis.vx_mm_s - sinYaw * chassis.vy_mm_s;
  float actualVy = sinYaw * chassis.vx_mm_s + cosYaw * chassis.vy_mm_s;
  /* 先保存本周期计算前的积分，限速或车轮航向未对正时可撤销新增的积分。 */
  float lastIx = pidX.integral;
  float lastIy = pidY.integral;
  /* 到达位置后只纠正车体航向，避免零距离投影和位置环积分累积。 */
  float vx = 0.0f;
  float vy = 0.0f;
  if (!positionReached)
  {
    vx = PositionPID(&pidX, errorX, actualVx);
    vy = PositionPID(&pidY, errorY, actualVy);
#if CHASSIS_PID_MODE == FUZZY_PID
    Mapdirvel(errorX, errorY, &vx, &vy);
#endif
  }

  /* 合速度统一限幅，保留方向，再转回车体坐标系进行逆解。 */
  float speed = hypotf(vx, vy);
  if (speed > CHASSIS_MAX_MM_S)
  {
    float scale = CHASSIS_MAX_MM_S / speed;
    vx *= scale;
    vy *= scale;
  }
  /* 逆解使用随车转动的坐标轴，因此将起步坐标系的速度反向旋转当前车体航向角。 */
  float bodyVx = vx * cosYaw + vy * sinYaw;
  float bodyVy = vy * cosYaw - vx * sinYaw;
  float lastYawI = chassis.yaw_i_rad_s;
  /* 位置环给出平移速度，车体航向环给出纠偏角速度，合起来计算四轮目标。 */
  chassis.yaw_cmd_rad_s = YawPID();
  if (!ChassisInverse(bodyVx, bodyVy, chassis.yaw_cmd_rad_s, actual, goal))
  {
    ChassisFault(CH_CONFIG);
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    if (fabsf(goal[i].deg - actual[i].deg) > CHASSIS_ALIGN_DEG)
    {
      wheelsAligned = false;
    }
  }

  if (!wheelsAligned && !yawReached)
  {
    chassis.yaw_i_rad_s = lastYawI;
  }

  /* 限速或等待调整车轮航向时禁止积分继续增大，允许反向消除已有积分。 */
  if (!wheelsAligned || speed > CHASSIS_MAX_MM_S)
  {
    if (fabsf(pidX.integral) > fabsf(lastIx)) pidX.integral = lastIx;
    if (fabsf(pidY.integral) > fabsf(lastIy)) pidY.integral = lastIy;
  }

  /* 四轮航向均到位后才允许行走，避免舵轮拖地。 */
  for (int i = 0; i < 4; i++)
  {
    /* 每个周期最多改变加速度上限乘以周期这么多转速，避免轮向突然加速或反转。 */
    float maxStep = CHASSIS_ACCEL_RPS2 * CHASSIS_DT;
    float speedDifference = goal[i].rps - chassis.out[i].rps;

    chassis.out[i].deg = goal[i].deg;
    if (!wheelsAligned)
    {
      chassis.out[i].rps = 0.0f;
    }
    else
    {
      chassis.out[i].rps += fmaxf(-maxStep, fminf(maxStep, speedDifference));
    }
  }
}

/**
 * @brief 执行一次准备、里程计和目标点跟随控制。
 * @param actual 四个舵轮实际角度和轮向转速。
 * @param fresh 四个反馈是否全部有效且未过期。
 * @param permitted 安全保护和运行模式是否许可控制。
 * @param start 上层启动信号或独立调试模式许可。
 */
void ChassisStep(const ChWheel actual[4], bool fresh, bool permitted, bool start)
{
  /* go 是一次性请求，本周期读完即清零。运行中写入的新请求不会排队。 */
  bool newGoal = chassis_cmd.go == 1U;
  bool wheelsStill = true;

  chassis_cmd.go = 0U;

  /* 撤销使能优先停车并回到关闭状态，下次使能时重新准备。 */
  if (chassis_cmd.enable != 1U)
  {
    StopWheels();
    chassis.parking = false;
    chassis.state = CH_OFF;
    return;
  }

  /* 故障锁定期间不自动恢复，必须先撤销使能。 */
  if (chassis.state == CH_FAULT)
  {
    return;
  }

  /* 准备时允许等待启动信号，运行中失去启动信号或控制许可则立即停车。 */
  if (!permitted || (chassis.state == CH_RUN && !start))
  {
    ChassisFault(CH_INTERLOCK);
    return;
  }

  if (chassis.state == CH_OFF)
  {
    /* 首次使能时清空旧状态，下一周期开始检查反馈和静止时间。 */
    chassis = (ChMotion){.state = CH_PREPARE};
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    /* 只要一轮反馈异常，就不能用这组数据计算整车位置。 */
    if (!isfinite(actual[i].deg) || !isfinite(actual[i].rps) ||
        fabsf(actual[i].deg) > 60000.0f || fabsf(actual[i].rps) > 20.0f)
    {
      fresh = false;
    }
    if (fabsf(actual[i].rps) > CHASSIS_STOP_RPS)
    {
      wheelsStill = false;
    }
  }

  /* 准备阶段允许等待反馈，四轮数据连续有效且静止 150 ms 后进入就绪。 */
  if (chassis.state == CH_PREPARE)
  {
    if (++chassis.cycles > CHASSIS_PREPARE_CYCLES)
    {
      ChassisFault(CH_FEEDBACK);
      return;
    }

    chassis.settled = fresh && wheelsStill ? chassis.settled + 1U : 0U;
    if (chassis.settled >= CHASSIS_SETTLE_CYCLES)
    {
      chassis.state = CH_READY;
    }
    return;
  }

  /* 通过准备阶段后，任何一轮反馈失效都必须停车。 */
  if (!fresh)
  {
    ChassisFault(CH_FEEDBACK);
    return;
  }

  /* 运行中始终跟随已锁定的目标。就绪或到达后，才允许静止接收下一段位移。 */
  if (chassis.state == CH_RUN)
  {
    TracePoint(actual, wheelsStill);
  }
  else if (newGoal && start && wheelsStill)
  {
    float targetX = chassis_cmd.x_mm;
    float targetY = chassis_cmd.y_mm;

    if (!isfinite(targetX) || !isfinite(targetY) ||
        hypotf(targetX, targetY) > CHASSIS_MAX_TRAVEL_MM)
    {
      ChassisFault(CH_TARGET);
      return;
    }

    /* 每段目标相对本次起点给出，重置里程计、车体航向和 PID，车轮航向目标从实测角度开始。 */
    chassis = (ChMotion){.state = CH_RUN, .target_x = targetX, .target_y = targetY, .best_mm = hypotf(targetX, targetY)};
    ResetPositionPID();
    for (int i = 0; i < 4; i++)
    {
      chassis.out[i].deg = actual[i].deg;
    }
    TracePoint(actual, wheelsStill);
  }
}
