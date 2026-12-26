/* 文件说明：实现四舵轮运动学、轮速里程计和相对目标点跟随。 */
#include "chassis.h"

#include <math.h>

#define CHASSIS_PI_F                 (3.14159265358979323846f)

#define CHASSIS_DEG_TO_RAD           (CHASSIS_PI_F / 180.0f)  //角度-弧度

#define CHASSIS_WHEEL_CIRC_MM        (CHASSIS_PI_F * CHASSIS_DIAMETER_MM)  //轮周长

#define CHASSIS_STOP_RPS             (0.04f)  //轮向静止速度门限，单位 r/s

#define CHASSIS_SETTLE_CYCLES        (30U)   //到达后静止判定所需连续周期数

#define CHASSIS_PREPARE_CYCLES       (600U)   //等待四个有效静止反馈的最大周期数

#define CHASSIS_RUN_CYCLES           (4000U)  // 单次目标运动的最大控制周期数

#define CHASSIS_NO_PROGRESS_CYCLES   (400U)  //连续无进展判定周期数

#define CHASSIS_PROGRESS_MM          (2.0f)  //最小有效的目标距离改善量

/* 四轮舵角零点补偿依次对应 WHEEL1 至 WHEEL4，单位 degree。当前值来自旧 PC 工程，必须按实车重新核对。 */
static const float steerZeroDeg[4] = {-30.0f, 30.0f, -30.0f, 30.0f};

/* 各轮轮心相对车体中心的位置符号，轮序为左后、右后、右前、左前。 */
static const float wheelPositionSignX[4] = {-1.0f, 1.0f, 1.0f, -1.0f};
static const float wheelPositionSignY[4] = {-1.0f, -1.0f, 1.0f, 1.0f};

/* 全局调试命令，由调试器或上层控制逻辑写入。 */
volatile ChCommand chassis_cmd;
/* 全局底盘状态，由底盘算法周期更新。 */
ChMotion chassis;

/**
 * @brief 检查当前半轮距是否可用于车体旋转解算。
 * @return 两个半轮距均为正数时返回 true。
 */
static bool GeometryValid(void)
{
  return CHASSIS_HALF_X_MM > 0.0f && CHASSIS_HALF_Y_MM > 0.0f;
}

/**
 * @brief 将舵角差限制到最短转向角范围。
 * @param angleDeg 输入角度差，单位 degree。
 * @return 范围为 (-180, 180] degree 的角度差。
 */
static float WrapAngle(float angleDeg)
{
  angleDeg = fmodf(angleDeg, 360.0f);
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
 * @brief 根据车体速度计算四舵轮目标角度和轮速。
 * @param vx 车体 X 方向速度，单位 mm/s。
 * @param vy 车体 Y 方向速度，单位 mm/s。
 * @param wz 车体角速度，单位 rad/s。
 * @param actual 四个舵轮当前角度和行走轮转速。
 * @param goal 输出四个舵轮目标角度和行走轮转速。
 * @return 输入和所需机械参数有效时返回 true。
 */
bool ChassisInverse(float vx, float vy, float wz, const ChWheel actual[4], ChWheel goal[4])
{
  float peakRps = CHASSIS_MAX_RPS;

  if (actual == NULL || goal == NULL || !isfinite(vx) || !isfinite(vy) || !isfinite(wz))
  {
    return false;
  }

  if (wz != 0.0f && !GeometryValid())
  {
    return false;
  }

  for (int i = 0; i < 4; i++)
  {
    float wheelVx = vx - wz * wheelPositionSignY[i] * CHASSIS_HALF_Y_MM;
    float wheelVy = vy + wz * wheelPositionSignX[i] * CHASSIS_HALF_X_MM;
    float wheelSpeed = hypotf(wheelVx, wheelVy) / CHASSIS_WHEEL_CIRC_MM;
    float angleDifference;

    if (!isfinite(wheelSpeed) || !isfinite(actual[i].deg))
    {
      return false;
    }

    goal[i].deg = actual[i].deg;
    goal[i].rps = 0.0f;

    if (wheelSpeed < 0.0005f)
    {
      continue;
    }

    angleDifference = WrapAngle(atan2f(wheelVy, wheelVx) / CHASSIS_DEG_TO_RAD + steerZeroDeg[i] - actual[i].deg);

    /* 转向超过90度时反转轮速，选择劣弧对应的行走方向。 */
    if (fabsf(angleDifference) > 90.0f)
    {
      angleDifference -= copysignf(180.0f, angleDifference);
      wheelSpeed = -wheelSpeed;
    }

    goal[i].deg = actual[i].deg + angleDifference;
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
 * @brief 根据舵轮反馈估算车体平移速度和角速度。
 * @param actual 四个舵轮实际角度和行走轮转速。
 * @param vx 输出车体 X 方向速度，单位 mm/s。
 * @param vy 输出车体 Y 方向速度，单位 mm/s。
 * @param wz 输出车体角速度，单位 rad/s。
 */
void ChassisForward(const ChWheel actual[4], float *vx, float *vy, float *wz)
{
  float sumVx = 0.0f;
  float sumVy = 0.0f;
  float sumMoment = 0.0f;
  float radiusSquared;

  if (actual == NULL || vx == NULL || vy == NULL || wz == NULL)
  {
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    float wheelAngle = (actual[i].deg - steerZeroDeg[i]) * CHASSIS_DEG_TO_RAD;
    float wheelVx = actual[i].rps * CHASSIS_WHEEL_CIRC_MM * cosf(wheelAngle);
    float wheelVy = actual[i].rps * CHASSIS_WHEEL_CIRC_MM * sinf(wheelAngle);

    sumVx += wheelVx;
    sumVy += wheelVy;
    sumMoment += wheelPositionSignX[i] * CHASSIS_HALF_X_MM * wheelVy - wheelPositionSignY[i] * CHASSIS_HALF_Y_MM * wheelVx;
  }

  radiusSquared = CHASSIS_HALF_X_MM * CHASSIS_HALF_X_MM + CHASSIS_HALF_Y_MM * CHASSIS_HALF_Y_MM;
  *vx = sumVx * 0.25f;
  *vy = sumVy * 0.25f;
  *wz = GeometryValid() ? sumMoment / (4.0f * radiusSquared) : 0.0f;
}

/**
 * @brief 清除四个行走轮目标速度。
 */
static void StopWheels(void)
{
  for (int i = 0; i < 4; i++)
  {
    chassis.out[i].rps = 0.0f;
  }
}

/**
 * @brief 记录底盘故障并清除行走轮目标速度。
 * @param reason 需要记录的故障原因。
 */
void ChassisFault(ChFault reason)
{
  if (chassis.state != CH_FAULT)
  {
    chassis.fault = reason;
  }
  chassis.state = CH_FAULT;
  StopWheels();
}

/**
 * @brief 更新里程计并根据目标位置生成下一周期轮目标。
 * @param actual 四轮实际反馈。
 * @param still 四个行走轮是否均低于静止速度门限。
 */
static void TrackTarget(const ChWheel actual[4], bool still)
{
  float deltaYaw;
  float midYaw;
  float errorX;
  float errorY;
  float distance;
  float gain;
  float cosYaw;
  float sinYaw;
  ChWheel goal[4];
  bool wheelsAligned = true;

  ChassisForward(actual, &chassis.vx_mm_s, &chassis.vy_mm_s, &chassis.wz_rad_s);

  deltaYaw = chassis.wz_rad_s * CHASSIS_DT;
  midYaw = chassis.yaw_rad + deltaYaw * 0.5f;
  chassis.x_mm += CHASSIS_DT * (cosf(midYaw) * chassis.vx_mm_s - sinf(midYaw) * chassis.vy_mm_s);
  chassis.y_mm += CHASSIS_DT * (sinf(midYaw) * chassis.vx_mm_s + cosf(midYaw) * chassis.vy_mm_s);
  chassis.yaw_rad += deltaYaw;

  errorX = chassis.target_x - chassis.x_mm;
  errorY = chassis.target_y - chassis.y_mm;
  distance = hypotf(errorX, errorY);
  chassis.remaining_mm = distance;

  if (++chassis.cycles > CHASSIS_RUN_CYCLES)
  {
    ChassisFault(CH_TIMEOUT);
    return;
  }

  if (distance <= CHASSIS_TOL_MM)
  {
    StopWheels();
    chassis.settled = still ? chassis.settled + 1U : 0U;
    if (chassis.settled >= CHASSIS_SETTLE_CYCLES)
    {
      chassis.state = CH_DONE;
    }
    return;
  }

  if (chassis.best_mm - distance >= CHASSIS_PROGRESS_MM)
  {
    chassis.best_mm = distance;
    chassis.no_progress = 0U;
  }
  else
  {
    if (++chassis.no_progress >= CHASSIS_NO_PROGRESS_CYCLES)
    {
      ChassisFault(CH_STALLED);
      return;
    }
  }

  chassis.settled = 0U;
  gain = fminf(CHASSIS_KP, CHASSIS_MAX_MM_S / distance);
  cosYaw = cosf(chassis.yaw_rad);
  sinYaw = sinf(chassis.yaw_rad);

  if (!ChassisInverse(gain * (errorX * cosYaw + errorY * sinYaw), gain * (errorY * cosYaw - errorX * sinYaw), 0.0f, actual, goal))
  {
    ChassisFault(CH_CONFIG);
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    if (fabsf(goal[i].deg - actual[i].deg) > 5.0f)
    {
      wheelsAligned = false;
    }
  }

  /* 四个舵向均到位后才允许行走，避免舵轮拖地。 */
  for (int i = 0; i < 4; i++)
  {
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
 * @param actual 四个舵轮实际角度和行走轮转速。
 * @param fresh 四个反馈是否全部有效且未过期。
 * @param permitted 安全保护和运行模式是否许可控制。
 * @param start 上层启动信号或独立调试模式许可。
 */
void ChassisStep(const ChWheel actual[4], bool fresh, bool permitted, bool start)
{
  bool newGoal = chassis_cmd.go == 1U;
  bool wheelsStill = true;

  chassis_cmd.go = 0U;

  if (chassis_cmd.enable != 1U)
  {
    StopWheels();
    chassis.state = CH_OFF;
    return;
  }

  if (chassis.state == CH_FAULT)
  {
    return;
  }

  if (!permitted || (chassis.state == CH_RUN && !start))
  {
    ChassisFault(CH_INTERLOCK);
    return;
  }

  if (chassis.state == CH_OFF)
  {
    chassis = (ChMotion){.state = CH_PREPARE};
    if ((CHASSIS_HALF_X_MM != 0.0f || CHASSIS_HALF_Y_MM != 0.0f) && !GeometryValid())
    {
      ChassisFault(CH_CONFIG);
    }
    return;
  }

  for (int i = 0; i < 4; i++)
  {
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

  if (!fresh)
  {
    ChassisFault(CH_FEEDBACK);
    return;
  }

  if (chassis.state == CH_RUN)
  {
    TrackTarget(actual, wheelsStill);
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

    chassis = (ChMotion){.state = CH_RUN, .target_x = targetX, .target_y = targetY, .best_mm = hypotf(targetX, targetY)};
    for (int i = 0; i < 4; i++)
    {
      chassis.out[i].deg = actual[i].deg;
    }
    TrackTarget(actual, wheelsStill);
  }
}
