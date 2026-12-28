/* 文件说明：实现三角隶属度、模糊规则和自适应 PID 运算。 */
#include "fuzzy_pid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 原模糊 PID 算法的固定控制周期，单位 s。 */
#define FUZZY_PID_DT (0.005f)

/* 误差集合规则表，保持移植前的规则内容及数值。 */
#define FUZZY_RULE(error, change, kp, ki, kd) \
  do \
  { \
    pid->rules[pid->rule_count++] = \
        (FuzzyRule_t){FUZZY_##error, FUZZY_##change, kp, ki, kd}; \
  } while (0)

/* 原规则表由编译时宏调用构成，以下规则数据由原文件保留。 */


/**
 * @brief 将浮点数限制在指定上下界内。
 * @param value 待限制的数值。
 * @param lower 下界。
 * @param upper 上界。
 * @return 限制后的数值。
 */
static float ClampFloat(float value, float lower, float upper)
{
  if (value < lower)
  {
    return lower;
  }
  if (value > upper)
  {
    return upper;
  }
  return value;
}

/**
 * @brief 计算三角形模糊集合的隶属度。
 * @param value 当前输入值。
 * @param left 三角形左端点。
 * @param peak 三角形峰值点。
 * @param right 三角形右端点。
 * @return 范围为0至1的隶属度。
 */
static float triangular_mf(float value, float left, float peak, float right)
{
  if (value <= left || value >= right)
  {
    return 0.0f;
  }
  if (value == peak)
  {
    return 1.0f;
  }
  if (value < peak)
  {
    return (value - left) / (peak - left);
  }
  return (right - value) / (right - peak);
}

/**
 * @brief 计算当前位置误差对模糊集合的隶属度。
 * @param error 当前误差。
 * @param initialError 初始化时的误差基准。
 * @param set 需要计算的模糊集合。
 * @return 当前误差属于指定集合的程度，范围为0至1。
 */
static float get_error_membership(float error, float initialError, FuzzySet_t set)
{
  float normalizedError;

  if (set == FUZZY_ANY)
  {
    return 1.0f;
  }
  if (fabsf(initialError) < 1.0e-6f)
  {
    initialError = error >= 0.0f ? 500.0f : -500.0f;
  }
  normalizedError = error / initialError;

  switch (set)
  {
    case FUZZY_NB:
      return triangular_mf(normalizedError, -0.8f, -0.6f, -0.4f);
    case FUZZY_NM:
      return triangular_mf(normalizedError, -0.5f, -0.3f, -0.25f);
    case FUZZY_NE:
      return triangular_mf(normalizedError, -0.3f, -0.22f, -0.16f);
    case FUZZY_NS:
      return triangular_mf(normalizedError, -0.2f, -0.05f, -0.049f);
    case FUZZY_ZO:
      return triangular_mf(normalizedError, -0.05f, 0.0f, 0.05f);
    case FUZZY_PL:
      return triangular_mf(normalizedError, 0.06f, 0.1f, 0.13f);
    case FUZZY_PF:
      return triangular_mf(normalizedError, 0.0f, 0.04f, 0.08f);
    case FUZZY_PS:
      return triangular_mf(normalizedError, 0.1f, 0.17f, 0.24f);
    case FUZZY_PM:
      return triangular_mf(normalizedError, 0.2f, 0.45f, 0.53f);
    case FUZZY_PG:
      return triangular_mf(normalizedError, 0.5f, 0.6f, 0.8f);
    case FUZZY_PB:
      return triangular_mf(normalizedError, 0.7f, 1.0f, 1.1f);
    default:
      return 0.0f;
  }
}

/**
 * @brief 计算误差变化量对模糊集合的隶属度。
 * @param errorChange 当前误差变化量。
 * @param initialError 初始化时的误差基准，用于确定变化量符号。
 * @param set 需要计算的模糊集合。
 * @return 当前误差变化量属于指定集合的程度，范围为0至1。
 */
static float get_error_change_membership(float errorChange, float initialError, FuzzySet_t set)
{
  float normalizedChange;

  if (set == FUZZY_ANY)
  {
    return 1.0f;
  }
  normalizedChange = errorChange / 3000.0f * (initialError >= 0.0f ? 1.0f : -1.0f);

  switch (set)
  {
    case FUZZY_PB:
      return triangular_mf(normalizedChange, -1.0f, -0.72f, -0.7f);
    case FUZZY_PG:
      return triangular_mf(normalizedChange, -0.7f, -0.67f, -0.6f);
    case FUZZY_PM:
      return triangular_mf(normalizedChange, -0.6f, -0.5f, -0.45f);
    case FUZZY_PS:
      return triangular_mf(normalizedChange, -0.4f, -0.3f, -0.25f);
    case FUZZY_PF:
      return triangular_mf(normalizedChange, -0.3f, -0.2f, -0.1f);
    case FUZZY_ZO:
      return triangular_mf(normalizedChange, -0.1f, 0.0f, 0.1f);
    case FUZZY_NS:
      return triangular_mf(normalizedChange, 0.1f, 0.15f, 0.2f);
    case FUZZY_NE:
      return triangular_mf(normalizedChange, 0.2f, 0.4f, 0.6f);
    case FUZZY_NM:
      return triangular_mf(normalizedChange, 0.5f, 0.8f, 1.0f);
    default:
      return 0.0f;
  }
}

/**
 * @brief 根据误差和误差变化量构建模糊 PID 规则表。
 * @param pid 需要写入规则表的 PID 实例。
 */
static void setup_fuzzy_rules(FuzzyPID_t *pid)
{
  pid->rule_count = 0U;
  FUZZY_RULE(NB,PB,-.00200f,0,.00015f);
  FUZZY_RULE(ANY,NE,.00050f,0,.00030f);
  FUZZY_RULE(ANY,NS,.00030f,.00005f,.00010f);

  FUZZY_RULE(PB,ZO,.00090f,0,-.00005f);
  FUZZY_RULE(PB,PF,.00070f,0,-.00002f);
  FUZZY_RULE(PB,PS,.00050f,0,0);
  FUZZY_RULE(PB,PM,0,0,0);
  FUZZY_RULE(PB,PG,-.00020f,0,.00001f);

  FUZZY_RULE(PG,ZO,.00070f,.00001f,-.00014f);
  FUZZY_RULE(PG,PF,.00045f,.00001f,-.00010f);
  FUZZY_RULE(PG,PS,.00020f,.00001f,0);
  FUZZY_RULE(PG,PM,-.00020f,.00001f,.00002f);
  FUZZY_RULE(PG,PG,-.00040f,.00001f,.00003f);

  FUZZY_RULE(PM,ZO,.00070f,.00002f,-.00020f);
  FUZZY_RULE(PM,PF,.00050f,.00002f,-.00011f);
  FUZZY_RULE(PM,PS,.00020f,.00002f,.00001f);
  FUZZY_RULE(PM,PM,-.00025f,.00002f,.00003f);
  FUZZY_RULE(PM,PG,-.00040f,.00002f,.00006f);

  FUZZY_RULE(PS,ZO,.00055f,.00015f,-.00015f);
  FUZZY_RULE(PS,PF,.00035f,.00010f,-.00008f);
  FUZZY_RULE(PS,PS,.00020f,.00008f,.00001f);
  FUZZY_RULE(PS,PM,-.00020f,.00006f,.00003f);
  FUZZY_RULE(PS,PG,-.00070f,.00006f,.00006f);

  FUZZY_RULE(PL,ZO,.00038f,.00013f,-.00010f);
  FUZZY_RULE(PL,PF,.00010f,.00011f,-.00012f);
  FUZZY_RULE(PL,PS,0,.00009f,.00009f);
  FUZZY_RULE(PL,PM,-.00030f,.00004f,.00006f);
  FUZZY_RULE(PL,PG,-.00080f,.00003f,.00010f);

  FUZZY_RULE(PF,ZO,.00015f,.00010f,-.00015f);
  FUZZY_RULE(PF,PF,.00005f,.00009f,-.00010f);
  FUZZY_RULE(PF,PS,.00008f,.00008f,.00006f);
  FUZZY_RULE(PF,PM,-.00030f,.00007f,.00008f);
  FUZZY_RULE(PF,PG,-.00075f,.00006f,.00010f);

  FUZZY_RULE(ZO,PB,-.00888f,.00002f,.00025f);
  FUZZY_RULE(ZO,PG,-.00300f,.00002f,.00016f);
  FUZZY_RULE(ZO,PM,-.00095f,.00002f,.00008f);
  FUZZY_RULE(ZO,PS,-.00055f,.00004f,.00005f);
  FUZZY_RULE(ZO,PF,-.00025f,.00005f,.00002f);
  FUZZY_RULE(ZO,ZO,.00015f,.00004f,-.00010f);
  FUZZY_RULE(ZO,NS,.00025f,-.00006f,.00003f);

  FUZZY_RULE(NS,PB,.00080f,.00008f,.00050f);
  FUZZY_RULE(NS,PG,.00060f,.00007f,.00032f);
  FUZZY_RULE(NS,PM,.00040f,.00006f,.00016f);
  FUZZY_RULE(NS,PS,.00030f,.00004f,.00008f);
  FUZZY_RULE(NS,PF,.00010f,.00003f,.00010f);
  FUZZY_RULE(NS,ZO,.00010f,0,-.00005f);

  FUZZY_RULE(NM,PB,-.00444f,.00010f,.00040f);
  FUZZY_RULE(NM,PG,-.00300f,.00009f,.00030f);
  FUZZY_RULE(NM,PM,-.00200f,.00008f,.00020f);
  FUZZY_RULE(NM,PS,-.00100f,.00006f,.00010f);
  FUZZY_RULE(NM,PF,-.00050f,.00005f,.00005f);
  FUZZY_RULE(NM,ZO,.00020f,0,.00002f);

  FUZZY_RULE(NS,NS,.00050f,.00008f,0);
  FUZZY_RULE(NS,NE,.00040f,.00005f,0);
  FUZZY_RULE(NS,NM,.00015f,.00003f,.00002f);

  FUZZY_RULE(NE,NS,.00065f,.00004f,-.00001f);
  FUZZY_RULE(NE,NE,.00055f,.00003f,0);
  FUZZY_RULE(NE,NM,.00020f,0,.00002f);

  FUZZY_RULE(NM,NS,.00090f,.00005f,-.00002f);
  FUZZY_RULE(NM,NE,.00060f,.00003f,0);
  FUZZY_RULE(NM,NM,.00040f,.00001f,.00002f);
  
  FUZZY_RULE(NB,NS,.00100f,.00004f,-.00003f);
  FUZZY_RULE(NB,NE,.00070f,.00003f,-.00001f);
  FUZZY_RULE(NB,NM,.00050f,.00002f,.00001f);
  FUZZY_RULE(ANY,ANY,0,0,0);
}

#undef FUZZY_RULE

/**
 * @brief 初始化 PID 实例、限制参数和模糊规则表。
 * @param pid PID 实例指针。
 * @param kp 初始比例增益。
 * @param ki 初始积分增益。
 * @param kd 初始微分增益。
 * @param startError 初始误差值。
 * @param boost 初始误差补偿系数。
 */
void FuzzyPID_Init(FuzzyPID_t *pid, float kp, float ki, float kd, float startError, float boost)
{
  if (pid == NULL)
  {
    return;
  }

  memset(pid, 0, sizeof(*pid));
  pid->kp_base = kp;
  pid->kp = kp;
  pid->ki_base = ki;
  pid->ki = ki;
  pid->kd_base = kd;
  pid->kd = kd;
  pid->init_error = startError;
  pid->prev_error = startError;
  pid->boost = boost;
  pid->integral_limit = 1.0f;
  pid->output_limit = 16.0f;
  pid->speed_limit = 3000.0f;
  setup_fuzzy_rules(pid);
}

/**
 * @brief 清除积分状态并恢复基准 PID 增益。
 * @param pid PID 实例指针。
 * @param startError 复位时的误差值。
 * @param boost 复位后的初始误差补偿系数。
 */
void FuzzyPID_Reset(FuzzyPID_t *pid, float startError, float boost)
{
  if (pid == NULL)
  {
    return;
  }

  pid->kp = pid->kp_base;
  pid->ki = pid->ki_base;
  pid->kd = pid->kd_base;
  pid->integral = 0.0f;
  pid->prev_error = startError;
  pid->init_error = startError;
  pid->boost = boost;
  pid->boost_factor = 0.0f;
  pid->boost_clear = 0U;
}

/**
 * @brief 根据模糊规则和制动距离更新 PID 增益。
 * @param pid 待调整的 PID 实例。
 * @param error 当前控制误差。
 * @param errorChange 限幅后的误差变化量。
 */
static void fuzzy_adjust_pid(FuzzyPID_t *pid, float error, float errorChange)
{
  float sumKp = 0.0f;
  float sumKi = 0.0f;
  float sumKd = 0.0f;
  float totalWeight = 1.0e-7f;

  /* 采用取小规则激活度并加权合成各条模糊规则的增益修正量。 */
  for (uint8_t i = 0U; i < pid->rule_count; i++)
  {
    FuzzyRule_t *rule = &pid->rules[i];
    float errorWeight = get_error_membership(error, pid->init_error, rule->error_set);
    float changeWeight = get_error_change_membership(
        errorChange, pid->init_error, rule->error_change_set);
    float weight = fminf(errorWeight, changeWeight);

    if (weight > 0.0f)
    {
      sumKp += weight * rule->delta_kp;
      sumKi += weight * rule->delta_ki;
      sumKd += weight * rule->delta_kd;
      totalWeight += weight;
    }
  }

  {
    float deltaKp = sumKp / totalWeight;
    float deltaKi = sumKi / totalWeight;
    float deltaKd = sumKd / totalWeight;

    /* 按原算法依据制动距离微调比例增益。 */
    if (fabsf(error) <= 1000.0f)
    {
      float stopDistance = errorChange * errorChange / (2.0f * 5800.0f);

      if (stopDistance > fabsf(error))
      {
        deltaKp -= 0.00027f;
      }
      if (stopDistance < fabsf(error))
      {
        deltaKp += 0.00056f;
      }
      if (fabsf(error) <= 400.0f)
      {
        if (stopDistance > fabsf(error))
        {
          deltaKp -= 0.00066f;
        }
        if (stopDistance < fabsf(error))
        {
          deltaKp += 0.00036f;
        }
      }
    }

    if (deltaKp < -0.0003f)
    {
      deltaKp = -0.0003f;
    }
    pid->kp += deltaKp;
    pid->ki += deltaKi;
    pid->kd += deltaKd;
  }

  pid->kp = ClampFloat(pid->kp, 0.002f, fabsf(error) >= 300.0f ? 0.023f : 0.028f);
  pid->ki = ClampFloat(pid->ki, 0.0f, 0.00035f);
  pid->kd = ClampFloat(pid->kd, 0.0f, 0.0002f);
}

/**
 * @brief 根据当前误差及误差变化量计算模糊 PID 输出。
 * @param pid PID 实例指针。
 * @param error 当前控制误差。
 * @param errorChange 当前误差变化量。
 * @return 经限幅后的控制输出。
 */
float fuzzy_pid_compute(FuzzyPID_t *pid, float error, float errorChange)
{
  float improve;
  float output;

  if (pid == NULL)
  {
    return 0.0f;
  }
  if (fabsf(error) < 1.0e-6f)
  {
    error = 0.0001f;
  }

  errorChange = ClampFloat(errorChange, -pid->speed_limit, pid->speed_limit);
  pid->boost_factor = pid->init_error * pid->boost;
  improve = fabsf((pid->boost_factor + error) / error);

  fuzzy_adjust_pid(pid, error, errorChange);

  pid->integral += error * improve * FUZZY_PID_DT;
  if (error * pid->prev_error <= 0.0f)
  {
    pid->integral = 0.0f;
    pid->boost_clear = 1U;
  }
  if (pid->boost_clear != 0U)
  {
    improve = 1.0f;
  }

  if (pid->ki > 1.0e-9f)
  {
    float integralLimit = pid->integral_limit / pid->ki;
    pid->integral = ClampFloat(pid->integral, -integralLimit, integralLimit);
  }
  else
  {
    pid->integral = 0.0f;
  }

  output = pid->kp * error * improve + pid->ki * pid->integral + pid->kd * errorChange;
  pid->prev_error = error;
  return ClampFloat(output, -pid->output_limit, pid->output_limit);
}

/**
 * @brief 读取当前比例增益。
 * @param pid PID 实例指针。
 * @return 当前比例增益，空指针时返回零。
 */
float Getadjustkp(const FuzzyPID_t *pid)
{
  return pid != NULL ? pid->kp : 0.0f;
}

/**
 * @brief 读取当前积分增益。
 * @param pid PID 实例指针。
 * @return 当前积分增益，空指针时返回零。
 */
float Getadjustki(const FuzzyPID_t *pid)
{
  return pid != NULL ? pid->ki : 0.0f;
}

/**
 * @brief 读取当前微分增益。
 * @param pid PID 实例指针。
 * @return 当前微分增益，空指针时返回零。
 */
float Getadjustkd(const FuzzyPID_t *pid)
{
  return pid != NULL ? pid->kd : 0.0f;
}
