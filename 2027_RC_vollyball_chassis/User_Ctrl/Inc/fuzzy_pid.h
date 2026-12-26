/* 文件说明：定义模糊规则自适应 PID 参数和控制接口。 */
#ifndef FUZZY_PID_H
#define FUZZY_PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 模糊集合编号：描述误差及误差变化量所属的语言区间。 */
typedef enum
{
  FUZZY_NB = 0, /* 负大。 */
  FUZZY_NM,     /* 负中。 */
  FUZZY_NE,     /* 负偏大。 */
  FUZZY_NS,     /* 负小。 */
  FUZZY_ZO,     /* 零附近。 */
  FUZZY_PL,     /* 正小。 */
  FUZZY_PF,     /* 正偏小。 */
  FUZZY_PS,     /* 正中。 */
  FUZZY_PM,     /* 正大。 */
  FUZZY_PG,     /* 正很大。 */
  FUZZY_PB,     /* 正极大。 */
  FUZZY_ANY     /* 不限制该输入集合。 */
} FuzzySet_t;

/* 模糊规则：根据两个输入集合修正 PID 增益。 */
typedef struct
{
  FuzzySet_t error_set;        /* 误差对应的模糊集合。 */
  FuzzySet_t error_change_set; /* 误差变化量对应的模糊集合。 */
  float delta_kp;              /* 比例增益修正量。 */
  float delta_ki;              /* 积分增益修正量。 */
  float delta_kd;              /* 微分增益修正量。 */
} FuzzyRule_t;

/* 模糊 PID 实例：保存基准增益、实时增益、积分状态和规则表。 */
typedef struct
{
  float kp_base;          /* 初始化时设定的比例增益。 */
  float ki_base;          /* 初始化时设定的积分增益。 */
  float kd_base;          /* 初始化时设定的微分增益。 */
  float kp;               /* 当前自适应比例增益。 */
  float ki;               /* 当前自适应积分增益。 */
  float kd;               /* 当前自适应微分增益。 */
  float integral;         /* 当前误差积分累计值。 */
  float integral_limit;   /* 积分项输出绝对值上限。 */
  float output_limit;     /* 控制输出绝对值上限。 */
  float speed_limit;      /* 误差变化量绝对值上限。 */
  float prev_error;       /* 上一个周期的误差。 */
  float init_error;       /* 初始化或复位时的误差基准。 */
  float boost;            /* 初始误差补偿系数。 */
  float boost_factor;     /* 当前初始误差补偿量。 */
  uint8_t boost_clear;    /* 是否已越过误差零点并取消初始补偿。 */
  uint8_t rule_count;     /* 规则表中当前有效规则数量。 */
  FuzzyRule_t rules[80];  /* 模糊规则表，最多保存 80 条规则。 */
} FuzzyPID_t;

/* 模糊 PID 函数声明。 */
/**
 * @brief 初始化 PID 实例、参数限制和模糊规则表。
 * @param pid PID 实例指针。
 * @param kp 初始比例增益。
 * @param ki 初始积分增益。
 * @param kd 初始微分增益。
 * @param start_error 初始误差值。
 * @param boost 初始误差补偿系数。
 */
void FuzzyPID_Init(FuzzyPID_t *pid, float kp, float ki, float kd,
                   float start_error, float boost);

/**
 * @brief 清除积分状态并恢复基准 PID 增益。
 * @param pid PID 实例指针。
 * @param start_error 复位时的误差值。
 * @param boost 复位后的初始误差补偿系数。
 */
void FuzzyPID_Reset(FuzzyPID_t *pid, float start_error, float boost);

/**
 * @brief 根据误差及误差变化量计算模糊 PID 输出。
 * @param pid PID 实例指针。
 * @param error 当前控制误差。
 * @param error_change 当前误差变化量。
 * @return 经过输出限幅的控制量。
 */
float FuzzyPID_Compute(FuzzyPID_t *pid, float error, float error_change);

/**
 * @brief 读取当前比例增益。
 * @param pid PID 实例指针。
 * @return 当前比例增益，空指针时返回零。
 */
float FuzzyPID_GetKp(const FuzzyPID_t *pid);

/**
 * @brief 读取当前积分增益。
 * @param pid PID 实例指针。
 * @return 当前积分增益，空指针时返回零。
 */
float FuzzyPID_GetKi(const FuzzyPID_t *pid);

/**
 * @brief 读取当前微分增益。
 * @param pid PID 实例指针。
 * @return 当前微分增益，空指针时返回零。
 */
float FuzzyPID_GetKd(const FuzzyPID_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* FUZZY_PID_H */
