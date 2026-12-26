/* 文件说明：定义四舵轮底盘的机械参数、运行状态和控制接口。 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

/* 横向和纵向半轮距可由编译选项覆盖，数值单位均为 mm。 */
#ifndef CHASSIS_HALF_X_MM
#define CHASSIS_HALF_X_MM (345.0f) /* 车体中心到左、右轮心的横向半距，单位 mm。 */
#endif
#ifndef CHASSIS_HALF_Y_MM
#define CHASSIS_HALF_Y_MM (382.0f) /* 车体中心到前、后轮心的纵向半距，单位 mm。 */
#endif

#define CHASSIS_DIAMETER_MM       (52.0f)  //轮径
/* 控制周期：底盘控制任务的目标周期，单位 s。 */
#define CHASSIS_DT                (0.005f)
/* 轮速上限：行走轮输出端转速限制，单位 r/s。 */
#define CHASSIS_MAX_RPS           (1.0f)
/* 轮速变化率：行走轮输出端加减速限制，单位 r/s^2。 */
#define CHASSIS_ACCEL_RPS2        (2.0f)
/* 车体速度上限：目标跟随控制的平移速度限制，单位 mm/s。 */
#define CHASSIS_MAX_MM_S          (120.0f)
/* 位置比例系数：位置误差到平移速度的比例增益，单位 1/s。 */
#define CHASSIS_KP                (1.5f)
/* 到达误差：估算位置与目标位置允许的距离，单位 mm。 */
#define CHASSIS_TOL_MM            (5.0f)
/* 目标距离上限：限制单次调试运动的最大距离，单位 mm。 */
#define CHASSIS_MAX_TRAVEL_MM     (1500.0f)
/* 反馈有效期：舵角和轮速反馈允许的最大年龄，单位 ms。 */
#define CHASSIS_FEEDBACK_MS       (40U)

/* 底盘运行状态。 */
typedef enum
{
  CH_OFF,     /* 控制关闭。 */
  CH_PREPARE, /* 请求零速反馈并确认四轮静止。 */
  CH_READY,   /* 四轮反馈有效，等待接受运动目标。 */
  CH_RUN,     /* 正在执行相对目标运动。 */
  CH_DONE,    /* 里程计估算已到达目标。 */
  CH_FAULT    /* 发生联锁或运动故障。 */
} ChState;

/* 底盘故障原因。 */
typedef enum
{
  CH_OK,        /* 无故障。 */
  CH_INTERLOCK, /* 安全保护或启动条件不满足。 */
  CH_FEEDBACK,  /* 反馈缺失、过期或数值超出有效范围。 */
  CH_TARGET,    /* 目标位置无效或超过允许距离。 */
  CH_TIMEOUT,   /* 单次运动超过允许时间。 */
  CH_QUEUE,     /* CAN 发送队列无法接收舵轮指令。 */
  CH_TIMING,    /* 运动控制周期超出允许时限。 */
  CH_CONFIG,    /* 机械几何参数配置无效。 */
  CH_STALLED    /* 位置估算长期没有接近目标。 */
} ChFault;

/* 调试命令：由调试器或上层控制逻辑写入。 */
typedef struct
{
  uint32_t enable; /* 控制许可，0 为停止，1 为进入准备流程。 */
  float x_mm;      /* 本次相对目标的车体 X 位移，单位 mm。 */
  float y_mm;      /* 本次相对目标的车体 Y 位移，单位 mm。 */
  uint32_t go;     /* 写 1 接受一次目标，读取后自动清零。 */
} ChCommand;

/* 舵轮数据：舵角用 degree 表示，行走轮转速用 r/s 表示。 */
typedef struct
{
  float deg; /* 舵向实际值或目标值，单位 degree。 */
  float rps; /* 行走轮实际转速或目标转速，单位 r/s。 */
} ChWheel;

/* 底盘运行数据：保存里程计、目标、轮目标和故障诊断计数。 */
typedef struct
{
  ChState state;        /* 当前底盘运行状态。 */
  ChFault fault;        /* 最近一次故障原因。 */
  float x_mm;           /* 起始坐标系下估算的 X 位置，单位 mm。 */
  float y_mm;           /* 起始坐标系下估算的 Y 位置，单位 mm。 */
  float yaw_rad;        /* 起始坐标系下估算的航向变化，单位 rad。 */
  float vx_mm_s;        /* 估算的车体 X 速度，单位 mm/s。 */
  float vy_mm_s;        /* 估算的车体 Y 速度，单位 mm/s。 */
  float wz_rad_s;       /* 估算的车体角速度，单位 rad/s。 */
  float target_x;       /* 本次相对目标 X 位置，单位 mm。 */
  float target_y;       /* 本次相对目标 Y 位置，单位 mm。 */
  float remaining_mm;   /* 估算位置到目标的距离，单位 mm。 */
  ChWheel out[4];       /* WHEEL1 至 WHEEL4 的角度和轮速目标。 */
  uint32_t cycles;      /* 当前阶段累计控制周期数。 */
  uint32_t settled;     /* 连续满足静止或到达条件的周期数。 */
  uint32_t no_progress; /* 位置未有效接近目标的连续周期数。 */
  float best_mm;        /* 本次运动中最小的目标剩余距离，单位 mm。 */
} ChMotion;

/* 全局底盘状态变量声明。 */
/* 调试命令：供调试器或上层控制逻辑写入。 */
extern volatile ChCommand chassis_cmd;
/* 运行数据：供调试器读取位置、状态、轮目标和故障原因。 */
extern ChMotion chassis;

/* 底盘运动学及周期控制函数声明。 */
/**
 * @brief 根据车体速度计算四舵轮目标角度和轮速。
 * @param vx 车体 X 方向速度，单位 mm/s。
 * @param vy 车体 Y 方向速度，单位 mm/s。
 * @param wz 车体角速度，单位 rad/s。
 * @param actual 四个舵轮当前角度和行走轮转速。
 * @param goal 输出四个舵轮目标角度和行走轮转速。
 * @return 参数和机械几何配置有效时返回 true，否则返回 false。
 * @note 旋转解算需要填写有效的 X、Y 半轮距。
 */
bool ChassisInverse(float vx, float vy, float wz,
                    const ChWheel actual[4], ChWheel goal[4]);

/**
 * @brief 根据舵轮反馈估算车体平移速度和角速度。
 * @param actual 四个舵轮实际角度和行走轮转速。
 * @param vx 输出车体 X 方向速度，单位 mm/s。
 * @param vy 输出车体 Y 方向速度，单位 mm/s。
 * @param wz 输出车体角速度，单位 rad/s。
 * @note 未填写半轮距时，角速度输出为零。
 */
void ChassisForward(const ChWheel actual[4], float *vx, float *vy, float *wz);

/**
 * @brief 记录底盘故障并清除行走轮目标速度。
 * @param reason 需要记录的故障原因。
 */
void ChassisFault(ChFault reason);

/**
 * @brief 执行一次准备、里程计和目标点跟随控制。
 * @param actual 四个舵轮实际角度和行走轮转速。
 * @param fresh 四个反馈是否全部有效且未过期。
 * @param permitted 安全保护和运行模式是否许可控制。
 * @param start 上层启动信号或独立调试模式许可。
 * @note 按 CHASSIS_DT 周期调用，每次调用推进一个周期。
 */
void ChassisStep(const ChWheel actual[4], bool fresh,
                 bool permitted, bool start);

#endif /* CHASSIS_H */
