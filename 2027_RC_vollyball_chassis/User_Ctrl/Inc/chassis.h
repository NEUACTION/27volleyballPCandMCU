/* 文件说明：定义四舵轮底盘的机械参数、运行状态和控制接口。 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

/* 运行模式。独立调试只控制四个舵轮，整车模式保留原有上层任务。 */
#define ROBOT_MODE                1
#define CHASSIS_TEST              2
#ifndef RUN_MODE
#define RUN_MODE                  CHASSIS_TEST
#endif
#if RUN_MODE != ROBOT_MODE && RUN_MODE != CHASSIS_TEST
#error "Invalid RUN_MODE"
#endif

/* 独立调试通过 UART8 输出四轮心跳、期望和实际值。 */
#define UART8_JUSTFLOAT           1  // VOFA+ 波形
#define UART8_TEXT                2  // 串口助手文本
#ifndef CHASSIS_UART8_FORMAT
#define CHASSIS_UART8_FORMAT      UART8_JUSTFLOAT
#endif
#if CHASSIS_UART8_FORMAT != UART8_JUSTFLOAT && CHASSIS_UART8_FORMAT != UART8_TEXT
#error "Invalid CHASSIS_UART8_FORMAT"
#endif

/* 每次上电只执行一次相对位移。X 向右，Y 向前，均为 0 时禁止自动启动。 */
#define CHASSIS_TEST_X_MM         (0.0f)  // 横向位移（mm）
#define CHASSIS_TEST_Y_MM         (0.0f)  // 纵向位移（mm）
#define CHASSIS_COUNTDOWN_S       (3U)    // 回零确认后每秒响一次
#define CHASSIS_BEEP_MS           (150U)  // 每次蜂鸣时长（ms）
#define CHASSIS_HOME_TOL_DEG      (5.0f)  // 复位时允许的车轮航向误差（度）

#define CHASSIS_HALF_X_MM (345.0f) /* 车体中心到左、右轮心的横向半距，单位 mm。 */
#define CHASSIS_HALF_Y_MM (382.0f) /* 车体中心到前、后轮心的纵向半距，单位 mm。 */

#define CHASSIS_DIAMETER_MM       (52.0f)  //轮径

#define CHASSIS_DT                (0.005f)  //控制周期（s）

#define CHASSIS_MAX_RPS           (1.0f)    // 单轮转速上限，初始调试值（r/s）

#define CHASSIS_ACCEL_RPS2        (2.0f)    // 单轮转速变化上限，初始调试值（r/s²）

#define CHASSIS_MAX_MM_S          (120.0f)  // 车体平移速度上限，初始调试值（mm/s）

#define NORMAL_PID   1 /* 普通位置 PID。 */
#define FUZZY_PID    2 /* 模糊位置 PID。 */

/* 选择平移控制方式，切换后重新编译并烧录。车体航向环始终使用普通 PID。 */
#ifndef CHASSIS_PID_MODE
#define CHASSIS_PID_MODE NORMAL_PID
#endif
#if CHASSIS_PID_MODE != NORMAL_PID && CHASSIS_PID_MODE != FUZZY_PID
#error "CHASSIS_PID_MODE must be NORMAL_PID or FUZZY_PID"
#endif

/* X、Y 位置环共用以下PID参数，输出为车体平移速度。 */
#define CHASSIS_KP                (1.5f)  /* 比例增益。 */
#define CHASSIS_KI                (0.0f)  /* 积分增益。 */
#define CHASSIS_KD                (0.0f)  /* 速度反馈增益。 */
#define CHASSIS_I_LIMIT_MM_S      (20.0f) /* 积分输出上限（mm/s）。 */

/* X、Y位置模糊PID初始参数，运行时会按误差调整。 */
#define CHASSIS_FUZZY_KP          (0.00220f) /* 初始比例增益。 */
#define CHASSIS_FUZZY_KI          (0.0f)     /* 初始积分增益。 */
#define CHASSIS_FUZZY_KD          (0.0f)     /* 初始微分增益。 */
#define CHASSIS_FUZZY_BOOST       (0.0f)     /* 初始误差补偿系数。 */

/* 车体航向PID参数，每次新目标以当时车头方向为零。 */
#define CHASSIS_YAW_KP            (1.5f)  /* 比例增益。 */
#define CHASSIS_YAW_KI            (0.0f)  /* 积分增益。 */
#define CHASSIS_YAW_KD            (0.0f)  /* 角速度反馈增益。 */
#define CHASSIS_YAW_I_LIMIT       (0.02f) /* 积分输出上限（rad/s）。 */
#define CHASSIS_YAW_MAX_RAD_S     (0.08f) /* 纠偏角速度上限（rad/s）。 */
#define CHASSIS_YAW_TOL_DEG       (1.0f)  /* 到位允许的航向误差（度）。 */

/* 到达误差：估算位置与目标位置允许的距离，单位 mm。 */
#define CHASSIS_TOL_MM            (5.0f)
/* 目标距离上限：限制单次调试运动的最大距离，单位 mm。 */
#define CHASSIS_MAX_TRAVEL_MM     (1500.0f)
/* 反馈超过此时间未更新就视为失效（ms）。 */
#define CHASSIS_FEEDBACK_MS       (40U)

/* 底盘运行状态。 */
typedef enum
{
  CH_OFF,     /* 控制关闭。 */
  CH_PREPARE, /* 请求零速反馈并确认四轮静止。 */
  CH_READY,   /* 四轮反馈有效，等待接受运动目标。 */
  CH_RUN,     /* 正在执行相对目标运动。 */
  CH_DONE,    /* 已到位并确认四轮平行于 X 轴。 */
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
  CH_CONFIG,    /* 逆解输入或计算结果无效。 */
  CH_STALLED    /* 平移或原地纠偏长期无进展。 */
} ChFault;

/* 调试命令：由调试器或上层控制逻辑写入。 */
typedef struct
{
  uint32_t enable; /* 控制许可，0 为停止，1 为进入准备流程。 */
  float x_mm;      /* 本次相对目标的车体 X 位移，单位 mm。 */
  float y_mm;      /* 本次相对目标的车体 Y 位移，单位 mm。 */
  uint32_t go;     /* 写 1 接受一次目标，读取后自动清零。 */
} ChCommand;

/* 舵轮数据：车轮航向角用 degree 表示，轮向转速用 r/s 表示。 */
typedef struct
{
  float deg; /* 车轮航向反馈或目标，单位 °，复位为零，俯视顺时针为正。 */
  float rps; /* 轮向实际转速或目标转速，单位 r/s。 */
} ChWheel;

/* 底盘运行数据：保存里程计、目标、轮目标和故障诊断计数。 */
typedef struct
{
  ChState state;        /* 当前底盘运行状态。 */
  ChFault fault;        /* 最近一次故障原因。 */
  float x_mm;           /* 起始坐标系下估算的 X 位置，单位 mm。 */
  float y_mm;           /* 起始坐标系下估算的 Y 位置，单位 mm。 */
  float yaw_rad;        /* 相对起步方向的车体航向，单位 rad，俯视逆时针为正。 */
  float yaw_error_rad;  /* 回到起步时的车体航向所需的最短转角，单位 rad。 */
  float yaw_cmd_rad_s;  /* 送入逆解的纠偏角速度，单位 rad/s。 */
  float yaw_i_rad_s;    /* 车体航向积分项，单位 rad/s。 */
  float vx_mm_s;        /* 估算的车体 X 速度，单位 mm/s。 */
  float vy_mm_s;        /* 估算的车体 Y 速度，单位 mm/s。 */
  float wz_rad_s;       /* 估算的车体角速度，单位 rad/s。 */
  float target_x;       /* 本次相对目标 X 位置，单位 mm。 */
  float target_y;       /* 本次相对目标 Y 位置，单位 mm。 */
  float remaining_mm;   /* 估算位置到目标的距离，单位 mm。 */
  ChWheel out[4];       /* WHEEL1 至 WHEEL4 的角度和轮速目标。 */
  uint32_t cycles;      /* 当前阶段累计控制周期数。 */
  uint32_t settled;     /* 连续满足静止或到达条件的周期数。 */
  uint32_t no_progress; /* 平移或原地纠偏无进展的连续周期数。 */
  float best_yaw_rad;   /* 位置达标后用于判断纠偏进展的车体航向误差绝对值。 */
  bool parking;         /* 已停稳，正在将四轮航向调整到 X 轴。 */
  bool correcting_yaw;  /* 位置已达标，仅剩车体航向需要纠正。 */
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
 * @param actual 四个舵轮当前角度和轮向转速。
 * @param goal 输出四个舵轮目标角度和轮向转速。
 * @return 输入指针和运动数据有效时返回 true，否则返回 false。
 * @note 旋转解算需要填写有效的 X、Y 半轮距。
 */
bool ChassisInverse(float vx, float vy, float wz,
                    const ChWheel actual[4], ChWheel goal[4]);

/**
 * @brief 根据舵轮反馈估算车体平移速度和角速度。
 * @param actual 四个舵轮实际角度和轮向转速。
 * @param vx 输出车体 X 方向速度，单位 mm/s。
 * @param vy 输出车体 Y 方向速度，单位 mm/s。
 * @param wz 输出车体角速度，单位 rad/s。
 * @note 角速度由四个轮心的速度和安装位置共同估算。
 */
void ChassisForward(const ChWheel actual[4], float *vx, float *vy, float *wz);

/**
 * @brief 记录底盘故障并清除轮向目标速度。
 * @param reason 需要记录的故障原因。
 */
void ChassisFault(ChFault reason);

/**
 * @brief 执行一次准备、里程计和目标点跟随控制。
 * @param actual 四个舵轮实际角度和轮向转速。
 * @param fresh 四个反馈是否全部有效且未过期。
 * @param permitted 安全保护和运行模式是否许可控制。
 * @param start 上层启动信号或独立调试模式许可。
 * @note 按 CHASSIS_DT 周期调用，每次调用推进一个周期。
 */
void ChassisStep(const ChWheel actual[4], bool fresh,
                 bool permitted, bool start);

#if RUN_MODE == CHASSIS_TEST
/* 上电时调用一次，检查预设位移，零目标保持关闭。 */
void ChassisTestInit(float x_mm, float y_mm);
/* 每周期检查回零、倒计时并执行单目标。返回 true 时蜂鸣器响，now_ms 为系统毫秒数。 */
bool ChassisTestStep(const ChWheel actual[4], bool fresh, bool permitted, uint32_t now_ms);
#endif

#endif /* CHASSIS_H */
