/* 文件说明：定义舵轮驱动器 CAN 协议标识、数据结构和通信接口。 */
#ifndef CHASSIS_DRIVER_H
#define CHASSIS_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "user_FDCAN.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 舵轮驱动器 CAN 负载中的指令标识。 */
#define IDENTIFIER_POS_SPD_CTRL     (0x01U) /* 车轮航向角和轮向速度控制。 */
#define IDENTIFIER_POS_SPD_READ     (0x02U) /* 位置速度读取标识。 */
#define IDENTIFIER_MT1_POS_READ     (0x03U) /* 航向电机位置反馈。 */
#define IDENTIFIER_MT2_SPD_READ     (0x04U) /* 轮向电机速度反馈。 */
#define IDENTIFIER_SW_SET           (0x06U) /* 驱动器开关和限流设置。 */
#define IDENTIFIER_DRIVER_MODE      (0x0AU) /* 驱动器模式反馈。 */
#define IDENTIFIER_DRIVER_STATE     (0x0BU) /* 驱动器使能状态反馈。 */
#define IDENTIFIER_POS_SPD_READ_BCK (0x0FU) /* 位置速度读取回复标识。 */

#define IDENTIFIER_MT1_CURRQ_READ   (0x11U) /* 航向电机电流反馈。 */
#define IDENTIFIER_MT2_CURRQ_READ   (0x12U) /* 轮向电机电流反馈。 */

/* 驱动器电流限制档位。 */
typedef enum
{
  TEST_MODE = 0x01,    /* 测试限流档，限值由驱动器固件决定。 */
  NORMAL_MODE = 0x02,  /* 常规限流档。 */
  EXTREME_MODE = 0x03, /* 高限流档，使用前需核对硬件限制。 */
  ORIGINAL_L = 0x00    /* 驱动器原始限流档。 */
} CurrQLim_Mode;

/* 驱动器轮向加速度档位。 */
typedef enum
{
  HALFACC = 0x01, /* 半加速度档。 */
  FULLACC = 0x02, /* 全加速度档。 */
  LITACC = 0x03   /* 轻加速度档。 */
} ACC_MODE;

/* 驱动器通道使能状态。 */
typedef enum
{
  ENABLE_ALL = 0x00,  /* 使能对应驱动器通道。 */
  DISABLE_ALL = 0x01  /* 关闭对应驱动器通道。 */
} DriverState_Mode;

/* 舵轮灯板 HSV 颜色命令。 */
typedef struct
{
  uint8_t h; /* 色相，协议范围 0 至 180。 */
  uint8_t s; /* 饱和度，协议范围 0 至 255。 */
  uint8_t v; /* 明度，协议范围 0 至 255。 */
} HSV_Cmd;

/* 舵轮反馈数据：角度单位为 degree，速度单位为 r/s。 */
typedef struct
{
  float vel;            /* 轮向实际转速，单位 r/s。 */
  uint32_t rx_tick;     /* 最近一次有效反馈的 RTOS Tick。 */
  bool valid;           /* 是否至少收到过一帧有效反馈。 */
  float vel_cur;        /* 轮向电机电流反馈，协议有提供时使用。 */
  float pos_cur;        /* 航向电机电流反馈，协议有提供时使用。 */
  float pos;            /* 车轮实际航向角，单位 degree。 */
  DriverState_Mode status; /* 驱动器通道使能状态。 */
} SteeringWheelMsg_t;

/* 舵轮控制目标：由底盘算法写入后交给协议层发送。 */
typedef struct
{
  float vel;            /* 轮向目标转速，单位 r/s。 */
  float pos;            /* 车轮目标航向角，单位 degree。 */
  DriverState_Mode status; /* 期望的驱动器使能状态。 */
  HSV_Cmd hsv;          /* 舵轮灯板颜色命令。 */
} SteeringWheelTar_t;

/* 舵轮通信接口声明。 */
/**
 * @brief 打包并发送车轮航向角、轮向速度和灯板颜色命令。
 * @param hfdcan 使用的 FDCAN 句柄。
 * @param DriverNum 目标舵轮驱动器编号。
 * @param velAim 轮向目标转速，单位 r/s。
 * @param PosAim 车轮目标航向角，单位 degree。
 * @param hsv_cmd 舵轮灯板颜色命令。
 * @return 零表示成功加入发送队列，非零表示发送失败。
 */
int SteeringWheelCtrl(FDCAN_HandleTypeDef *hfdcan, uint8_t DriverNum,
                      float velAim, float PosAim, HSV_Cmd hsv_cmd);

/**
 * @brief 按每 8 字节一个子帧解析舵轮反馈，状态和电流可独立更新。
 * @param msg 接收解析结果的舵轮反馈结构体。
 * @param data CAN 负载首地址。
 * @param len CAN 负载字节数，支持 8、16、24、32。
 * @return 仅当同一 32 字节帧含车轮航向角和轮向转速时返回 true，供心跳更新。
 */
bool GetSteeringWheelMsg(SteeringWheelMsg_t *msg,
                         const uint8_t *data, uint8_t len);

/**
 * @brief 设置舵轮驱动器加速度、限流及通道使能状态。
 * @param hfdcan 使用的 FDCAN 句柄。
 * @param CMDmode CAN 命令模式。
 * @param DriverNum 目标舵轮驱动器编号。
 * @param acc_mode 轮向加速度档位。
 * @param ILIMmode 驱动器电流限制档位。
 * @param wheelstate 轮向通道使能状态。
 * @param turnstate 航向电机通道使能状态。
 * @param clearintergral 电机控制积分清除请求位。
 */
void DriverStateChassis(FDCAN_HandleTypeDef *hfdcan, CommandMode CMDmode,
                        uint8_t DriverNum, ACC_MODE acc_mode,
                        CurrQLim_Mode ILIMmode, DriverState_Mode wheelstate,
                        DriverState_Mode turnstate, uint8_t clearintergral);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_DRIVER_H */
