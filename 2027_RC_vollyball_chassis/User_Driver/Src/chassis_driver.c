/* 文件说明：实现舵轮驱动器 CAN 指令打包和反馈解析。 */
#include "chassis_driver.h"

#include <string.h>

/* 舵轮控制帧长度，单位 byte。 */
#define CHASSIS_CTRL_FRAME_LEN (16U)
/* 舵轮反馈帧长度，单位 byte。 */
#define CHASSIS_FEEDBACK_FRAME_LEN (32U)
/* 舵角反馈缩放倍率：协议整数每 10 个单位表示 1 degree。 */
#define CHASSIS_POS_SCALE (10.0f)
/* 轮速反馈缩放倍率：协议整数每 1000 个单位表示 1 r/s。 */
#define CHASSIS_VEL_SCALE (1000.0f)

/**
 * @brief 打包并发送舵向位置、行走轮速度和灯板颜色命令。
 * @param hfdcan 使用的 FDCAN 句柄。
 * @param DriverNum 目标舵轮驱动器编号。
 * @param velAim 行走轮目标转速，单位 r/s。
 * @param PosAim 舵向目标角度，单位 degree。
 * @param hsv_cmd 舵轮灯板颜色命令。
 * @return 零表示成功加入发送队列，非零表示发送失败。
 */
int SteeringWheelCtrl(FDCAN_HandleTypeDef *hfdcan, uint8_t DriverNum,
                      float velAim, float PosAim, HSV_Cmd hsv_cmd)
{
  uint32_t stdId = DriverNum + DRIVER_SERVER_BASE_ID;
  int32_t vel;
  int32_t pos;
  uint8_t data[CHASSIS_CTRL_FRAME_LEN] = {0};

  /* 限制数值以避免浮点转整数溢出。 */
  Saturation_float(&velAim, -2147483.0f, 2147483.0f);
  Saturation_float(&PosAim, -2147483.0f, 2147483.0f);

  vel = (int32_t)(velAim * CHASSIS_VEL_SCALE);
  pos = (int32_t)(PosAim * CHASSIS_POS_SCALE);

  data[0] = IDENTIFIER_POS_SPD_CTRL;
  data[1] = (uint8_t)(pos >> 24);
  data[2] = (uint8_t)(pos >> 16);
  data[3] = (uint8_t)(pos >> 8);
  data[4] = (uint8_t)pos;
  data[5] = (uint8_t)(vel >> 24);
  data[6] = (uint8_t)(vel >> 16);
  data[7] = (uint8_t)(vel >> 8);
  data[8] = (uint8_t)vel;
  data[9] = hsv_cmd.h;
  data[10] = hsv_cmd.s;
  data[11] = hsv_cmd.v;
  data[12] = IDENTIFIER_SILENCE;

  return User_FDCAN_SendMsg(hfdcan, data, CHASSIS_CTRL_FRAME_LEN, stdId, 0U);
}

/**
 * @brief 设置舵轮驱动器加速度、限流及通道使能状态。
 * @param hfdcan 使用的 FDCAN 句柄。
 * @param CMDmode CAN 命令模式。
 * @param DriverNum 目标舵轮驱动器编号。
 * @param acc_mode 行走轮加速度档位。
 * @param ILIMmode 驱动器电流限制档位。
 * @param wheelstate 行走轮通道使能状态。
 * @param turnstate 舵向电机通道使能状态。
 * @param clearintergral 电机控制积分清除请求位。
 */
void DriverStateChassis(FDCAN_HandleTypeDef *hfdcan, CommandMode CMDmode,
                        uint8_t DriverNum, ACC_MODE acc_mode,
                        CurrQLim_Mode ILIMmode, DriverState_Mode wheelstate,
                        DriverState_Mode turnstate, uint8_t clearintergral)
{
  uint32_t stdId = DriverNum + CMDmode + DRIVER_SERVER_BASE_ID;
  uint8_t data[CHASSIS_CTRL_FRAME_LEN] = {0};

  data[0] = IDENTIFIER_SILENCE;
  data[12] = IDENTIFIER_SW_SET;
  data[13] = (uint8_t)(((acc_mode & 0x03U) << 6) |
                       ((ILIMmode & 0x03U) << 4) |
                       ((turnstate & 0x01U) << 3) |
                       ((wheelstate & 0x01U) << 2) |
                       (clearintergral & 0x03U));

  (void)User_FDCAN_SendMsg(hfdcan, data, CHASSIS_CTRL_FRAME_LEN, stdId, 0U);
}

/**
 * @brief 按网络字节序读取一个有符号32位整数。
 * @param data 指向四字节整数数据的首地址。
 * @return 解码后的有符号整数。
 */
static int32_t ReadBigEndianInt32(const uint8_t *data)
{
  uint32_t value = ((uint32_t)data[0] << 24) |
                   ((uint32_t)data[1] << 16) |
                   ((uint32_t)data[2] << 8) |
                   (uint32_t)data[3];

  return (int32_t)value;
}

/**
 * @brief 解析舵轮驱动器位置速度反馈帧。
 * @param msg 接收解析结果的舵轮反馈结构体。
 * @param data CAN 负载首地址。
 * @param len CAN 负载长度，协议要求为32字节。
 * @return 收到完整且有效的位置速度帧时返回 true。
 */
bool GetSteeringWheelMsg(SteeringWheelMsg_t *msg, const uint8_t *data, uint8_t len)
{
  if (msg == NULL || data == NULL || len != CHASSIS_FEEDBACK_FRAME_LEN)
  {
    return false;
  }

  if (data[0] != IDENTIFIER_MT1_POS_READ || data[8] != IDENTIFIER_MT2_SPD_READ)
  {
    return false;
  }

  msg->pos = ReadBigEndianInt32(data + 1) / CHASSIS_POS_SCALE;
  msg->vel = ReadBigEndianInt32(data + 9) / CHASSIS_VEL_SCALE;

  /* 电流字段仅在驱动器实际发送对应标识时更新。 */
  if (data[16] == 0x11U)
  {
    msg->pos_cur = ReadBigEndianInt32(data + 17) / 100.0f;
  }
  if (data[24] == 0x12U)
  {
    msg->vel_cur = ReadBigEndianInt32(data + 25) / 100.0f;
  }
  if (data[24] == IDENTIFIER_DRIVER_STATE)
  {
    msg->status = (DriverState_Mode)data[25];
  }

  return true;
}
