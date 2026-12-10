/* main_task.h */
#ifndef USER_ETH_H
#define USER_ETH_H

/* 宏：USB 接收帧中 uint8_t 项的数量；当前协议解析使用。 */
#define USB_RX_UINT8_NUM (10)//先留着吧
/* 宏：USB 接收帧中 32 位数据项数量；当前协议接收布局。 */
#define USB_RX_DATA_NUM  (77)
/* 宏：USB 发送帧中 uint8_t 项的数量；当前协议发送布局。 */
#define USB_TX_UINT8_NUM (25)
/* 宏：USB 发送帧中 32 位数据项数量；当前协议发送布局。 */
#define USB_TX_DATA_NUM  (41)//先认为有多少写多少
/* 宏：按接收协议字段数量计算完整接收帧字节长度。 */
#define USB_RX_LEN (USB_RX_DATA_NUM*4 + USB_RX_UINT8_NUM+4)
/* 宏：按发送协议字段数量计算完整发送帧字节长度。 */
#define USB_TX_LEN (USB_TX_DATA_NUM*4 + USB_TX_UINT8_NUM+4)



typedef union 
{
	/* 接收数据的有符号整数视图；与联合体其他视图共享同一存储空间。 */
	int		 dataint[USB_RX_DATA_NUM];
	/* 接收数据的无符号 32 位视图；与浮点和字符视图共用缓冲区。 */
	uint32_t dataint32[USB_RX_DATA_NUM];
	/* 接收数据的浮点视图；当前用于解析 PC 下发的浮点参数。 */
	float    dataf[USB_RX_DATA_NUM];
	/* 接收数据的原始字节视图；容量为数据项数乘 4。 */
	char     datac[USB_RX_DATA_NUM*4];
}trans_r;

typedef union
{
	/* 发送数据的有符号整数视图；与联合体其他视图共用存储空间。 */
	int		 dataint[USB_TX_DATA_NUM];
	/* 发送数据的无符号 32 位视图；当前用于协议数据打包。 */
	uint32_t dataint32[USB_TX_DATA_NUM];
	/* 发送数据的浮点视图；当前用于打包浮点遥测值。 */
	float    data_float[USB_TX_DATA_NUM];
	/* 发送数据的原始字节视图；容量为数据项数乘 4。 */
	char     datac[USB_TX_DATA_NUM*4];
}trans_t;

/* 外部变量：USB 发送协议联合体；仅被已屏蔽的 SendPCMsg 逻辑引用，当前活动发送未使用。 */
extern trans_t TX_Data;		// 发送联合体
/* 外部变量：USB 接收协议联合体；仅被已屏蔽的 GetPCMsg 逻辑引用，当前活动接收未使用。 */
extern trans_r RX_Data;		// 接收联合体
/* Function prototypes */
void MainLoop(void);

#endif /* USER_ETH_H */
