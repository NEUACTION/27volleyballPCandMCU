#ifndef __USER_TCP_H
#define __USER_TCP_H

#include <stddef.h>
#include <stdint.h>

#include "lwip/err.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef TCP_TX_LENGTH
#define TCP_TX_LENGTH 205U
#endif
#ifndef TCP_RX_LENGTH
#define TCP_RX_LENGTH 322U
#endif

#if (TCP_TX_LENGTH < 1U) || (TCP_TX_LENGTH > 512U)
#error "TCP_TX_LENGTH must be in the range 1..512"
#endif
#if (TCP_RX_LENGTH < 1U) || (TCP_RX_LENGTH > 512U)
#error "TCP_RX_LENGTH must be in the range 1..512"
#endif

/* 整帧长度：两个帧头字节 + payload + CRLF，收发方向各自一份。 */
#define TCP_TX_FRAME_LENGTH (TCP_TX_LENGTH + 4U)
#define TCP_RX_FRAME_LENGTH (TCP_RX_LENGTH + 4U)


/* 服务循环的采样与发送调度目标，单位毫秒。这只是本地调度目标，并不保证对端每 5 ms
 * 收到一帧。 */
#define TCP_TX_PERIOD_MS 5U

/*
 * TCP_GetStats() 返回的统计快照。
 *
 * 计数器在整个固件生命周期内累计，重连不清零；只有每连接状态（解析器、待发帧）
 * 会在重连时重置。
 */
typedef struct
{
    uint8_t connected;      ///< 1 = 正在服务一个客户端
    uint8_t lastTxValid;    ///< lastTxPayload 中保存着一个已发送的 payload
    uint8_t lastRxValid;    ///< lastRxPayload 中保存着一个已接收的 payload
    uint8_t reserved;       ///< 保留字段，当前未使用

    uint32_t connections;         ///< 累计接入的客户端数（connected 变为 1 的次数）
    uint32_t disconnects;         ///< 累计结束的已服务客户端数（connected 变为 0 的次数）
    uint32_t txFrames;            ///< 已被 lwIP 完整接受的帧数（不等于“PC 已收到/已 ACK”）
    uint32_t rxFrames;            ///< 解析出并上报给 TCP_OnReceive() 的合法帧数
    uint32_t badFrames;           ///< 帧头合法但帧尾不是 CRLF 的候选帧数
    uint32_t rxNoiseBytes;        ///< 找帧头过程中丢弃的字节数
    uint32_t txDroppedCandidates; ///< 被新样本替换掉的旧样本/候选数（含尚未开始写入的 inflight）
    uint32_t txSkippedPeriods;    ///< 被跳过的采样周期数（从不补发）
    uint32_t txWouldBlock;        ///< 没有任何进展的写尝试次数
    uint32_t txMemErrors;         ///< 协议栈返回 ERR_MEM 的次数（下一个服务步骤重试）
    uint32_t errors;              ///< 记录的服务错误数（含任务创建失败；不含公共 API 的 ERR_ARG）
    uint32_t txStallDisconnects;  ///< 因发送进展看门狗（5 秒无写入进展）而断开的连接数
    uint32_t cleanupErrors;       ///< close/delete 失败次数（不等于重试轮数；ERR_CLSD/ERR_CONN 不计）
    uint32_t cleanupConflicts;    ///< 被拒绝的交接次数：重试槽里还有另一个未释放对象
    err_t    lastError;           ///< 最近一次终止性错误或清理错误码

    uint8_t  lastTxPayload[TCP_TX_LENGTH];   ///< 最近一次已发送的 payload（MCU -> PC，长度 TCP_TX_LENGTH）
    uint8_t  lastRxPayload[TCP_RX_LENGTH];   ///< 最近一次已接收的 payload（PC -> MCU，长度 TCP_RX_LENGTH）
} TCP_Stats;

/**
 * @brief 发布要发给 PC 的最新业务 payload（发送方向，长度 TCP_TX_LENGTH）。
 * @param[in] data   指向 payload 的指针，不能为 NULL。
 * @param[in] length 必须恰好等于 TCP_TX_LENGTH；传 TCP_RX_LENGTH（在两者不等长时）属于
 *                   参数错误，会返回 ERR_ARG。
 * @retval ERR_OK  数据已经复制进模块内部，调用方缓冲区随后可以复用；成功只代表“已
 *                 复制”，不代表这一帧已经发出、更不保证 PC 已收到。
 * @retval ERR_ARG data 为 NULL 或者 length 不等于 TCP_TX_LENGTH，此时当前 payload
 *                 保持不变，也不计入 TCP_Stats.errors。
 * @note 只在任务上下文调用，不要从任何中断（ISR）里调用。第一次成功调用会把周期测试
 *       图样永久切换成周期业务数据，除非已启用按需模式；重连不会切回。
 */
err_t TCP_SetTxData(const uint8_t *data, size_t length);

/**
 * @brief 停止自动周期发送；此后只发送 TCP_SendTxDataOnce() 请求的帧。
 * @note 在启动阶段、TCP_Init() 前从任务上下文调用。
 */
void TCP_EnableOnDemandTx(void);

/**
 * @brief 发布并请求发送一帧业务 payload；多次发送请求会合并为最新一帧。
 * @param[in] data   指向 payload 的指针，不能为 NULL。
 * @param[in] length 必须恰好等于 TCP_TX_LENGTH。
 * @retval ERR_OK  数据已复制，且一次发送请求已登记；不代表帧已发出或 PC 已收到。
 * @retval ERR_ARG data 为 NULL 或 length 不等于 TCP_TX_LENGTH。
 * @note 成功调用会永久切换到按需发送模式，停止周期测试/业务帧；需要发每一帧时再次
 *       调用本 API。只能在任务上下文调用。若多次调用发生在 TCP 服务任务取走请求前，
 *       只发送最后一次的数据。
 */
err_t TCP_SendTxDataOnce(const uint8_t *data, size_t length);

/**
 * @brief 把统计的一致快照复制到 *out。
 * @param[out] out 目标结构，不能为 NULL。
 * @retval ERR_OK  已经复制一份一致快照（临界区内整体复制，各字段之间不会撕裂）；
 * @retval ERR_ARG out 为 NULL，这个错误不会被静默忽略。
 * @note 只在任务上下文调用；计数器从固件启动起累计，重连不清零。
 */
err_t TCP_GetStats(TCP_Stats *out);

/**
 * @brief 弱回调：每解析出一个完整的 SD 帧调用一次。
 * @param[in] data   指向 TCP_RX_LENGTH 个原始 payload 字节（不含帧头帧尾）；只在调用期间
 *                   有效，需要保存请立即自行拷贝，不要保存这个指针。
 * @param[in] length 恒为 TCP_RX_LENGTH。
 * @note 在 TCP 任务上下文执行，且不在任何临界区内；调用之前 lastRxPayload 和 rxFrames
 *       已经更新。回调必须快且不能阻塞（不要延时、不要阻塞式 netconn 调用）：返回之后
 *       服务循环还要做发送调度和接收预算。默认是空实现，应用可以定义同名强符号覆盖它。
 */
void TCP_OnReceive(const uint8_t *data, size_t length);

/**
 * @brief 启动 TCP 服务任务（幂等）。
 * @note 已经创建过就直接返回，不会重复创建。任务创建失败（RTOS 堆耗尽）时记入
 *       TCP_Stats.errors（ERR_MEM）而不终止固件，之后再调用一次即可重试；只允许在
 *       启动阶段调用，不做并发初始化保护。
 */
void TCP_Init(void);

/**
 * @brief 兼容入口，空实现。
 * @note 连接完全在 TCP 任务里服务：本函数不驱动连接、也不轮询，保留它只是为了让既有的
 *       启动代码继续可用。
 */
void TCP_Process(void);

#ifdef __cplusplus
}
#endif

#endif /* __USER_TCP_H */