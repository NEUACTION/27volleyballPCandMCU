/**
 * @file    TCP.c
 * @brief   TCP 双向 5 ms 通信服务的实现（单客户端，服务循环跑在独立任务里）。
 *
 * 帧格式、公共宏与公共 API 的契约见 TCP.h，模块说明与统计字段含义见
 * Users/README_TCP.md。本文件按顺序包含：可调参数、共享状态、短临界区操作、
 * 周期采样与发送、接收解析、服务循环以及 netconn 生命周期管理。
 */

#include "user_tcp.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "lwip/api.h"
#include "lwip/tcp.h"
#include "lwip/priv/tcpip_priv.h"
#include "main.h"

/* -------------------------------------------------------------------------- */
/* 可调参数（Tunables）                                                        */
/* -------------------------------------------------------------------------- */

#define TCP_ECHO_PORT            5000U

/* osThreadAttr_t 的 stack_size 使用字节；待发帧和解析窗口在静态存储里。 */
#define TCP_TASK_STACK_WORDS     1024U

/* listener 维护：创建/监听失败的退避时间与连续 accept 失败上限。 */
#define TCP_LISTEN_RETRY_MS      500U
#define TCP_ACCEPT_RETRY_MS      10U
#define TCP_MAX_ACCEPT_FAILURES  10U

/* 发送进展看门狗：待发数据在这段时间内没有任何正向进展就断开连接，而不是把服务
 * 任务永久钉死在一个卡住的连接上。 */
#define TCP_TX_STALL_TIMEOUT_MS  5000U

/* 有界的清理重试参数，详见 TCP_ReleaseNetconn()。 */
#define TCP_CLEANUP_RETRY_MS     20U
#define TCP_CLEANUP_MAX_ATTEMPTS 25U

/* 单轮预算：洪泛的客户端不能饿死周期发送。 */
#define TCP_RX_BUDGET_BYTES      256U
#define TCP_RX_BUDGET_NETBUFS    4U
#define TCP_RX_BUDGET_SEGMENTS   8U

/* 帧布局：'A' 'C' + payload + '\r' '\n'（接收方向为 'S' 'D'）。帧头偏移两个方向相同，
 * 帧尾偏移各自跟随本方向的 payload 长度（TX/RX 可以不等长，因此尾部偏移必须分开）。 */
#define TCP_PAYLOAD_OFFSET       2U
#define TCP_TX_TAIL_OFFSET       (TCP_PAYLOAD_OFFSET + TCP_TX_LENGTH)
#define TCP_RX_TAIL_OFFSET       (TCP_PAYLOAD_OFFSET + TCP_RX_LENGTH)
#define TCP_TX_HEAD0             'A'
#define TCP_TX_HEAD1             'C'
#define TCP_RX_HEAD0             'S'
#define TCP_RX_HEAD1             'D'
#define TCP_TAIL0                '\r'
#define TCP_TAIL1                '\n'

#define TCP_PERIOD_TICKS         ((TickType_t)pdMS_TO_TICKS(TCP_TX_PERIOD_MS))
#define TCP_STALL_TIMEOUT_TICKS  ((TickType_t)pdMS_TO_TICKS(TCP_TX_STALL_TIMEOUT_MS))

/* pdMS_TO_TICKS() 不能用在 #if 里，因此编译期只能检查配置的周期是正数毫秒。
 * 本项目 tick 频率为 1000 Hz，毫秒数与 tick 数相等。 */
typedef char tcp_tx_period_must_be_positive[(TCP_TX_PERIOD_MS > 0U) ? 1 : -1];

/* -------------------------------------------------------------------------- */
/* 状态                                                                        */
/* -------------------------------------------------------------------------- */

/* 应用也能通过公共 API 访问的数据：最新业务 payload、测试图样序号和统计。
 * 每次访问都用短临界区包住（TCP 任务写，其它任务可能调用 TCP_GetStats()）。 */
typedef struct
{
    TCP_Stats stats;                          /* 统计快照（公共结构见 TCP.h） */
    uint8_t   payload[TCP_TX_LENGTH];         /* 最新业务 payload（发送方向） */
    uint8_t   payloadValid;      /* 业务 payload 是否至少发布过一次 */
    uint8_t   txOnDemand;        /* 按需发送模式；不再自动产生周期帧 */
    uint8_t   txRequestPending;  /* 按需模式下有一帧等待服务任务取走 */
    int32_t   testSeq;           /* 周期测试图样序号 */
} TCP_Shared;

static TCP_Shared tcpShared;

/* 单连接状态。只有 TCP 任务会访问它，因此不需要加锁，上一个客户端的状态也不会
 * 泄漏到下一个客户端。 */
typedef struct
{
    TickType_t sampleBase;       /* 5 ms 采样网格的绝对 tick 基准 */
    TickType_t progressTick;     /* 最近一次真实发送进展；空闲 -> 有待发时重新起算 */

    uint8_t inflight[TCP_TX_FRAME_LENGTH];   /* 正在写入 lwIP 的发送帧 */
    uint8_t candidate[TCP_TX_FRAME_LENGTH];  /* 在途帧写完后接手的最新发送样本 */
    size_t  inflightOffset;      /* inflight 中已交给 lwIP 的字节数 */
    uint8_t inflightValid;       /* inflight 中是否有待发帧 */
    uint8_t candidateValid;      /* candidate 中是否有待发帧 */

    struct netbuf *rxBuf;        /* 当前正在消费的 netbuf */
    size_t rxSegOffset;          /* 已在当前分片内消费的字节数 */

    uint8_t rxWindow[TCP_RX_FRAME_LENGTH];   /* 定长解析窗口（接收方向长度） */
    size_t  rxLen;               /* 解析窗口中的有效字节数 */
} TCP_ClientContext;

static TCP_ClientContext tcpClient;

/* 服务任务句柄：NULL 表示尚未创建，TCP_Init() 的幂等判断就靠它。 */
static osThreadId_t tcpTaskHandle = NULL;

/* 暂时无法释放的 netconn。服务循环在创建 listener 或 accept 客户端之前会先排空
 * 这唯一的槽位，因此 close/delete 失败既不会静默泄漏，也不会被覆盖。 */
static struct netconn *tcpPendingDelete = NULL;

/* -------------------------------------------------------------------------- */
/* 短临界区                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief 在临界区内累加一个统计计数器。
 * @param[in,out] counter 目标计数器，必须指向统计结构中的字段（寿命长于本次调用）；
 *                        函数会读取它的当前值再累加，因此不能传只写的输出参数。
 * @param[in]     delta   本次增量。
 * @note 临界区里只允许小的字段更新和拷贝；netconn 调用、接收回调和任何延时都必须
 *       留在临界区之外。累加不做饱和处理。
 */
static void TCP_StatsAdd(uint32_t *counter, uint32_t delta)
{
    taskENTER_CRITICAL();
    *counter += delta;
    taskEXIT_CRITICAL();
}

/**
 * @brief 记录一次服务错误：errors++ 并保存 lastError。
 * @param[in] err 底层（lwIP/FreeRTOS）返回的错误码。
 * @note 统计的是本模块的服务错误，包含 TCP_Init() 建任务失败；公共 API 因为参数
 *       不合法返回 ERR_ARG 时不计入 errors。
 */
static void TCP_RecordError(err_t err)
{
    taskENTER_CRITICAL();
    tcpShared.stats.errors++;
    tcpShared.stats.lastError = err;
    taskEXIT_CRITICAL();
}

/**
 * @brief 记录一次清理错误：cleanupErrors++ 并保存 lastError。
 * @param[in] err close()/delete() 返回的错误码。
 * @note cleanupErrors 记录的是 close/delete 的失败次数，并不等于重试轮数；
 *       ERR_CLSD / ERR_CONN 只表示对端已经消失，不计入。
 */
static void TCP_RecordCleanupError(err_t err)
{
    taskENTER_CRITICAL();
    tcpShared.stats.cleanupErrors++;
    tcpShared.stats.lastError = err;
    taskEXIT_CRITICAL();
}

/**
 * @brief 记录一次清理交接冲突：cleanupConflicts++ 并保存 lastError。
 * @param[in] err 交接被拒绝时 delete() 返回的错误码。
 * @note 交接被拒说明“同一时刻只有一个未释放对象”的所有权不变量被打破，因此必须
 *       可见而不能静默丢失；同一事件只计一次，不随重试轮数增长。
 */
static void TCP_RecordCleanupConflict(err_t err)
{
    taskENTER_CRITICAL();
    tcpShared.stats.cleanupConflicts++;
    tcpShared.stats.lastError = err;
    taskEXIT_CRITICAL();
}

/**
 * @brief 记录一个已被 lwIP 完整接受的发送帧。
 * @param[in] frame 刚写完的整帧（'A' 'C' + payload + CRLF），仅在本函数内读取。
 * @note txFrames 表示“lwIP 已接受整帧”，不代表 PC 已收到或已 ACK；同时刷新
 *       lastTxPayload 和 lastTxValid。
 */
static void TCP_RecordTxFrame(const uint8_t *frame)
{
    taskENTER_CRITICAL();
    tcpShared.stats.txFrames++;
    memcpy(tcpShared.stats.lastTxPayload, &frame[TCP_PAYLOAD_OFFSET], TCP_TX_LENGTH);
    tcpShared.stats.lastTxValid = 1U;
    taskEXIT_CRITICAL();
}

/**
 * @brief 记录一个已解析出的完整接收帧。
 * @param[in] payload 指向解析窗口中的 payload（不含帧头帧尾），仅在本函数内读取拷贝。
 * @note rxFrames 和 lastRxPayload / lastRxValid 在 TCP_OnReceive() 之前就已更新，
 *       因此回调里调用 TCP_GetStats() 能看到本帧。
 */
static void TCP_RecordRxFrame(const uint8_t *payload)
{
    taskENTER_CRITICAL();
    tcpShared.stats.rxFrames++;
    memcpy(tcpShared.stats.lastRxPayload, payload, TCP_RX_LENGTH);
    tcpShared.stats.lastRxValid = 1U;
    taskEXIT_CRITICAL();
}

/* -------------------------------------------------------------------------- */
/* 周期采样与发送                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief 复位单连接状态：上一个客户端的待发帧、netbuf 和半截帧都不会留到重连之后。
 * @param[in,out] ctx 该连接的上下文，只有 TCP 任务持有它，因此本函数不需要加锁。
 * @note 采样网格和发送看门狗都从当前 tick 重新起算，所以接上客户端后 5 ms 产生第一
 *       个样本。
 */
static void TCP_ResetClientContext(TCP_ClientContext *ctx)
{
    TickType_t now = xTaskGetTickCount();

    memset(ctx, 0, sizeof(*ctx));
    ctx->sampleBase = now;       /* 第一个样本在 accept 之后 5 ms 生成 */
    ctx->progressTick = now;
}

/**
 * @brief 生成一个发送样本帧：'A' 'C' + 最新 payload + CRLF。
 * @param[out] frame   输出缓冲区，由调用者提供，至少 TCP_TX_FRAME_LENGTH 字节。
 * @param[in]  periods 本次推进的采样周期数（>= 1，被跳过的周期也计入）。
 * @note 帧长按发送方向 TCP_TX_LENGTH 生成。业务 payload 发布过就用业务数据，否则用
 *       测试图样 payload[i] = (seq + i) % 256；seq 保存在共享状态里，读写都在临界区内
 *       完成。
 */
static void TCP_BuildSampleFrame(uint8_t *frame, uint32_t periods)
{
    size_t i;
    uint8_t business;
    int32_t seq;

    taskENTER_CRITICAL();
    tcpShared.testSeq += (int32_t)periods;
    seq = tcpShared.testSeq;
    business = tcpShared.payloadValid;
    if (business != 0U)
    {
        memcpy(&frame[TCP_PAYLOAD_OFFSET], tcpShared.payload, TCP_TX_LENGTH);
    }
    taskEXIT_CRITICAL();

    frame[0] = (uint8_t)TCP_TX_HEAD0;
    frame[1] = (uint8_t)TCP_TX_HEAD1;
    if (business == 0U)
    {
        /* 测试图样 payload[i] = (seq + i) % 256。序号每个采样周期推进一次（被跳过的
         * 周期也推进），因此接收端看到的是跳变，而不是补发出来的历史。 */
        for (i = 0U; i < TCP_TX_LENGTH; i++)
        {
            frame[TCP_PAYLOAD_OFFSET + i] = (uint8_t)((uint32_t)seq + (uint32_t)i);
        }
    }
    frame[TCP_TX_TAIL_OFFSET] = (uint8_t)TCP_TAIL0;
    frame[TCP_TX_TAIL_OFFSET + 1U] = (uint8_t)TCP_TAIL1;
}

static void TCP_BuildBusinessFrame(uint8_t *frame, const uint8_t *payload)
{
    frame[0] = (uint8_t)TCP_TX_HEAD0;
    frame[1] = (uint8_t)TCP_TX_HEAD1;
    memcpy(&frame[TCP_PAYLOAD_OFFSET], payload, TCP_TX_LENGTH);
    frame[TCP_TX_TAIL_OFFSET] = (uint8_t)TCP_TAIL0;
    frame[TCP_TX_TAIL_OFFSET + 1U] = (uint8_t)TCP_TAIL1;
}

/**
 * @brief 存放最新发送帧：应用层最多保留一个在途帧加一个候选帧。
 * @param[in,out] ctx     该连接的上下文，只有 TCP 任务访问。
 * @param[in]     frame   已构建好的完整发送帧。
 * @param[in]     now     当前 tick，作为看门狗的新起算点。
 * @note 在途帧还没有任何字节交给 lwIP（offset == 0）时直接整帧替换并计入
 *       txDroppedCandidates；已经部分进入 lwIP 时必须逐字节写完，新样本只能放到
 *       candidate，candidate 已有内容时被覆盖并计入 txDroppedCandidates（其中也包含
 *       “尚未开始写入的 inflight 被新样本替换”的情况）。
 */
static void TCP_QueueLatestFrame(TCP_ClientContext *ctx, const uint8_t *frame, TickType_t now)
{
    if (ctx->inflightValid == 0U)
    {
        memcpy(ctx->inflight, frame, TCP_TX_FRAME_LENGTH);
        ctx->inflightOffset = 0U;
        ctx->inflightValid = 1U;
        ctx->progressTick = now;     /* 空闲 -> 有待发数据：看门狗从这里起算 */
        return;
    }

    if (ctx->inflightOffset == 0U)
    {
        /* 还没有任何字节交给 lwIP，因此最新样本直接替换这个仍然完整的帧。 */
        memcpy(ctx->inflight, frame, TCP_TX_FRAME_LENGTH);
        TCP_StatsAdd(&tcpShared.stats.txDroppedCandidates, 1U);
        return;
    }

    /* 该帧已经部分进入 lwIP，必须逐字节写完，否则接收端会看到拼接出来的混合帧。 */
    memcpy(ctx->candidate, frame, TCP_TX_FRAME_LENGTH);
    if (ctx->candidateValid != 0U)
    {
        TCP_StatsAdd(&tcpShared.stats.txDroppedCandidates, 1U);
    }
    ctx->candidateValid = 1U;
}

/**
 * @brief 每个服务轮次做一次非阻塞的部分写。
 * @param[in,out] ctx    该连接的上下文；没有待发帧（inflightValid == 0）时直接返回 ERR_OK。
 * @param[in]     client 已设为非阻塞的客户端 netconn。
 * @param[in]     now    当前 tick，只在真正写入字节时用来重置看门狗。
 * @retval ERR_OK  没有待发帧、暂时没有进展（ERR_WOULDBLOCK / ERR_MEM / ERR_OK 但写入
 *                 0 字节，都已计数并在下一轮重试）或者整帧已经写完；
 * @retval ERR_VAL lwIP 报告的写入字节数超过提交长度，字节流已不可信；
 * @return         其它传输层终止性错误，由调用者记录并结束该连接。
 * @note 已经 COPY 进 lwIP 的字节无法撤回，因此“最新优先”只对应用层还没有提交的数据
 *       有效。
 */
static err_t TCP_TrySend(TCP_ClientContext *ctx, struct netconn *client, TickType_t now)
{
    size_t remaining;
    size_t written = 0U;
    err_t err;

    if (ctx->inflightValid == 0U)
    {
        return ERR_OK;
    }

    remaining = (size_t)TCP_TX_FRAME_LENGTH - ctx->inflightOffset;
    err = netconn_write_partly(client, &ctx->inflight[ctx->inflightOffset], remaining,
                               NETCONN_COPY | NETCONN_DONTBLOCK, &written);

    if (err == ERR_OK)
    {
        if (written > remaining)
        {
            /* 协议栈声称接受的字节数超过提交长度：字节流已不可信，由调用者上报。 */
            return ERR_VAL;
        }

        if (written == 0U)
        {
            /* 一个字节都没被接受（发送缓冲暂时满）：下一轮继续重试。 */
            TCP_StatsAdd(&tcpShared.stats.txWouldBlock, 1U);
            return ERR_OK;
        }

        ctx->inflightOffset += written;
        /* 只有真实写入进展才重置看门狗：替换帧或覆盖候选帧都不能掩盖卡住的连接。 */
        ctx->progressTick = now;

        if (ctx->inflightOffset < (size_t)TCP_TX_FRAME_LENGTH)
        {
            return ERR_OK;
        }

        /* 整帧已被 lwIP 接受。这不代表 PC 已收到或已 ACK。 */
        TCP_RecordTxFrame(ctx->inflight);
        ctx->inflightOffset = 0U;
        ctx->inflightValid = 0U;
        if (ctx->candidateValid != 0U)
        {
            memcpy(ctx->inflight, ctx->candidate, sizeof(ctx->inflight));
            ctx->inflightValid = 1U;
            ctx->candidateValid = 0U;
        }
        return ERR_OK;
    }

    if (err == ERR_WOULDBLOCK)
    {
        TCP_StatsAdd(&tcpShared.stats.txWouldBlock, 1U);
        return ERR_OK;
    }

    if (err == ERR_MEM)
    {
        TCP_StatsAdd(&tcpShared.stats.txMemErrors, 1U);
        return ERR_OK;
    }

    /* 终止性协议栈错误：由调用者记录并结束该连接。 */
    return err;
}

/* -------------------------------------------------------------------------- */
/* 接收：有界 netbuf 处理与定长解析                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief 释放当前正在消费的 netbuf（如果有）。
 * @param[in,out] ctx 该连接的上下文；rxBuf 为 NULL 时只复位分片偏移。
 * @note 只在整条 netbuf 消费完或放弃该连接时调用。
 */
static void TCP_RxReleaseNetbuf(TCP_ClientContext *ctx)
{
    if (ctx->rxBuf != NULL)
    {
        netbuf_delete(ctx->rxBuf);
        ctx->rxBuf = NULL;
    }
    ctx->rxSegOffset = 0U;
}

/**
 * @brief 丢弃解析窗口中最旧的一个字节。
 * @param[in,out] ctx        该连接的上下文。
 * @param[in]     countNoise 非 0 时把它计入 rxNoiseBytes（找帧头阶段的噪音）；失败候选
 *                           丢掉的字节已经按坏帧计过数，传 0 以免重复计数。
 */
static void TCP_RxDropOldestByte(TCP_ClientContext *ctx, uint8_t countNoise)
{
    ctx->rxLen--;
    memmove(&ctx->rxWindow[0], &ctx->rxWindow[1], ctx->rxLen);
    if (countNoise != 0U)
    {
        TCP_StatsAdd(&tcpShared.stats.rxNoiseBytes, 1U);
    }
}

/**
 * @brief 把一个接收字节喂给定长解析器。
 * @param[in,out] ctx  该连接的上下文，解析窗口和有效长度都保存在里面。
 * @param[in]     byte 本次收到的字节。
 * @note payload 是不透明数据：其中的 'S' 'D' 不会开始新帧，帧尾只在固定偏移上检查。
 *       命中完整帧时先更新统计（rxFrames / lastRxPayload）再调用 TCP_OnReceive()；
 *       回调在临界区外执行，其 data 指针只在回调期间有效。
 */
static void TCP_RxPushByte(TCP_ClientContext *ctx, uint8_t byte)
{
    ctx->rxWindow[ctx->rxLen] = byte;
    ctx->rxLen++;

    for (;;)
    {
        if (ctx->rxLen == 0U)
        {
            return;
        }

        if (ctx->rxWindow[0] != (uint8_t)TCP_RX_HEAD0)
        {
            TCP_RxDropOldestByte(ctx, 1U);       /* 找帧头阶段的噪音 */
            continue;
        }

        if (ctx->rxLen == 1U)
        {
            return;                              /* 只有一个孤立的 'S'，等下一个字节 */
        }

        if (ctx->rxWindow[1] != (uint8_t)TCP_RX_HEAD1)
        {
            TCP_RxDropOldestByte(ctx, 1U);       /* 找帧头阶段的噪音 */
            continue;
        }

        if (ctx->rxLen < (size_t)TCP_RX_FRAME_LENGTH)
        {
            return;                              /* 帧头已确认，继续填窗口 */
        }

        if ((ctx->rxWindow[TCP_RX_TAIL_OFFSET] == (uint8_t)TCP_TAIL0) &&
            (ctx->rxWindow[TCP_RX_TAIL_OFFSET + 1U] == (uint8_t)TCP_TAIL1))
        {
            /* 先快照并计数，再回调。窗口在回调返回前保持不变，回调不得保存该指针。 */
            TCP_RecordRxFrame(&ctx->rxWindow[TCP_PAYLOAD_OFFSET]);
            ctx->rxLen = 0U;
            TCP_OnReceive(&ctx->rxWindow[TCP_PAYLOAD_OFFSET], (size_t)TCP_RX_LENGTH);
            return;
        }

        /* 帧头没有配对的帧尾：丢掉候选起点后继续重扫，窗口剩余部分可能属于下一帧。 */
        TCP_StatsAdd(&tcpShared.stats.badFrames, 1U);
        TCP_RxDropOldestByte(ctx, 0U);
    }
}

/**
 * @brief 有界的接收处理：单轮最多消费 TCP_RX_BUDGET_BYTES 字节、若干个 netbuf 和
 *        若干次分片推进。
 * @param[in,out] ctx    该连接的上下文；没消费完的 netbuf 留在 ctx->rxBuf 里，下一轮继续。
 * @param[in]     client 已设为非阻塞的客户端 netconn。
 * @retval ERR_OK  本轮预算用完，或者对端暂时没有数据（ERR_WOULDBLOCK，属正常）；
 * @retval ERR_BUF netbuf 链异常（已经释放该 netbuf，错误由调用者计数）；
 * @return         其它接收返回的终止性错误（FIN/RST 等），由调用者清理连接。
 * @note 预算用尽只是“本轮到此为止”，不会丢弃任何已经收到的字节。
 */
static err_t TCP_PollReceive(TCP_ClientContext *ctx, struct netconn *client)
{
    size_t budget = (size_t)TCP_RX_BUDGET_BYTES;
    uint8_t netbufs = 0U;
    uint8_t segments = 0U;

    for (;;)
    {
        void *data = NULL;
        u16_t len = 0U;
        err_t err;

        if (ctx->rxBuf == NULL)
        {
            struct netbuf *buf = NULL;

            if (netbufs >= (uint8_t)TCP_RX_BUDGET_NETBUFS)
            {
                return ERR_OK;                   /* 本轮预算已用完 */
            }

            err = netconn_recv(client, &buf);
            if (err == ERR_WOULDBLOCK)
            {
                return ERR_OK;                   /* 正常情况：对端暂时没有数据 */
            }
            if (err != ERR_OK)
            {
                return err;                      /* FIN/RST 等：需要清理连接 */
            }
            if (buf == NULL)
            {
                return ERR_OK;                   /* 防御性处理：没有可消费的数据 */
            }

            netbufs++;
            ctx->rxBuf = buf;
            ctx->rxSegOffset = 0U;
        }

        err = netbuf_data(ctx->rxBuf, &data, &len);
        if ((err != ERR_OK) || ((data == NULL) && (len > 0U)))
        {
            /* netbuf 链异常：上报而不是在它上面打转。netbuf 已释放，错误由调用者计数。 */
            TCP_RxReleaseNetbuf(ctx);
            return ERR_BUF;
        }

        if (ctx->rxSegOffset >= (size_t)len)
        {
            /* 当前分片（包括零长度分片）已经消费完。 */
            if (segments >= (uint8_t)TCP_RX_BUDGET_SEGMENTS)
            {
                return ERR_OK;
            }

            segments++;
            if (netbuf_next(ctx->rxBuf) < 0)
            {
                TCP_RxReleaseNetbuf(ctx);        /* 整条 netbuf 已消费完 */
                continue;
            }

            ctx->rxSegOffset = 0U;
            continue;
        }

        if (budget == 0U)
        {
            return ERR_OK;
        }

        while ((ctx->rxSegOffset < (size_t)len) && (budget > 0U))
        {
            uint8_t byte = ((const uint8_t *)data)[ctx->rxSegOffset];

            ctx->rxSegOffset++;
            budget--;
            TCP_RxPushByte(ctx, byte);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Nagle 关闭（在 TCP/IP 核心上下文里执行）                                     */
/* -------------------------------------------------------------------------- */

/* tcpip_api_call() 的调用参数。apiCall 必须是首成员：回调只收到 tcpip_api_call_data
 * 指针，转回本类型后才能读到 client。tcpip_api_call_data 的字段随 lwIP 配置变化，
 * 本模块不访问它。 */
typedef struct
{
    struct tcpip_api_call_data apiCall;
    struct netconn            *client;
} TCP_NagleCall;

/**
 * @brief 在核心上下文里关闭一个客户端 pcb 的 Nagle。
 * @param[in] call 指向 TCP_NagleCall 的 tcpip_api_call_data 基址。
 * @retval ERR_OK   已对有效 TCP pcb 调用 tcp_nagle_disable()；
 * @retval ERR_ARG  client 为 NULL 或不是 TCP netconn；
 * @retval ERR_CONN 是 TCP netconn 但 pcb 已经消失。
 * @note 只读 netconn 的 type 与 pcb.tcp，不保存指针、不分配资源。
 */
static err_t TCP_DisableNagleCore(struct tcpip_api_call_data *call)
{
    TCP_NagleCall *nagle = (TCP_NagleCall *)call;

    if ((nagle == NULL) || (nagle->client == NULL))
    {
        return ERR_ARG;
    }

    if (nagle->client->type != NETCONN_TCP)
    {
        return ERR_ARG;
    }

    if (nagle->client->pcb.tcp == NULL)
    {
        return ERR_CONN;
    }

    tcp_nagle_disable(nagle->client->pcb.tcp);
    return ERR_OK;
}

/**
 * @brief 同步关闭客户端 Nagle，返回后配置已经生效。
 * @param[in] client 已经 accept 的客户端 netconn。
 * @retval ERR_OK   已关闭 Nagle；
 * @retval ERR_ARG  client 为 NULL 或不是 TCP netconn；
 * @retval ERR_CONN pcb 已经消失；
 * @return          tcpip_api_call() 自身的调度错误。
 * @note 只用调用栈上的局部结构，不保存 PCB、不引入异步回调或堆资源。
 */
static err_t TCP_DisableNagle(struct netconn *client)
{
    TCP_NagleCall call;

    if (client == NULL)
    {
        return ERR_ARG;
    }

    memset(&call, 0, sizeof(call));
    call.client = client;

    return tcpip_api_call(TCP_DisableNagleCore, &call.apiCall);
}

/* -------------------------------------------------------------------------- */
/* 服务循环                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief 一个有界的服务步骤：调度发送、一次写尝试、有界接收和发送进展看门狗。
 * @param[in]     client 客户端 netconn（已设为非阻塞）。
 * @param[in,out] ctx    该连接的上下文。
 * @param[in]     now    当前 tick。
 * @retval ERR_OK      本轮正常结束；
 * @retval ERR_TIMEOUT 有在途帧且 TCP_TX_STALL_TIMEOUT_MS 内没有任何写入进展，
 *                     调用者应断开该连接（同时已计入 txStallDisconnects）；
 * @return             其它写或收的终止性错误，已经记入统计。
 * @note 与循环分开是为了让主机测试能够直接驱动这段逻辑。
 */
static err_t TCP_ServiceStep(struct netconn *client, TCP_ClientContext *ctx, TickType_t now)
{
    TickType_t elapsed;
    TickType_t periods;
    err_t err;
    uint8_t frame[TCP_TX_FRAME_LENGTH];
    uint8_t businessPayload[TCP_TX_LENGTH];
    uint8_t onDemand;
    uint8_t requestPending = 0U;

    taskENTER_CRITICAL();
    onDemand = tcpShared.txOnDemand;
    if ((onDemand != 0U) && (tcpShared.txRequestPending != 0U))
    {
        memcpy(businessPayload, tcpShared.payload, TCP_TX_LENGTH);
        tcpShared.txRequestPending = 0U;
        requestPending = 1U;
    }
    taskEXIT_CRITICAL();

    if (onDemand != 0U)
    {
        if (requestPending != 0U)
        {
            TCP_BuildBusinessFrame(frame, businessPayload);
            TCP_QueueLatestFrame(ctx, frame, now);
        }
    }
    else
    {
        /* 1) 绝对 tick 网格：错过的周期只跳过、从不补发，只生成最新一个样本。减法是无
         *    符号的，因此 tick 计数器回绕也能安全处理。 */
        elapsed = (TickType_t)(now - ctx->sampleBase);
        periods = (TickType_t)(elapsed / TCP_PERIOD_TICKS);
        if (periods > 0U)
        {
            ctx->sampleBase += (TickType_t)(periods * TCP_PERIOD_TICKS);
            if (periods > 1U)
            {
                TCP_StatsAdd(&tcpShared.stats.txSkippedPeriods, (uint32_t)(periods - 1U));
            }
            TCP_BuildSampleFrame(frame, (uint32_t)periods);
            TCP_QueueLatestFrame(ctx, frame, now);
        }
    }

    /* 2) 一次非阻塞、有界的写尝试。 */
    err = TCP_TrySend(ctx, client, now);
    if (err != ERR_OK)
    {
        TCP_RecordError(err);
        return err;
    }

    /* 3) 有界的接收处理。 */
    err = TCP_PollReceive(ctx, client);
    if (err != ERR_OK)
    {
        TCP_RecordError(err);
        return err;
    }

    /* 4) 看门狗：有在途数据却没有进展。替换帧或填充候选帧都不会延长时间窗口，只有
     *    真实写入的字节才会。 */
    if ((ctx->inflightValid != 0U) &&
        ((TickType_t)(now - ctx->progressTick) >= TCP_STALL_TIMEOUT_TICKS))
    {
        TCP_RecordError(ERR_TIMEOUT);
        TCP_StatsAdd(&tcpShared.stats.txStallDisconnects, 1U);
        return ERR_TIMEOUT;
    }

    return ERR_OK;
}

/**
 * @brief 服务一个客户端，直到它断开、出错或卡死。
 * @param[in] client 已经 accept 的 netconn；函数返回后由调用者负责释放
 *                   （TCP_DestroyConnection()）。
 * @note 进入服务循环前先在核心上下文同步关闭 Nagle：失败时只记一次错误并直接返回，不设
 *       非阻塞、不计 connections、也不收发，由调用者的原有释放路径清理该连接。
 * @note 客户端被设为非阻塞：recv() 无数据时返回 ERR_WOULDBLOCK，写也只报告 lwIP 立即
 *       接受的部分。循环里只用普通的 vTaskDelay(1)，5 ms 周期是本地调度目标，并不是
 *       PC 每 5 ms 收到一帧的保证。
 */
static void TCP_ServeClient(struct netconn *client)
{
    TCP_ClientContext *ctx = &tcpClient;
    err_t err;

    err = TCP_DisableNagle(client);
    if (err != ERR_OK)
    {
        TCP_RecordError(err);
        return;
    }

    TCP_ResetClientContext(ctx);

    /* 客户端设为非阻塞：无数据时 recv() 返回 ERR_WOULDBLOCK，写也只报告 lwIP 立即
     * 接受的那部分。 */
    netconn_set_nonblocking(client, 1);

    taskENTER_CRITICAL();
    tcpShared.stats.connections++;
    tcpShared.stats.connected = 1U;
    taskEXIT_CRITICAL();

    for (;;)
    {
        TickType_t now = xTaskGetTickCount();

        if (TCP_ServiceStep(client, ctx, now) != ERR_OK)
        {
            break;
        }

        /* 普通 tick 延时（本项目禁用了 vTaskDelayUntil）。5 ms 周期只是本地调度目标，
         * 并不保证 PC 每 5 ms 收到一帧。 */
        vTaskDelay(1);
    }

    TCP_RxReleaseNetbuf(ctx);

    taskENTER_CRITICAL();
    tcpShared.stats.connected = 0U;
    tcpShared.stats.disconnects++;
    taskEXIT_CRITICAL();
}

/* -------------------------------------------------------------------------- */
/* netconn 生命周期                                                            */
/* -------------------------------------------------------------------------- */

/**
 * @brief 把一个无法释放的 netconn 放进唯一的重试槽。
 * @param[in] conn 需要交接的 netconn（调用者当前持有它）。
 * @retval 1 槽位此后持有该对象（原本就持有同一对象，或空槽位接管成功）；
 * @retval 0 槽位里是另一个对象，交接被拒，对象仍由调用者持有。
 * @note “绝不覆盖”是关键不变量：覆盖会让旧对象静默泄漏，因此被拒时调用者必须保留
 *       所有权并重试（先排空槽位）。因为槽位只有一个元素，服务循环在排空它之前不会
 *       创建 listener，也不会 accept 新客户端。
 */
static uint8_t TCP_ParkPendingDelete(struct netconn *conn)
{
    if (tcpPendingDelete == conn)
    {
        return 1U;                           /* 槽位里已经是同一个对象 */
    }

    if (tcpPendingDelete == NULL)
    {
        tcpPendingDelete = conn;
        return 1U;                           /* 空槽位接管成功 */
    }

    return 0U;                               /* 槽位已被另一个对象占用 */
}

/**
 * @brief 对一个 netconn 做有界的 close() + delete() 尝试。
 * @param[in] conn 需要释放的 netconn，调用者仍然持有它。
 * @retval ERR_OK 对象确实已经释放；
 * @return        其它情况下最后一次 delete() 的错误码，此时对象仍由调用者持有。
 * @note close/delete 的失败都会被计数并重试，因此连接不会停在半关闭状态：每
 *       TCP_CLEANUP_RETRY_MS 重试一次，最多 TCP_CLEANUP_MAX_ATTEMPTS 次。ERR_CLSD /
 *       ERR_CONN 只表示对端已经消失，不计入 cleanupErrors。注意 netconn_close() 是阻塞
 *       调用（可能在 lwIP 内部等到 pcb 真正消失），本函数不是快速路径，单次耗时不受本
 *       模块控制。
 */
static err_t TCP_ReleaseNetconn(struct netconn *conn)
{
    uint32_t attempts = 0U;
    err_t deleteErr = ERR_INPROGRESS;

    /* 已经没有任何读写在进行，因此关闭序列使用正常的阻塞式 netconn 握手。这个调用
     * 可能在 lwIP 内部等到 pcb 真正消失，它不是快速路径。 */
    netconn_set_nonblocking(conn, 0);

    for (;;)
    {
        err_t closeErr = netconn_close(conn);

        if ((closeErr != ERR_OK) && (closeErr != ERR_CLSD) && (closeErr != ERR_CONN))
        {
            /* ERR_CLSD / ERR_CONN 只表示对端已经消失。 */
            TCP_RecordCleanupError(closeErr);
        }

        deleteErr = netconn_delete(conn);
        if (deleteErr == ERR_OK)
        {
            return ERR_OK;
        }

        TCP_RecordCleanupError(deleteErr);

        if (++attempts >= (uint32_t)TCP_CLEANUP_MAX_ATTEMPTS)
        {
            return deleteErr;
        }

        osDelay(TCP_CLEANUP_RETRY_MS);
    }
}

/**
 * @brief 重试重试槽里的 netconn。
 * @note 只有在协议栈确实释放了对象之后才清空槽位；释放失败时对象继续由槽位持有。
 */
static void TCP_ReleasePendingDelete(void)
{
    if ((tcpPendingDelete != NULL) &&
        (TCP_ReleaseNetconn(tcpPendingDelete) == ERR_OK))
    {
        tcpPendingDelete = NULL;
    }
}

/**
 * @brief 释放一个 netconn 并清空调用者的指针。
 * @param[in,out] connPtr 指向调用者持有的 netconn 指针；传入 NULL 或 *connPtr == NULL
 *                        时直接返回。
 * @note 所有权规则：只有 delete 成功、或者对象成功移交给重试槽之后才把 *connPtr 置空，
 *       因此对象不会随调用者的局部变量一起消失。交接被拒（槽位里已有别的对象）时记录
 *       一次 cleanupConflicts，然后排空槽位、退避后重试；期间沿用既有的 fail-resource
 *       策略，不 accept 新连接。
 */
static void TCP_DestroyConnection(struct netconn **connPtr)
{
    struct netconn *conn;
    err_t deleteErr;
    uint8_t conflictRecorded = 0U;

    if (connPtr == NULL)
    {
        return;
    }

    conn = *connPtr;
    if (conn == NULL)
    {
        return;
    }

    for (;;)
    {
        deleteErr = TCP_ReleaseNetconn(conn);
        if (deleteErr == ERR_OK)
        {
            *connPtr = NULL;
            return;
        }

        /* 在有界尝试内没能释放对象。把它交给重试槽而不是泄漏（netconn 可能还持有正在
         * 关闭的 pcb 和接收邮箱）；只有槽位真正接管之后才清空调用方指针。 */
        if (TCP_ParkPendingDelete(conn) != 0U)
        {
            *connPtr = NULL;
            return;
        }

        /* 槽位里已经有一个同样释放不掉的对象。该异常按“事件”计一次（不随重试轮数增长），
         * 然后排空槽位并重试：交接成功之前当前对象仍由 *connPtr 持有，因此既不会泄漏，
         * 也不会覆盖槽位里的对象。退避期间沿用既有的 fail-resource 策略：不 accept 新
         * 连接。 */
        if (conflictRecorded == 0U)
        {
            TCP_RecordCleanupConflict(deleteErr);
            conflictRecorded = 1U;
        }

        TCP_ReleasePendingDelete();
        osDelay(TCP_CLEANUP_RETRY_MS);
    }
}

/**
 * @brief 创建监听 socket 并让它进入 listen 状态。
 * @return 已进入监听状态的 netconn；失败返回 NULL，调用者可以退避后重试。
 * @retval NULL 创建、bind 或 listen 失败（已计入统计）。
 * @note 创建失败或 bind/listen 失败都会记入统计（对象本身走 TCP_DestroyConnection()，
 *       可能进入重试槽），不会调用 Error_Handler() 终止固件。
 */
static struct netconn *TCP_CreateListener(void)
{
    struct netconn *listener;
    err_t err;

    listener = netconn_new(NETCONN_TCP);
    if (listener == NULL)
    {
        TCP_RecordError(ERR_MEM);
        return NULL;
    }

    err = netconn_bind(listener, IP_ADDR_ANY, TCP_ECHO_PORT);
    if (err == ERR_OK)
    {
        err = netconn_listen(listener);
    }

    if (err != ERR_OK)
    {
        TCP_RecordError(err);
        TCP_DestroyConnection(&listener);
        return NULL;
    }

    return listener;
}

/**
 * @brief 连接服务循环的一轮。
 * @param[in,out] listenerPtr    当前 listener 的指针；为 NULL 时本函数会尝试创建。
 * @param[in,out] acceptFailures 连续 accept 失败计数，accept 成功或新建 listener 时清零。
 * @return 调用者下一次循环之前应该退避的毫秒数，0 表示可以立即继续。
 * @note 与循环分开是为了让主机测试能够驱动这段逻辑，尤其是 pending-delete 闸门：重试
 *       槽非空时只退避重试，既不创建新 listener 也不 accept，避免第二个连接的清理覆盖
 *       前一个尚未释放的对象。
 */
static uint32_t TCP_ServerIteration(struct netconn **listenerPtr, u32_t *acceptFailures)
{
    struct netconn *client = NULL;
    err_t err;

    /* 1) 在做其它任何事情之前，先重试那个还没释放掉的对象。只要它还被持有，就不创建
     *    listener、也不 accept 客户端：在这里 accept 正是“第二个连接的清理覆盖并泄漏
     *    第一个待释放对象”的来源。重试走自己的退避节奏，既不需要新客户端，也不依赖
     *    accept 报错。 */
    TCP_ReleasePendingDelete();
    if (tcpPendingDelete != NULL)
    {
        return TCP_LISTEN_RETRY_MS;          /* 保留当前的 listener */
    }

    /* 2) listener 维护。 */
    if (*listenerPtr == NULL)
    {
        *listenerPtr = TCP_CreateListener();
        if (*listenerPtr == NULL)
        {
            /* 内存或路由暂时不可用：退避后重试，而不是终止固件。 */
            return TCP_LISTEN_RETRY_MS;
        }
        *acceptFailures = 0U;
    }

    /* 3) accept 并只服务一个客户端。 */
    err = netconn_accept(*listenerPtr, &client);
    if (err == ERR_OK)
    {
        *acceptFailures = 0U;

        TCP_ServeClient(client);

        TCP_DestroyConnection(&client);      /* 可能被放进 pending 重试槽 */
        return 0U;
    }

    TCP_RecordError(err);
    if (++(*acceptFailures) >= (u32_t)TCP_MAX_ACCEPT_FAILURES)
    {
        /* 监听 socket 已经不可用。它的释放由前面的闸门负责重试，成功之后才会创建新的
         * listener。 */
        TCP_DestroyConnection(listenerPtr);
        *listenerPtr = NULL;
    }
    return TCP_ACCEPT_RETRY_MS;
}

/**
 * @brief TCP 服务任务主体：循环执行 TCP_ServerIteration()，需要时按返回的毫秒数退避。
 * @param[in] argument 未使用（osThreadCreate 传 NULL）。
 * @note 任务不会退出；listener、客户端和重试槽都只由它访问，因此它们都不需要加锁。
 */
static void TCP_ServerTask(void *argument)
{
    struct netconn *listener = NULL;
    u32_t acceptFailures = 0U;

    (void)argument;

    for (;;)
    {
        uint32_t delayMs = TCP_ServerIteration(&listener, &acceptFailures);

        if (delayMs != 0U)
        {
            osDelay(delayMs);
        }
    }
}

/**
 * @brief 启动 TCP 服务任务（幂等）。
 * @note 已经创建过就直接返回，不会重复创建。任务创建失败（RTOS 堆耗尽）时记入统计
 *       （errors，ERR_MEM）而不是终止固件，之后再调用一次 TCP_Init() 即可重试。只允许
 *       在启动阶段调用，不做并发初始化保护。
 */
void TCP_Init(void)
{
    const osThreadAttr_t attributes = {
        .name = "tcpSrvTask",
        .stack_size = TCP_TASK_STACK_WORDS * sizeof(StackType_t),
        .priority = osPriorityNormal
    };

    if (tcpTaskHandle != NULL)
    {
        return;
    }

    tcpTaskHandle = osThreadNew(TCP_ServerTask, NULL, &attributes);

    if (tcpTaskHandle == NULL)
    {
        /* RTOS 堆耗尽：记入统计（可通过 TCP_GetStats() 看到），并让之后的 TCP_Init()
         * 再试一次，而不是直接终止整个固件。 */
        TCP_RecordError(ERR_MEM);
    }
}

/**
 * @brief 兼容入口，空实现。
 * @note 连接完全在 TCP 任务里服务，本函数不驱动连接、也不轮询任何东西；保留它只是为了让
 *       既有的启动代码继续可用。
 */
void TCP_Process(void)
{
    /* 连接是在 TCP 任务里服务的，这里没有可轮询的东西。保留只是为了让既有的启动代码
     * 继续可用。 */
}

/**
 * @brief 发布要发给 PC 的最新业务 payload（发送方向，长度 TCP_TX_LENGTH）。
 * @param[in] data   指向 payload 的指针，不能为 NULL。
 * @param[in] length 必须恰好等于 TCP_TX_LENGTH；传 TCP_RX_LENGTH（在两者不等长时）属于
 *                   参数错误，会返回 ERR_ARG。
 * @retval ERR_OK  数据已经复制进模块内部，调用方缓冲区随后可以复用；成功只代表“已
 *                 复制”，不代表这一帧已经发出、更不保证 PC 已收到；
 * @retval ERR_ARG data 为 NULL 或者 length 不等于 TCP_TX_LENGTH，此时当前 payload
 *                 保持不变，也不计入 stats.errors。
 * @note 只在任务上下文调用，不要从任何中断（ISR）里调用。第一次成功调用会把周期测试
 *       图样永久切换成周期业务数据，除非已启用按需模式；重连不会切回。
 */
err_t TCP_SetTxData(const uint8_t *data, size_t length)
{
    if ((data == NULL) || (length != (size_t)TCP_TX_LENGTH))
    {
        return ERR_ARG;
    }

    taskENTER_CRITICAL();
    memcpy(tcpShared.payload, data, TCP_TX_LENGTH);
    tcpShared.payloadValid = 1U;
    taskEXIT_CRITICAL();

    return ERR_OK;
}

/**
 * @brief 禁用自动周期发送，切换为按需发送模式。
 * @note 应在 TCP_Init() 前从任务上下文调用。
 */
void TCP_EnableOnDemandTx(void)
{
    taskENTER_CRITICAL();
    tcpShared.txOnDemand = 1U;
    taskEXIT_CRITICAL();
}

/**
 * @brief 发布并请求发送一帧业务 payload，多个尚未取走的请求合并为最新值。
 */
err_t TCP_SendTxDataOnce(const uint8_t *data, size_t length)
{
    if ((data == NULL) || (length != (size_t)TCP_TX_LENGTH))
    {
        return ERR_ARG;
    }

    taskENTER_CRITICAL();
    memcpy(tcpShared.payload, data, TCP_TX_LENGTH);
    tcpShared.payloadValid = 1U;
    tcpShared.txOnDemand = 1U;
    tcpShared.txRequestPending = 1U;
    taskEXIT_CRITICAL();

    return ERR_OK;
}

/**
 * @brief 把统计的一致快照复制到 *out。
 * @param[out] out 目标结构，不能为 NULL。
 * @retval ERR_OK  已经复制一份一致快照（临界区内整体复制，各字段之间不会撕裂）；
 * @retval ERR_ARG out 为 NULL，这个错误不会被静默忽略。
 * @note 只在任务上下文调用；计数器从固件启动起累计，重连不清零。
 */
err_t TCP_GetStats(TCP_Stats *out)
{
    if (out == NULL)
    {
        return ERR_ARG;
    }

    taskENTER_CRITICAL();
    *out = tcpShared.stats;
    taskEXIT_CRITICAL();

    return ERR_OK;
}

#if defined(__GNUC__)
__attribute__((weak))
#endif
/**
 * @brief 弱回调：每解析出一个完整的 SD 帧调用一次。
 * @param[in] data   指向 TCP_RX_LENGTH 个原始 payload 字节（不含帧头帧尾）；只在调用期间
 *                   有效，需要保存请立即自行拷贝，不要保存这个指针。
 * @param[in] length 恒为 TCP_RX_LENGTH。
 * @note 在 TCP 任务上下文执行，且不在任何临界区内；调用之前 lastRxPayload 和 rxFrames
 *       已经更新。回调必须快且不能阻塞（不要延时、不要阻塞式 netconn 调用）：返回之后
 *       服务循环还要做发送调度和接收预算。应用可以定义同名强符号覆盖它。
 */
void TCP_OnReceive(const uint8_t *data, size_t length)
{
    (void)data;
    (void)length;
}