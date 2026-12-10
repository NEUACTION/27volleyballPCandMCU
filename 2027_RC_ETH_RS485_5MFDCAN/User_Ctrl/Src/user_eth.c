/* user_eth.c */
#include "main.h"
#include "user_eth.h"
#include "user_tcp.h"
#include "user_control.h"
#include "user_usart.h"
#include <string.h>

trans_t TX_Data;		
trans_r RX_Data;

#if (TCP_TX_LENGTH != 205U) || (TCP_RX_LENGTH != 322U)
#error "Application protocol requires 205-byte TX and 322-byte RX payloads"
#endif

enum
{
    APP_SEQUENCE_OFFSET = 0U,
    APP_ACK_OFFSET = 2U,
    APP_DATA_OFFSET = 4U,
    APP_RX_BUSINESS_LENGTH = 318U,
    APP_TX_BUSINESS_LENGTH = 201U,
    APP_RX_DATA_OFFSET = APP_DATA_OFFSET,
    APP_TX_DATA_OFFSET = APP_DATA_OFFSET
};

typedef struct
{
    uint32_t lastRxFrames;
    uint32_t lastDisconnects;
    uint16_t outstandingSeq;
    uint16_t pendingSeq;
    uint8_t outstandingValid;
    uint8_t pendingValid;
    uint8_t outstandingData[APP_RX_BUSINESS_LENGTH];
    uint8_t pendingData[APP_RX_BUSINESS_LENGTH];
} MainTaskProtocolState;

static MainTaskProtocolState protocolState;

static uint16_t ReadLe16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

static void WriteLe16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

static void WriteFloatLe(uint8_t *data, float value)
{
    memcpy(data, &value, sizeof(value));
}

static float ReadFloatLe(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof(value));
    return value;
}

static uint32_t ReadLe32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}



static void DecodeCommand(const uint8_t *data)
{
    taskENTER_CRITICAL();
    	/* 帧格式：2 字节帧头 + USB_RX_UINT8_NUM 字节控制 + payload + 2 字节帧尾 */
	// const uint32_t ctrlBase = 2U;
    const uint32_t ctrlBase = 0U;
	HB.PC = 0;//心跳包归零表示收到

	gRobot.runSucceedFlag = (data[ctrlBase] >> 0) & 0x01;
	//联合体接收
	for(uint16_t i = USB_RX_UINT8_NUM + ctrlBase; i < USB_RX_LEN - 2; i++)
	{
		RX_Data.datac[i - (USB_RX_UINT8_NUM + ctrlBase)] = data[i];
	}
	
	gRobot.periodCntPC = RX_Data.dataint32[0];//PC运行时间
	leg1Tar.pos = RX_Data.dataf[1];
	leg1Tar.vel = RX_Data.dataf[2];
	leg1Tar.tor = RX_Data.dataf[3];
	leg1Tar.pos_kp = RX_Data.dataf[4];
	leg1Tar.pos_kd = RX_Data.dataf[5];
	leg1Tar.vel_kp = RX_Data.dataf[6];
	leg1Tar.vel_ki = RX_Data.dataf[7];

	leg2Tar.pos = RX_Data.dataf[8];
	leg2Tar.vel = RX_Data.dataf[9];
	leg2Tar.tor = RX_Data.dataf[10];
	leg2Tar.pos_kp = RX_Data.dataf[11];
	leg2Tar.pos_kd = RX_Data.dataf[12];
	leg2Tar.vel_kp = RX_Data.dataf[13];
	leg2Tar.vel_ki = RX_Data.dataf[14];

	leg3Tar.pos = RX_Data.dataf[15];
	leg3Tar.vel = RX_Data.dataf[16];
	leg3Tar.tor = RX_Data.dataf[17];
	leg3Tar.pos_kp = RX_Data.dataf[18];
	leg3Tar.pos_kd = RX_Data.dataf[19];
	leg3Tar.vel_kp = RX_Data.dataf[20];
	leg3Tar.vel_ki = RX_Data.dataf[21];

	leg4Tar.pos = RX_Data.dataf[22];
	leg4Tar.vel = RX_Data.dataf[23];
	leg4Tar.tor = RX_Data.dataf[24];
	leg4Tar.pos_kp = RX_Data.dataf[25];
	leg4Tar.pos_kd = RX_Data.dataf[26];
	leg4Tar.vel_kp = RX_Data.dataf[27];
	leg4Tar.vel_ki = RX_Data.dataf[28];

	plateTar.vel = RX_Data.dataf[29];
	plateTar.tor = RX_Data.dataf[30];
	plateTar.vel_kp = RX_Data.dataf[31];	
	plateTar.vel_ki = RX_Data.dataf[32];

	arm1Tar.pos = RX_Data.dataf[33];
	arm1Tar.pos_kp = RX_Data.dataf[34];
	arm1Tar.pos_kd = RX_Data.dataf[35];
	arm1Tar.vel_kp = RX_Data.dataf[36];
	arm1Tar.vel_ki = RX_Data.dataf[37];

	arm2Tar.pos = RX_Data.dataf[38];
	arm2Tar.pos_kp = RX_Data.dataf[39];
	arm2Tar.pos_kd = RX_Data.dataf[40];
	arm2Tar.vel_kp = RX_Data.dataf[41];
	arm2Tar.vel_ki = RX_Data.dataf[42];

	slideTar.pos = RX_Data.dataf[43];

	wheel1Tar.pos = RX_Data.dataf[44];
	wheel1Tar.vel = RX_Data.dataf[45];
	wheel2Tar.pos = RX_Data.dataf[46];
	wheel2Tar.vel = RX_Data.dataf[47];
	wheel3Tar.pos = RX_Data.dataf[48];
	wheel3Tar.vel = RX_Data.dataf[49];
	wheel4Tar.pos = RX_Data.dataf[50];
	wheel4Tar.vel = RX_Data.dataf[51];

	gRobot.mode = RX_Data.dataint[72];
	gRobot.start = RX_Data.dataint[73];
	
	// legTarVel = RX_Data.dataf[74];

	arm1Tar.vel = RX_Data.dataf[75];
	arm2Tar.vel = RX_Data.dataf[76];

	// mode == 6 时，用后面这组值覆盖前面的腿数据
	if (gRobot.mode == 6) 
	{
		leg1Tar.pos = RX_Data.dataf[52];
		leg1Tar.vel = RX_Data.dataf[53];
		leg1Tar.mit_kd = RX_Data.dataf[54];
		leg1Tar.mit_kp = RX_Data.dataf[55];
		leg1Tar.tor = RX_Data.dataf[56];

		leg2Tar.pos = RX_Data.dataf[57];
		leg2Tar.vel = RX_Data.dataf[58];
		leg2Tar.mit_kd = RX_Data.dataf[59];
		leg2Tar.mit_kp = RX_Data.dataf[60];
		leg2Tar.tor = RX_Data.dataf[61];

		leg3Tar.pos = RX_Data.dataf[62];
		leg3Tar.vel = RX_Data.dataf[63];
		leg3Tar.mit_kd = RX_Data.dataf[64];
		leg3Tar.mit_kp = RX_Data.dataf[65];
		leg3Tar.tor = RX_Data.dataf[66];

		leg4Tar.pos = RX_Data.dataf[67];
		leg4Tar.vel = RX_Data.dataf[68];
		leg4Tar.mit_kd = RX_Data.dataf[69];
		leg4Tar.mit_kp = RX_Data.dataf[70];
		leg4Tar.tor = RX_Data.dataf[71];
	}
   
    taskEXIT_CRITICAL();
}
// static void DecodeCommand(const uint8_t *data)
// {
//     motorTarget_t *targets[11] = {
//         &leg1Tar, &leg2Tar, &leg3Tar, &leg4Tar, &shoulderTar,
//         &elbowTar, &wristTar, &wheel1Tar, &wheel2Tar, &wheel3Tar, &wheel4Tar
//     };
//     static const uint8_t floatOffsets[11] = {1U, 8U, 15U, 22U, 29U, 36U, 38U, 40U, 47U, 54U, 61U};
//     static const uint8_t modeByte[11] = {1U, 1U, 1U, 1U, 4U, 4U, 4U, 2U, 2U, 2U, 2U};
//     static const uint8_t modeShift[11] = {0U, 2U, 4U, 6U, 0U, 2U, 4U, 0U, 2U, 4U, 6U};

//     taskENTER_CRITICAL();

//     gRobot.runSucceedFlag = (data[0] & 0x01U) != 0U;
//     gRobot.periodCntPC = ReadLe32(&data[10]);
//     HB.PC = 0U;

//     valve_num[7] = (uint8_t)((data[3] >> 0U) & 0x01U);
//     valve_num[4] = (uint8_t)((data[3] >> 1U) & 0x01U);
//     valve_num[9] = (uint8_t)((data[3] >> 2U) & 0x01U);
//     valve_num[8] = (uint8_t)((data[3] >> 3U) & 0x01U);
//     valve_num[13] = (uint8_t)((data[3] >> 4U) & 0x01U);
//     valve_num[14] = (uint8_t)((data[3] >> 5U) & 0x01U);
//     valve_num[11] = (uint8_t)((data[3] >> 6U) & 0x01U);
//     valve_num[0] = (uint8_t)((data[5] >> 0U) & 0x01U);
//     valve_num[5] = (uint8_t)((data[5] >> 1U) & 0x01U);

//     for (size_t i = 0U; i < 11U; ++i)
//     {
//         targets[i]->mode = (uint8_t)((data[modeByte[i]] >> modeShift[i]) & 0x03U);
//         const uint8_t base = floatOffsets[i];
//         targets[i]->pos = ReadFloatLe(&data[10U + (size_t)base * sizeof(float)]);
//         targets[i]->vel = ReadFloatLe(&data[10U + (size_t)(base + 1U) * sizeof(float)]);
//         if ((i == 5U) || (i == 6U))
//         {
//             targets[i]->pos *= 6.28318530718f;
//             targets[i]->vel *= 6.28318530718f;
//             continue;
//         }
//         targets[i]->tor = ReadFloatLe(&data[10U + (size_t)(base + 2U) * sizeof(float)]);
//         targets[i]->pos_kp = ReadFloatLe(&data[10U + (size_t)(base + 3U) * sizeof(float)]);
//         targets[i]->pos_kd = ReadFloatLe(&data[10U + (size_t)(base + 4U) * sizeof(float)]);
//         targets[i]->vel_kp = ReadFloatLe(&data[10U + (size_t)(base + 5U) * sizeof(float)]);
//         targets[i]->vel_ki = ReadFloatLe(&data[10U + (size_t)(base + 6U) * sizeof(float)]);
//         if (i < 4U)
//         {
//             targets[i]->pos_kp *= 60.0f;
//             targets[i]->pos_kd *= 0.1f;
//         }
//     }
//     wheel1Tar.clean = (ReadLe32(&data[10U + 68U * sizeof(uint32_t)]) != 0U);
//     wheel2Tar.clean = (ReadLe32(&data[10U + 69U * sizeof(uint32_t)]) != 0U);
//     wheel3Tar.clean = (ReadLe32(&data[10U + 70U * sizeof(uint32_t)]) != 0U);
//     wheel4Tar.clean = (ReadLe32(&data[10U + 71U * sizeof(uint32_t)]) != 0U);
//     taskEXIT_CRITICAL();
// }
// /*标准*/
// static void BuildFeedback(uint8_t *data)
// {
//     DriverMsgsSnapshot_t snapshot;
//     const driverMsg_t *motors[11];
//     uint8_t *heartbeats = data;
//     float feedback[43] = {0.0f};

//     memset(data, 0, APP_TX_BUSINESS_LENGTH);
//     User_Control_GetDriverMsgsSnapshot(&snapshot);
//     motors[0] = &snapshot.leg1Msg;
//     motors[1] = &snapshot.leg2Msg;
//     motors[2] = &snapshot.leg3Msg;
//     motors[3] = &snapshot.leg4Msg;
//     motors[4] = &snapshot.wheel1Msg;
//     motors[5] = &snapshot.wheel2Msg;
//     motors[6] = &snapshot.wheel3Msg;
//     motors[7] = &snapshot.wheel4Msg;
//     motors[8] = &snapshot.shoulderMsg;
//     motors[9] = &snapshot.elbowMsg;
//     motors[10] = &snapshot.wristMsg;

//     heartbeats[0] = HB.PC;
//     heartbeats[1] = HB.leg1;
//     heartbeats[2] = HB.leg2;
//     heartbeats[3] = HB.leg3;
//     heartbeats[4] = HB.leg4;
//     heartbeats[5] = HB.wheel1;
//     heartbeats[6] = HB.wheel2;
//     heartbeats[7] = HB.wheel3;
//     heartbeats[8] = HB.wheel4;
//     heartbeats[9] = HB.shoulder;
//     heartbeats[10] = HB.elbow;
//     heartbeats[11] = HB.wrist;
//     heartbeats[12] = ps_num[0];
//     heartbeats[13] = ps_num[1];
//     heartbeats[14] = ps_num[2];

//     heartbeats[16] = (uint8_t)(snapshot.leg1Msg.encoderErr | snapshot.leg1Msg.hardFault);
//     heartbeats[17] = (uint8_t)(snapshot.leg2Msg.encoderErr | snapshot.leg2Msg.hardFault);
//     heartbeats[18] = (uint8_t)(snapshot.leg3Msg.encoderErr | snapshot.leg3Msg.hardFault);
//     heartbeats[19] = (uint8_t)(snapshot.leg4Msg.encoderErr | snapshot.leg4Msg.hardFault);
//     heartbeats[20] = (uint8_t)(snapshot.wheel1Msg.encoderErr | snapshot.wheel1Msg.hardFault);
//     heartbeats[21] = (uint8_t)(snapshot.wheel2Msg.encoderErr | snapshot.wheel2Msg.hardFault);
//     heartbeats[22] = (uint8_t)(snapshot.wheel3Msg.encoderErr | snapshot.wheel3Msg.hardFault);
//     heartbeats[23] = (uint8_t)(snapshot.wheel4Msg.encoderErr | snapshot.wheel4Msg.hardFault);
//     heartbeats[24] = (uint8_t)(snapshot.shoulderMsg.encoderErr | snapshot.shoulderMsg.hardFault);
//     heartbeats[25] = snapshot.leg1Msg.enableState;
//     heartbeats[26] = snapshot.leg2Msg.enableState;
//     heartbeats[27] = snapshot.leg3Msg.enableState;
//     heartbeats[28] = snapshot.leg4Msg.enableState;

//     for (size_t i = 0U; i < 9U; ++i)
//     {
//         feedback[1U + i * 3U] = (float)motors[i]->pos;
//         feedback[2U + i * 3U] = (float)motors[i]->vel;
//         feedback[3U + i * 3U] = (float)motors[i]->currQ;
//     }
//     feedback[28] = (float)motors[9]->pos / (2.0f * PI);
//     feedback[29] = (float)motors[9]->vel / (2.0f * PI);
//     feedback[30] = (float)motors[10]->pos / (2.0f * PI);
//     feedback[31] = (float)motors[10]->vel / (2.0f * PI);

//     for (size_t i = 0U; i < 43U; ++i)
//     {
//         WriteFloatLe(&data[29U + i * sizeof(float)], feedback[i]);
//     }
// }
static void BuildFeedback(uint8_t *data)
{
    User_Control_GetDriverMsgsSnapshot(&driverMsgs);
    memset(data, 0, APP_TX_BUSINESS_LENGTH);

    // 心跳包
    data[0] = HB.PC;
    data[1] = HB.leg1;
    data[2] = HB.leg2;
    data[3] = HB.leg3;
    data[4] = HB.leg4;
    data[5] = HB.wheel1;
    data[6] = HB.wheel2;
    data[7] = HB.wheel3;
    data[8] = HB.wheel4;
    data[9] = HB.plate;
    data[10] = HB.slide;
    data[11] = HB.arm1;
    data[12] = HB.arm2;

    // data[13] = (ps_num[0] & 0x01) << 0 | (ps_num[1] & 0x01) << 1 |
    //         (ps_num[2] & 0x01) << 2 | (ps_num[3] & 0x01) << 3 |
    //         (ps_num[4] & 0x01) << 4 | (ps_num[5] & 0x01) << 5;

    data[14] = gRobot.reset_flag;
    // data[14] = 1;

    data[15] = leg1Msg.error;
    data[16] = leg2Msg.error;
    data[17] = leg3Msg.error;
    data[18] = leg4Msg.error;

    data[19] = plateMsg.error;
    data[20] = slideMsg.error;
    data[21] = arm1Msg.error;
    data[22] = arm2Msg.error;

    // data[23] = firstok;  // 哎其实没啥用，但也好吧
    TX_Data.data_float[1] = leg1Msg.pos;
    TX_Data.data_float[2] = leg1Msg.vel;
    TX_Data.data_float[3] = leg1Msg.currQ;

    TX_Data.data_float[4] = leg2Msg.pos;
    TX_Data.data_float[5] = leg2Msg.vel;
    TX_Data.data_float[6] = leg2Msg.currQ;

    TX_Data.data_float[7] = leg3Msg.pos;
    TX_Data.data_float[8] = leg3Msg.vel;
    TX_Data.data_float[9] = leg3Msg.currQ;

    TX_Data.data_float[10] = leg4Msg.pos;
    TX_Data.data_float[11] = leg4Msg.vel;
    TX_Data.data_float[12] = leg4Msg.currQ;

    TX_Data.data_float[13] = wheel1Msg.pos;
    TX_Data.data_float[14] = wheel1Msg.vel;
    TX_Data.data_float[15] = wheel1Msg.pos_cur;
    TX_Data.data_float[16] = wheel1Msg.vel_cur;

    TX_Data.data_float[17] = wheel2Msg.pos;
    TX_Data.data_float[18] = wheel2Msg.vel;
    TX_Data.data_float[19] = wheel2Msg.pos_cur;
    TX_Data.data_float[20] = wheel2Msg.vel_cur;

    TX_Data.data_float[21] = wheel3Msg.pos;
    TX_Data.data_float[22] = wheel3Msg.vel;
    TX_Data.data_float[23] = wheel3Msg.pos_cur;
    TX_Data.data_float[24] = wheel3Msg.vel_cur;

    TX_Data.data_float[25] = wheel4Msg.pos;
    TX_Data.data_float[26] = wheel4Msg.vel;
    TX_Data.data_float[27] = wheel4Msg.pos_cur;
    TX_Data.data_float[28] = wheel4Msg.vel_cur;

    TX_Data.data_float[29] = plateMsg.pos;
    TX_Data.data_float[30] = plateMsg.vel;
    TX_Data.data_float[31] = plateMsg.currQ;

    TX_Data.data_float[32] = slideMsg.pos;
    TX_Data.data_float[33] = slideMsg.vel;
    TX_Data.data_float[34] = slideMsg.currQ;

    TX_Data.data_float[35] = arm1Msg.pos;
    TX_Data.data_float[36] = arm1Msg.vel;
    TX_Data.data_float[37] = arm1Msg.currQ;

    TX_Data.data_float[38] = arm2Msg.pos;
    TX_Data.data_float[39] = arm2Msg.vel;
    TX_Data.data_float[40] = arm2Msg.currQ;
//31
	//联合体发送
	for(uint16_t i = (uint16_t)(2 + USB_TX_UINT8_NUM); i < (uint16_t)(USB_TX_LEN - 2); i++)
	{
		data[i] = (uint8_t)TX_Data.datac[i - (uint16_t)(2 + USB_TX_UINT8_NUM)];
	}
}
/* 根据应用层确认控制回复，只保留最新待回送请求。 */
void MainLoop(void)
{
    uint8_t txPayload[TCP_TX_LENGTH] = {0U};
    TCP_Stats snapshot;

    if (TCP_GetStats(&snapshot) != ERR_OK)
    {
        Error_Handler();
        return;
    }

    if ((snapshot.rxFrames != protocolState.lastRxFrames) &&
        (snapshot.lastRxValid != 0U))
    {
        const uint8_t *rxPayload = snapshot.lastRxPayload;
        uint16_t requestSeq = ReadLe16(&rxPayload[APP_SEQUENCE_OFFSET]);
        uint16_t ackSeq = ReadLe16(&rxPayload[APP_ACK_OFFSET]);

        protocolState.lastRxFrames = snapshot.rxFrames;
        if (requestSeq != 0U)
        {
            if ((protocolState.outstandingValid != 0U) &&
                (ackSeq == protocolState.outstandingSeq))
            {
                protocolState.outstandingValid = 0U;
            }

            /* 只保留最近收到的请求；之前尚未发送的请求被新请求覆盖。 */
            protocolState.pendingSeq = requestSeq;
            memcpy(protocolState.pendingData, &rxPayload[APP_RX_DATA_OFFSET], APP_RX_BUSINESS_LENGTH);
            DecodeCommand(protocolState.pendingData);
            protocolState.pendingValid = 1U;
        }
    }

    if (snapshot.disconnects != protocolState.lastDisconnects)
    {
        protocolState.lastDisconnects = snapshot.disconnects;
        if (protocolState.outstandingValid != 0U)
        {
            /* 连接断开时未确认的回复不再属于该 TCP 字节流；重连后重发最新待发值。 */
            if (protocolState.pendingValid == 0U)
            {
                protocolState.pendingSeq = protocolState.outstandingSeq;
                memcpy(protocolState.pendingData, protocolState.outstandingData,
                       APP_RX_BUSINESS_LENGTH);
                protocolState.pendingValid = 1U;
            }
            protocolState.outstandingValid = 0U;
        }
    }

    if ((snapshot.connected != 0U) &&
        (protocolState.outstandingValid == 0U) &&
        (protocolState.pendingValid != 0U))
    {
        WriteLe16(&txPayload[APP_SEQUENCE_OFFSET], protocolState.pendingSeq);
        /* bytes 2..3 are reserved and sent as zero */
        BuildFeedback(&txPayload[APP_TX_DATA_OFFSET]);

        if (TCP_SendTxDataOnce(txPayload, sizeof(txPayload)) != ERR_OK)
        {
            Error_Handler();
            return;
        }

        protocolState.outstandingSeq = protocolState.pendingSeq;
        memcpy(protocolState.outstandingData, protocolState.pendingData, APP_RX_BUSINESS_LENGTH);
        protocolState.outstandingValid = 1U;
        protocolState.pendingValid = 0U;
    }
}
