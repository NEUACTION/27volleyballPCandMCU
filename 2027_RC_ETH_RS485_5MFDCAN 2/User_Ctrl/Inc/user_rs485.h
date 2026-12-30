#ifndef USER_RS485_H
#define USER_RS485_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"

#define USER_RS485_DEBUG_STRING_LENGTH 96U

extern char User_RS485_DebugString[USER_RS485_DEBUG_STRING_LENGTH];

void User_RS485_Init(void);
bool User_RS485_GetDistanceMmByAddress(uint8_t slave_address, uint16_t *distance_mm);
HAL_StatusTypeDef User_RS485_GetLastStatus(void);
uint32_t User_RS485_GetErrorCount(void);

/* Called by the shared HAL UART callbacks for USART3. */
void User_RS485_OnTxCompleteFromISR(void);
void User_RS485_OnRxEventFromISR(uint16_t size);
void User_RS485_OnErrorFromISR(void);

#ifdef __cplusplus
}
#endif

#endif
