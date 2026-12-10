#ifndef USER_TASK_H
#define USER_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"
#include "user_FDCAN.h"

extern osThreadId_t user_task;
extern TaskHandle_t user_task_handle;
extern volatile bool firstok;

void User_Task_Init(void);
void User_Task(void *argument);
void hsvctrl(void);
void SetBeep(uint32_t time);
#ifdef __cplusplus
}
#endif

#endif /* USER_TASK_H */
