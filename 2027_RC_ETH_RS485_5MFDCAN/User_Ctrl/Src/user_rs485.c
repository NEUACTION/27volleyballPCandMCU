#include "user_rs485.h"

#include "main.h"
#include "usart.h"

#define RS485_UART                    huart3
#define RS485_SLAVE_ADDRESS_MIN       (0x01U)
#define RS485_SLAVE_ADDRESS_MAX       (0x04U)
#define RS485_READ_INPUT_REGISTER     (0x04U)
#define RS485_WRITE_SINGLE_REGISTER   (0x06U)
#define RS485_DISTANCE_REGISTER       (0x0000U)
#define RS485_DISTANCE_REGISTER_COUNT (1U)
#define RS485_RESPONSE_SPEED_REGISTER (0x0000U)
#define RS485_DISTANCE_RESPONSE_LENGTH (7U)
#define RS485_WRITE_RESPONSE_LENGTH   (8U)
#define RS485_TX_TIMEOUT_MS           (20U)
#define RS485_RESPONSE_TIMEOUT_MS     (100U)
#define RS485_POLL_INTERVAL_MS        (5U)
#define RS485_RESPONSE_SPEED_VALUE    (15U)

#define RS485_EVENT_TX_DONE            (1UL << 0U)
#define RS485_EVENT_RX_DONE            (1UL << 1U)
#define RS485_EVENT_ERROR              (1UL << 2U)

static osThreadId_t s_rs485_task = NULL;
static TaskHandle_t volatile s_rs485_task_handle = NULL;
static uint16_t s_distance_mm[RS485_SLAVE_ADDRESS_MAX] = {0U};
static bool s_distance_valid[RS485_SLAVE_ADDRESS_MAX] = {false};
static HAL_StatusTypeDef s_last_status = HAL_ERROR;
static uint32_t s_error_count = 0U;
static uint8_t s_response[RS485_WRITE_RESPONSE_LENGTH];
static volatile uint16_t s_response_length = 0U;
static volatile HAL_StatusTypeDef s_async_status = HAL_OK;

char User_RS485_DebugString[USER_RS485_DEBUG_STRING_LENGTH] = "RS485: waiting";

static uint16_t User_RS485_Crc16(const uint8_t *data, uint16_t length)
{
	uint16_t crc = 0xFFFFU;

	for (uint16_t i = 0U; i < length; ++i)
	{
		crc ^= data[i];
		for (uint8_t bit = 0U; bit < 8U; ++bit)
		{
			if ((crc & 1U) != 0U)
			{
				crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
			}
			else
			{
				crc >>= 1U;
			}
		}
	}

	return crc;
}

static void User_RS485_NotifyFromISR(uint32_t event)
{
	if (s_rs485_task_handle == NULL)
	{
		return;
	}

	BaseType_t higher_priority_task_woken = pdFALSE;
	(void)xTaskNotifyFromISR(s_rs485_task_handle,
	                         event,
	                         eSetBits,
	                         &higher_priority_task_woken);
	portYIELD_FROM_ISR(higher_priority_task_woken);
}

static uint32_t User_RS485_WaitForEvent(uint32_t timeout_ms)
{
	uint32_t events = 0U;
	if (xTaskNotifyWait(0U,
	                    UINT32_MAX,
	                    &events,
	                    pdMS_TO_TICKS(timeout_ms)) != pdTRUE)
	{
		return 0U;
	}

	return events;
}

static void User_RS485_UpdateDebugString(HAL_StatusTypeDef status, uint16_t distance_mm)
{
	char message[USER_RS485_DEBUG_STRING_LENGTH];
	int written;
	if (status == HAL_OK)
	{
		written = snprintf(message,
		                   sizeof(message),
		                   "distance=%u mm",
		                   (unsigned int)distance_mm);
	}
	else
	{
		written = snprintf(message, sizeof(message), "status=%d", (int)status);
	}
	if ((written <= 0) || ((size_t)written >= sizeof(message)))
	{
		return;
	}

	taskENTER_CRITICAL();
	{
		memcpy(User_RS485_DebugString, message, (size_t)written + 1U);
	}
	taskEXIT_CRITICAL();
}

static HAL_StatusTypeDef User_RS485_Exchange(uint8_t *request,
	                                         uint16_t request_length,
	                                         uint16_t *response_length)
{
	if ((request == NULL) || (response_length == NULL))
	{
		return HAL_ERROR;
	}

	uint32_t stale_events = 0U;
	(void)xTaskNotifyWait(0U, UINT32_MAX, &stale_events, 0U);
	s_async_status = HAL_OK;
	s_response_length = 0U;
	memset(s_response, 0, sizeof(s_response));

	HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&RS485_UART, request, request_length);
	if (status != HAL_OK)
	{
		return status;
	}

	uint32_t events = User_RS485_WaitForEvent(RS485_TX_TIMEOUT_MS);
	if ((events & RS485_EVENT_ERROR) != 0U)
	{
		(void)HAL_UART_Abort(&RS485_UART);
		return (s_async_status != HAL_OK) ? s_async_status : HAL_ERROR;
	}
	if ((events & RS485_EVENT_TX_DONE) == 0U)
	{
		(void)HAL_UART_AbortTransmit(&RS485_UART);
		return HAL_TIMEOUT;
	}

	if ((events & RS485_EVENT_RX_DONE) == 0U)
	{
		events = User_RS485_WaitForEvent(RS485_RESPONSE_TIMEOUT_MS);
		if ((events & RS485_EVENT_ERROR) != 0U)
		{
			(void)HAL_UART_Abort(&RS485_UART);
			return (s_async_status != HAL_OK) ? s_async_status : HAL_ERROR;
		}
		if ((events & RS485_EVENT_RX_DONE) == 0U)
		{
			(void)HAL_UART_AbortReceive(&RS485_UART);
			return HAL_TIMEOUT;
		}
	}

	*response_length = s_response_length;
	return HAL_OK;
}

static HAL_StatusTypeDef User_RS485_SetResponseSpeed(uint8_t slave_address)
{
	uint8_t request[RS485_WRITE_RESPONSE_LENGTH];
	request[0] = slave_address;
	request[1] = RS485_WRITE_SINGLE_REGISTER;
	request[2] = (uint8_t)(RS485_RESPONSE_SPEED_REGISTER >> 8U);
	request[3] = (uint8_t)RS485_RESPONSE_SPEED_REGISTER;
	request[4] = (uint8_t)(RS485_RESPONSE_SPEED_VALUE >> 8U);
	request[5] = (uint8_t)RS485_RESPONSE_SPEED_VALUE;

	const uint16_t request_crc = User_RS485_Crc16(request, 6U);
	request[6] = (uint8_t)request_crc;
	request[7] = (uint8_t)(request_crc >> 8U);

	uint16_t response_length = 0U;
	HAL_StatusTypeDef status = User_RS485_Exchange(request, sizeof(request), &response_length);
	if (status != HAL_OK)
	{
		return status;
	}
	if ((response_length != RS485_WRITE_RESPONSE_LENGTH) ||
	    (memcmp(s_response, request, 6U) != 0))
	{
		return HAL_ERROR;
	}

	const uint16_t response_crc = User_RS485_Crc16(s_response, 6U);
	if ((s_response[6] != (uint8_t)response_crc) ||
	    (s_response[7] != (uint8_t)(response_crc >> 8U)))
	{
		return HAL_ERROR;
	}

	return HAL_OK;
}

static HAL_StatusTypeDef User_RS485_ReadDistance(uint8_t slave_address, uint16_t *distance_mm)
{
	if (distance_mm == NULL)
	{
		return HAL_ERROR;
	}

	uint8_t request[8];
	request[0] = slave_address;
	request[1] = RS485_READ_INPUT_REGISTER;
	request[2] = (uint8_t)(RS485_DISTANCE_REGISTER >> 8U);
	request[3] = (uint8_t)RS485_DISTANCE_REGISTER;
	request[4] = (uint8_t)(RS485_DISTANCE_REGISTER_COUNT >> 8U);
	request[5] = (uint8_t)RS485_DISTANCE_REGISTER_COUNT;

	const uint16_t request_crc = User_RS485_Crc16(request, 6U);
	request[6] = (uint8_t)request_crc;
	request[7] = (uint8_t)(request_crc >> 8U);

	uint16_t response_length = 0U;
	const HAL_StatusTypeDef status = User_RS485_Exchange(request, sizeof(request), &response_length);
	if (status != HAL_OK)
	{
		return status;
	}

	if ((response_length != RS485_DISTANCE_RESPONSE_LENGTH) ||
	    (s_response[0] != slave_address) ||
	    (s_response[1] != RS485_READ_INPUT_REGISTER) ||
	    (s_response[2] != 2U))
	{
		return HAL_ERROR;
	}

	const uint16_t response_crc = User_RS485_Crc16(s_response, 5U);
	if ((s_response[5] != (uint8_t)response_crc) ||
	    (s_response[6] != (uint8_t)(response_crc >> 8U)))
	{
		return HAL_ERROR;
	}

	*distance_mm = (uint16_t)(((uint16_t)s_response[3] << 8U) | s_response[4]);
	return HAL_OK;
}

static void User_RS485_Task(void *argument)
{
	(void)argument;
	s_rs485_task_handle = xTaskGetCurrentTaskHandle();

	for (uint8_t address = RS485_SLAVE_ADDRESS_MIN;
	     address <= RS485_SLAVE_ADDRESS_MAX;
	     ++address)
	{
		const HAL_StatusTypeDef status = User_RS485_SetResponseSpeed(address);
		if (status != HAL_OK)
		{
			taskENTER_CRITICAL();
			{
				s_error_count++;
			}
			taskEXIT_CRITICAL();
		}
	}

	TickType_t next_poll = xTaskGetTickCount();
	const TickType_t poll_period = pdMS_TO_TICKS(RS485_POLL_INTERVAL_MS);
	uint8_t current_address = RS485_SLAVE_ADDRESS_MIN;

	for (;;)
	{
		uint16_t distance_mm = 0U;
		const HAL_StatusTypeDef status =
		    User_RS485_ReadDistance(current_address, &distance_mm);

		taskENTER_CRITICAL();
		{
			s_last_status = status;
			const uint8_t address_index = (uint8_t)(current_address - RS485_SLAVE_ADDRESS_MIN);
			s_distance_valid[address_index] = (status == HAL_OK);
			if (status == HAL_OK)
			{
				s_distance_mm[address_index] = distance_mm;
			}
			else
			{
				s_error_count++;
			}
		}
		taskEXIT_CRITICAL();

		User_RS485_UpdateDebugString(status, distance_mm);

		if (++current_address > RS485_SLAVE_ADDRESS_MAX)
		{
			current_address = RS485_SLAVE_ADDRESS_MIN;
		}

		const TickType_t now = xTaskGetTickCount();
		if ((TickType_t)(now - next_poll) >= poll_period)
		{
			next_poll = now;
		}
		else
		{
			vTaskDelayUntil(&next_poll, poll_period);
		}
	}
}

void User_RS485_OnTxCompleteFromISR(void)
{
	/* Arm RX immediately so a fast sensor response is not missed. */
	const HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_IT(&RS485_UART,
	                                                              s_response,
	                                                              sizeof(s_response));
	if (status != HAL_OK)
	{
		s_async_status = status;
		User_RS485_NotifyFromISR(RS485_EVENT_ERROR);
		return;
	}

	User_RS485_NotifyFromISR(RS485_EVENT_TX_DONE);
}

void User_RS485_OnRxEventFromISR(uint16_t size)
{
	s_response_length = size;
	User_RS485_NotifyFromISR(RS485_EVENT_RX_DONE);
}

void User_RS485_OnErrorFromISR(void)
{
	s_async_status = HAL_ERROR;
	User_RS485_NotifyFromISR(RS485_EVENT_ERROR);
}

void User_RS485_Init(void)
{
	if (s_rs485_task != NULL)
	{
		return;
	}

	const osThreadAttr_t task_attributes = {
		.name = "rs485_laser",
		.stack_size = 2048U,
		.priority = osPriorityBelowNormal
	};
	s_rs485_task = osThreadNew(User_RS485_Task, NULL, &task_attributes);
	if (s_rs485_task == NULL)
	{
		Error_Handler();
	}
}

bool User_RS485_GetDistanceMmByAddress(uint8_t slave_address, uint16_t *distance_mm)
{
	if ((distance_mm == NULL) ||
	    (slave_address < RS485_SLAVE_ADDRESS_MIN) ||
	    (slave_address > RS485_SLAVE_ADDRESS_MAX))
	{
		return false;
	}

	taskENTER_CRITICAL();
	{
		const uint8_t address_index =
		    (uint8_t)(slave_address - RS485_SLAVE_ADDRESS_MIN);
		if (s_distance_valid[address_index])
		{
			*distance_mm = s_distance_mm[address_index];
		}
	}
	const uint8_t address_index =
	    (uint8_t)(slave_address - RS485_SLAVE_ADDRESS_MIN);
	const bool valid = s_distance_valid[address_index];
	taskEXIT_CRITICAL();

	return valid;
}

HAL_StatusTypeDef User_RS485_GetLastStatus(void)
{
	taskENTER_CRITICAL();
	const HAL_StatusTypeDef status = s_last_status;
	taskEXIT_CRITICAL();
	return status;
}

uint32_t User_RS485_GetErrorCount(void)
{
	taskENTER_CRITICAL();
	const uint32_t error_count = s_error_count;
	taskEXIT_CRITICAL();
	return error_count;
}
