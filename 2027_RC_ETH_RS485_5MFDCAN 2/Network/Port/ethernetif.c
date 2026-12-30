#include "ethernetif.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cmsis_os2.h"
#include "eth.h"
#include "lwip/etharp.h"
#include "lwip/memp.h"
#include "lwip/netifapi.h"
#include "lwip/pbuf.h"
#include "lwip/timeouts.h"
#include "lwipopts.h"

#define ETH_RX_BUFFER_SIZE       1536U
#define ETH_RX_BUFFER_COUNT      12U
#define ETH_PHY_REG_BMCR         0U
#define ETH_PHY_REG_BMSR         1U
#define ETH_PHY_REG_ID1          2U
#define ETH_PHY_REG_ID2          3U
#define ETH_PHY_REG_ADVERTISE    4U
#define ETH_PHY_REG_PARTNER      5U
#define ETH_PHY_BMSR_LINK        0x0004U
#define ETH_PHY_BMSR_AN_COMPLETE 0x0020U
#define ETH_PHY_BMCR_AN_ENABLE   0x1000U
#define ETH_PHY_BMCR_AN_RESTART  0x0200U
#define ETH_PHY_AN_100_FULL      0x0100U
#define ETH_PHY_AN_100_HALF      0x0080U
#define ETH_PHY_AN_10_FULL       0x0040U
#define ETH_PHY_AN_10_HALF       0x0020U
#define ETH_DMA_TRANSMIT_TIMEOUT 20U
#define ETH_INPUT_TASK_STACK     2048U
#define ETH_LINK_CHECK_PERIOD_MS 100U

typedef struct
{
  struct pbuf_custom pbuf_custom;
  uint8_t buff[(ETH_RX_BUFFER_SIZE + 31U) & ~31U] __ALIGNED(32);
} RxBuff_t;

typedef enum
{
  PHY_LINK_DOWN = 0,
  PHY_LINK_10_HALF,
  PHY_LINK_10_FULL,
  PHY_LINK_100_HALF,
  PHY_LINK_100_FULL
} PhyLinkState;

LWIP_MEMPOOL_DECLARE(RX_POOL, ETH_RX_BUFFER_COUNT, sizeof(RxBuff_t),
                     "Ethernet zero-copy RX pool");

#if defined(__GNUC__)
__attribute__((section(".ram_d2"), aligned(32)))
#endif
extern u8_t memp_memory_RX_POOL_base[];

static uint32_t phyAddress = 32U;
static PhyLinkState activeLinkState = PHY_LINK_DOWN;
static osThreadId_t inputTaskHandle;

volatile err_t ethernetif_last_error = ERR_OK;

static void pbuf_free_custom(struct pbuf *p)
{
  struct pbuf_custom *custom = (struct pbuf_custom *)p;
  LWIP_MEMPOOL_FREE(RX_POOL, custom);
}

void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
  struct pbuf_custom *custom = LWIP_MEMPOOL_ALLOC(RX_POOL);

  if (custom == NULL)
  {
    *buff = NULL;
    return;
  }

  *buff = (uint8_t *)custom + offsetof(RxBuff_t, buff);
  custom->custom_free_function = pbuf_free_custom;
  (void)pbuf_alloced_custom(PBUF_RAW, 0U, PBUF_REF, custom, *buff,
                            ETH_RX_BUFFER_SIZE);
}

void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd, uint8_t *buff,
                            uint16_t length)
{
  struct pbuf **packetStart = (struct pbuf **)pStart;
  struct pbuf **packetEnd = (struct pbuf **)pEnd;
  struct pbuf *p = (struct pbuf *)(buff - offsetof(RxBuff_t, buff));

  p->next = NULL;
  p->tot_len = length;
  p->len = length;

  if (*packetStart == NULL)
  {
    *packetStart = p;
  }
  else
  {
    (*packetEnd)->next = p;
  }
  *packetEnd = p;

  for (p = *packetStart; p != NULL; p = p->next)
  {
    p->tot_len += length;
  }

  uintptr_t start = (uintptr_t)buff & ~((uintptr_t)31U);
  uintptr_t end = ((uintptr_t)buff + length + 31U) & ~((uintptr_t)31U);
  SCB_InvalidateDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
}

void HAL_ETH_TxFreeCallback(uint32_t *buff)
{
  pbuf_free((struct pbuf *)buff);
}

static err_t PHY_Read(uint32_t reg, uint32_t *value)
{
  if (HAL_ETH_ReadPHYRegister(&heth, phyAddress, reg, value) != HAL_OK)
  {
    ethernetif_last_error = ERR_IF;
    return ERR_IF;
  }
  return ERR_OK;
}

static err_t PHY_FindAndStartAutonegotiation(void)
{
  uint32_t id1;
  uint32_t id2;
  uint32_t control;

  for (phyAddress = 0U; phyAddress < 32U; ++phyAddress)
  {
    if ((HAL_ETH_ReadPHYRegister(&heth, phyAddress, ETH_PHY_REG_ID1, &id1) == HAL_OK) &&
        (HAL_ETH_ReadPHYRegister(&heth, phyAddress, ETH_PHY_REG_ID2, &id2) == HAL_OK) &&
        !((id1 == 0U) && (id2 == 0U)) &&
        !((id1 == 0xFFFFU) && (id2 == 0xFFFFU)))
    {
      if ((HAL_ETH_ReadPHYRegister(&heth, phyAddress, ETH_PHY_REG_BMCR,
                                   &control) != HAL_OK) ||
          (HAL_ETH_WritePHYRegister(&heth, phyAddress, ETH_PHY_REG_BMCR,
                                    control | ETH_PHY_BMCR_AN_ENABLE |
                                    ETH_PHY_BMCR_AN_RESTART) != HAL_OK))
      {
        ethernetif_last_error = ERR_IF;
        return ERR_IF;
      }
      return ERR_OK;
    }
  }

  ethernetif_last_error = ERR_IF;
  return ERR_IF;
}

static PhyLinkState PHY_GetNegotiatedLink(void)
{
  uint32_t status;
  uint32_t advertise;
  uint32_t partner;
  uint32_t ignored;
  uint32_t common;

  if ((PHY_Read(ETH_PHY_REG_BMSR, &ignored) != ERR_OK) ||
      (PHY_Read(ETH_PHY_REG_BMSR, &status) != ERR_OK))
  {
    return PHY_LINK_DOWN;
  }
  if ((status & ETH_PHY_BMSR_LINK) == 0U)
  {
    ethernetif_last_error = ERR_OK;
    return PHY_LINK_DOWN;
  }
  if ((status & ETH_PHY_BMSR_AN_COMPLETE) == 0U)
  {
    ethernetif_last_error = ERR_OK;
    return PHY_LINK_DOWN;
  }
  if ((PHY_Read(ETH_PHY_REG_ADVERTISE, &advertise) != ERR_OK) ||
      (PHY_Read(ETH_PHY_REG_PARTNER, &partner) != ERR_OK))
  {
    return PHY_LINK_DOWN;
  }

  ethernetif_last_error = ERR_OK;
  common = advertise & partner;
  if ((common & ETH_PHY_AN_100_FULL) != 0U)
  {
    return PHY_LINK_100_FULL;
  }
  if ((common & ETH_PHY_AN_100_HALF) != 0U)
  {
    return PHY_LINK_100_HALF;
  }
  if ((common & ETH_PHY_AN_10_FULL) != 0U)
  {
    return PHY_LINK_10_FULL;
  }
  if ((common & ETH_PHY_AN_10_HALF) != 0U)
  {
    return PHY_LINK_10_HALF;
  }
  return PHY_LINK_DOWN;
}

void ethernetif_link_check_state(struct netif *netif)
{
  PhyLinkState linkState = PHY_GetNegotiatedLink();
  ETH_MACConfigTypeDef macConfig = {0};
  uint32_t speed;
  uint32_t duplex;

  if (linkState == activeLinkState)
  {
    return;
  }

  if (linkState == PHY_LINK_DOWN)
  {
    if (HAL_ETH_GetState(&heth) == HAL_ETH_STATE_STARTED)
    {
      if (HAL_ETH_Stop(&heth) != HAL_OK)
      {
        ethernetif_last_error = ERR_IF;
        return;
      }
    }
    if (netifapi_netif_set_link_down(netif) != ERR_OK)
    {
      ethernetif_last_error = ERR_IF;
      return;
    }
    activeLinkState = PHY_LINK_DOWN;
    return;
  }

  speed = ((linkState == PHY_LINK_100_HALF) ||
           (linkState == PHY_LINK_100_FULL)) ? ETH_SPEED_100M : ETH_SPEED_10M;
  duplex = ((linkState == PHY_LINK_10_FULL) ||
            (linkState == PHY_LINK_100_FULL)) ? ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;

  if (HAL_ETH_GetMACConfig(&heth, &macConfig) != HAL_OK)
  {
    ethernetif_last_error = ERR_IF;
    return;
  }
  macConfig.Speed = speed;
  macConfig.DuplexMode = duplex;
  if ((HAL_ETH_SetMACConfig(&heth, &macConfig) != HAL_OK) ||
      (HAL_ETH_Start(&heth) != HAL_OK))
  {
    ethernetif_last_error = ERR_IF;
    return;
  }

  if (netifapi_netif_set_link_up(netif) != ERR_OK)
  {
    ethernetif_last_error = ERR_IF;
    (void)HAL_ETH_Stop(&heth);
    return;
  }
  ethernetif_last_error = ERR_OK;
  activeLinkState = linkState;
}

static void clean_tx_buffer(const void *buffer, uint16_t length)
{
  uintptr_t start = (uintptr_t)buffer & ~((uintptr_t)31U);
  uintptr_t end = ((uintptr_t)buffer + length + 31U) & ~((uintptr_t)31U);
  SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
}

static err_t low_level_output(struct netif *netif, struct pbuf *p)
{
  ETH_BufferTypeDef txBuffers[ETH_TX_DESC_CNT] = {0};
  ETH_TxPacketConfigTypeDef txConfig = {0};
  struct pbuf *segment;
  uint32_t count = 0U;

  (void)netif;
  if (HAL_ETH_GetState(&heth) != HAL_ETH_STATE_STARTED)
  {
    return ERR_IF;
  }

  for (segment = p; segment != NULL; segment = segment->next)
  {
    if (count >= ETH_TX_DESC_CNT)
    {
      return ERR_IF;
    }
    clean_tx_buffer(segment->payload, segment->len);
    txBuffers[count].buffer = segment->payload;
    txBuffers[count].len = segment->len;
    if (count > 0U)
    {
      txBuffers[count - 1U].next = &txBuffers[count];
    }
    ++count;
  }

  txConfig.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
  txConfig.ChecksumCtrl = ETH_CHECKSUM_DISABLE;
  txConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  txConfig.Length = p->tot_len;
  txConfig.TxBuffer = txBuffers;
  txConfig.pData = p;

  if (HAL_ETH_Transmit(&heth, &txConfig, ETH_DMA_TRANSMIT_TIMEOUT) != HAL_OK)
  {
    ethernetif_last_error = ERR_IF;
    return ERR_IF;
  }
  return ERR_OK;
}

static err_t low_level_init(struct netif *netif)
{
  if (HAL_ETH_GetState(&heth) != HAL_ETH_STATE_READY)
  {
    ethernetif_last_error = ERR_IF;
    return ERR_IF;
  }

  LWIP_MEMPOOL_INIT(RX_POOL);

  if ((HAL_ETH_RegisterRxAllocateCallback(&heth, HAL_ETH_RxAllocateCallback) != HAL_OK) ||
      (HAL_ETH_RegisterRxLinkCallback(&heth, HAL_ETH_RxLinkCallback) != HAL_OK) ||
      (HAL_ETH_RegisterTxFreeCallback(&heth, HAL_ETH_TxFreeCallback) != HAL_OK) ||
      (PHY_FindAndStartAutonegotiation() != ERR_OK))
  {
    ethernetif_last_error = ERR_IF;
    return ERR_IF;
  }

  memcpy(netif->hwaddr, heth.Init.MACAddr, ETH_HWADDR_LEN);
  netif->hwaddr_len = ETH_HWADDR_LEN;
  netif->mtu = 1500U;
  netif->flags |= NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP;
  netif->name[0] = 's';
  netif->name[1] = 't';
  netif->output = etharp_output;
  netif->linkoutput = low_level_output;

  ethernetif_last_error = ERR_OK;
  return ERR_OK;
}

err_t ethernetif_init(struct netif *netif)
{
  if (netif == NULL)
  {
    return ERR_ARG;
  }
  return low_level_init(netif);
}

err_t ethernetif_start_input_task(struct netif *netif)
{
  const osThreadAttr_t attributes =
  {
    .name = "ethInput",
    .stack_size = ETH_INPUT_TASK_STACK,
    .priority = osPriorityAboveNormal
  };

  if ((netif == NULL) || (inputTaskHandle != NULL))
  {
    return ERR_ARG;
  }

  inputTaskHandle = osThreadNew(ethernetif_input, netif, &attributes);
  if (inputTaskHandle == NULL)
  {
    ethernetif_last_error = ERR_MEM;
    return ERR_MEM;
  }
  return ERR_OK;
}

void ethernetif_input(void *argument)
{
  struct netif *netif = (struct netif *)argument;
  uint32_t lastLinkCheck = osKernelGetTickCount();

  for (;;)
  {
    struct pbuf *packet = NULL;

    if (HAL_ETH_GetState(&heth) == HAL_ETH_STATE_STARTED)
    {
      (void)HAL_ETH_ReleaseTxPacket(&heth);
      while ((HAL_ETH_ReadData(&heth, (void **)&packet) == HAL_OK) &&
             (packet != NULL))
      {
        if (netif->input(packet, netif) != ERR_OK)
        {
          pbuf_free(packet);
        }
        packet = NULL;
      }
    }

    uint32_t now = osKernelGetTickCount();
    if ((uint32_t)(now - lastLinkCheck) >= ETH_LINK_CHECK_PERIOD_MS)
    {
      ethernetif_link_check_state(netif);
      lastLinkCheck = now;
    }
    osDelay(1U);
  }
}
