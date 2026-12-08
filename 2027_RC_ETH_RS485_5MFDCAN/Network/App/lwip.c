#include "lwip.h"

#include "ethernetif.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"
#include "lwip/tcpip.h"
#include "main.h"
#include "network_config.h"

static struct netif gnetif;

static void LWIP_InitComplete(void *argument)
{
  ip4_addr_t ipaddr;
  ip4_addr_t netmask;
  ip4_addr_t gateway;

  (void)argument;

  if ((ip4addr_aton(NETWORK_IP_ADDRESS, &ipaddr) == 0) ||
      (ip4addr_aton(NETWORK_NETMASK_ADDRESS, &netmask) == 0) ||
      (ip4addr_aton(NETWORK_GATEWAY_ADDRESS, &gateway) == 0))
  {
    Error_Handler();
    return;
  }

  if (netif_add(&gnetif, &ipaddr, &netmask, &gateway, NULL,
                ethernetif_init, tcpip_input) == NULL)
  {
    Error_Handler();
    return;
  }

  netif_set_default(&gnetif);
  netif_set_up(&gnetif);

  if (ethernetif_start_input_task(&gnetif) != ERR_OK)
  {
    Error_Handler();
  }
}

void MX_LWIP_Init(void)
{
  tcpip_init(LWIP_InitComplete, NULL);
}
