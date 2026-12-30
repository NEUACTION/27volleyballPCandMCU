#ifndef H723_ETHERNETIF_H
#define H723_ETHERNETIF_H

#include "lwip/err.h"
#include "lwip/netif.h"

#ifdef __cplusplus
extern "C" {
#endif

err_t ethernetif_init(struct netif *netif);
err_t ethernetif_start_input_task(struct netif *netif);
void ethernetif_input(void *argument);
void ethernetif_link_check_state(struct netif *netif);

extern volatile err_t ethernetif_last_error;

#ifdef __cplusplus
}
#endif

#endif
