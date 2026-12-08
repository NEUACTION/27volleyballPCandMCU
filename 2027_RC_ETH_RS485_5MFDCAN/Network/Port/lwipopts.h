#ifndef H723_LWIPOPTS_H
#define H723_LWIPOPTS_H

#include "cmsis_os2.h"

#define NO_SYS                         0
#define SYS_LIGHTWEIGHT_PROT           1
#define MEM_ALIGNMENT                  4
#define MEM_SIZE                       (16U * 1024U)

#define LWIP_NETCONN                   1
#define LWIP_SOCKET                    0
#define LWIP_NETIF_API                 1
#define LWIP_NETIF_LINK_CALLBACK       1
#define LWIP_SUPPORT_CUSTOM_PBUF       1
#define LWIP_TCPIP_CORE_LOCKING        0
#define LWIP_COMPAT_MUTEX              0

#define LWIP_IPV4                      1
#define LWIP_IPV6                      0
#define LWIP_ARP                       1
#define LWIP_ETHERNET                  1
#define LWIP_ICMP                      1
#define LWIP_TCP                       1
#define LWIP_UDP                       1
#define LWIP_DHCP                      0
#define LWIP_AUTOIP                    0
#define LWIP_DNS                       0
#define LWIP_TIMERS                    1

#define TCP_MSS                        1460
#define TCP_WND                        (4U * TCP_MSS)
#define TCP_SND_BUF                    (4U * TCP_MSS)
#define TCP_SND_QUEUELEN               24
#define TCP_QUEUE_OOSEQ                0
#define TCP_LISTEN_BACKLOG             1

#define PBUF_POOL_SIZE                 8
#define MEMP_NUM_PBUF                  16
#define MEMP_NUM_RAW_PCB               4
#define MEMP_NUM_UDP_PCB               4
#define MEMP_NUM_TCP_PCB               8
#define MEMP_NUM_TCP_PCB_LISTEN        2
#define MEMP_NUM_TCP_SEG               32
#define MEMP_NUM_NETBUF                8
#define MEMP_NUM_NETCONN               8
#define MEMP_NUM_TCPIP_MSG_API         16
#define MEMP_NUM_TCPIP_MSG_INPKT       16

#define TCPIP_THREAD_STACKSIZE         2048
#define TCPIP_THREAD_PRIO              osPriorityNormal
#define TCPIP_MBOX_SIZE                 16
#define DEFAULT_THREAD_STACKSIZE       1024
#define DEFAULT_THREAD_PRIO             osPriorityNormal
#define DEFAULT_TCP_RECVMBOX_SIZE      8
#define DEFAULT_ACCEPTMBOX_SIZE        4
#define DEFAULT_UDP_RECVMBOX_SIZE      4
#define RECV_BUFSIZE_DEFAULT           0xFFFF

#define LWIP_STATS                     0
#define MEM_STATS                      0
#define MEMP_STATS                     0
#define SYS_STATS                      0

#define CHECKSUM_GEN_IP                1
#define CHECKSUM_GEN_UDP               1
#define CHECKSUM_GEN_TCP               1
#define CHECKSUM_GEN_ICMP              1
#define CHECKSUM_CHECK_IP              1
#define CHECKSUM_CHECK_UDP             1
#define CHECKSUM_CHECK_TCP             1
#define CHECKSUM_CHECK_ICMP            1

#endif
