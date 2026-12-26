/* The EtherCAT port is a Linux network interface (raw socket, luckfox/soem/nicdrv.c). The handle
 * carries its name; luckfox/board/board_eth_lume.c makes it. */
#pragma once
#include "esp_err.h"
typedef struct lume_eth *esp_eth_handle_t;
/** Bring the interface up (IFF_UP), like starting the EMAC. */
esp_err_t esp_eth_start(esp_eth_handle_t eth);
esp_err_t esp_eth_stop(esp_eth_handle_t eth);
/** Interface name of the handle ("eth1"). */
const char *lume_eth_ifname(esp_eth_handle_t eth);
