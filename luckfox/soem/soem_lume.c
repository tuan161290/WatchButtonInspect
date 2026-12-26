/*
 * soem_esp.h on the Luckfox Lume: soem_esp_attach() names the interface the raw socket binds to
 * (app_core.c calls ecx_init(&ctx, "eth0"), the board's name for its only port), and the frame
 * counters for the EtherCAT monitor.
 *
 * This software is dual-licensed under GPLv3 and a commercial
 * license. See firmware/components/soem/SOEM/LICENSE.md for full license information.
 */

#include <stdatomic.h>
#include <string.h>
#include "esp_log.h"
#include "soem_esp.h"
#include "soem_lume.h"

static const char *TAG = "soem_lume";

static char s_ifname[32];
static atomic_uint s_tx, s_tx_err, s_rx;

esp_err_t soem_esp_attach(esp_eth_handle_t eth)
{
    if (eth == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    strncpy(s_ifname, lume_eth_ifname(eth), sizeof(s_ifname) - 1);
    ESP_LOGI(TAG, "EtherCAT on %s (raw socket, EtherType 0x88A4)", s_ifname);
    return ESP_OK;
}

void soem_esp_detach(void)
{
    s_ifname[0] = 0;
}

const char *soem_lume_ifname(const char *fallback)
{
    return s_ifname[0] ? s_ifname : fallback;
}

void soem_lume_count_tx(bool ok)
{
    atomic_fetch_add_explicit(ok ? &s_tx : &s_tx_err, 1, memory_order_relaxed);
}

void soem_lume_count_rx(int bytes)
{
    if (bytes > 0) {
        atomic_fetch_add_explicit(&s_rx, 1, memory_order_relaxed);
    }
}

void soem_esp_get_stats(soem_esp_stats_t *out)
{
    memset(out, 0, sizeof(*out));
    out->tx_frames = atomic_load_explicit(&s_tx, memory_order_relaxed);
    out->tx_errors = atomic_load_explicit(&s_tx_err, memory_order_relaxed);
    out->rx_frames = atomic_load_explicit(&s_rx, memory_order_relaxed);
    /* the kernel filters by EtherType and drops on its own: rx_dropped and rx_non_ecat stay 0 */
}
