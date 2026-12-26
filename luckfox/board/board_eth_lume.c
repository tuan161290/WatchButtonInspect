/*
 * EtherCAT port of the Luckfox Lume: a Linux network interface (LUME_ECAT_IFNAME, env EHMI_ECAT_IF),
 * opened by SOEM as a raw socket (luckfox/soem/nicdrv.c). Implements board_eth.h for app_core.c.
 * Link state, speed and duplex come from sysfs.
 *
 * The interface must carry no IP traffic of its own: give it no address and no DHCP client
 * (docs/LUCKFOX_LUME.md). Frames of other EtherTypes do not disturb SOEM (the socket takes 0x88A4 only).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <net/if.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include "board_eth.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lume_port.h"

static const char *TAG = "eth";

struct lume_eth {
    char ifname[IFNAMSIZ];
};

static struct lume_eth s_eth;

static bool sys_net(const char *file, char *buf, size_t len)
{
    char p[96];
    snprintf(p, sizeof(p), "/sys/class/net/%s/%s", s_eth.ifname, file);
    return lume_read_text(p, buf, len);
}

esp_err_t board_eth_init(uint32_t rx_task_prio, esp_eth_handle_t *out_eth)
{
    (void)rx_task_prio; /* the kernel receives the frames */
    snprintf(s_eth.ifname, sizeof(s_eth.ifname), "%s", lume_env("EHMI_ECAT_IF", LUME_ECAT_IFNAME));
    char t[32];
    if (!sys_net("address", t, sizeof(t))) {
        ESP_LOGE(TAG, "no network interface %s (set EHMI_ECAT_IF)", s_eth.ifname);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "EtherCAT port %s (MAC %s)", s_eth.ifname, t);
    *out_eth = &s_eth;
    return ESP_OK;
}

const char *lume_eth_ifname(esp_eth_handle_t eth)
{
    return eth->ifname;
}

static esp_err_t set_up(esp_eth_handle_t eth, bool up)
{
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        return ESP_FAIL;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", eth->ifname);
    esp_err_t err = ESP_FAIL;
    if (ioctl(fd, SIOCGIFFLAGS, &ifr) == 0) {
        ifr.ifr_flags = (short)(up ? (ifr.ifr_flags | IFF_UP) : (ifr.ifr_flags & ~IFF_UP));
        if (ioctl(fd, SIOCSIFFLAGS, &ifr) == 0) {
            err = ESP_OK;
        }
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: cannot set %s: %s (run as root)", eth->ifname, up ? "up" : "down", strerror(errno));
    }
    close(fd);
    return err;
}

esp_err_t esp_eth_start(esp_eth_handle_t eth)
{
    return set_up(eth, true);
}

esp_err_t esp_eth_stop(esp_eth_handle_t eth)
{
    return set_up(eth, false);
}

bool board_eth_link_is_up(void)
{
    char t[8];
    return s_eth.ifname[0] && sys_net("carrier", t, sizeof(t)) && t[0] == '1';
}

esp_err_t board_eth_wait_link(esp_eth_handle_t eth, uint32_t timeout_ms, bool *full_100m)
{
    (void)eth;
    for (uint32_t waited = 0;; waited += 100) {
        if (board_eth_link_is_up()) {
            char speed[16] = "", duplex[16] = "";
            sys_net("speed", speed, sizeof(speed));
            sys_net("duplex", duplex, sizeof(duplex));
            *full_100m = atoi(speed) == 100 && strcmp(duplex, "full") == 0;
            ESP_LOGI(TAG, "%s link up, %s Mbit/s %s duplex", s_eth.ifname, speed, duplex);
            return ESP_OK;
        }
        if (waited >= timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
