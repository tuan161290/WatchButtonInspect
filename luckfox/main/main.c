/*
 * Watch button inspection machine on the Luckfox Lume: firmware/main/main.c's app_main() as a Linux process
 * (luckfox/rootfs/S90ehmi starts it at boot).
 *
 * Before it: memory locked (no page faults in the EtherCAT cycle), SIGPIPE ignored (the console FIFO), stdout
 * line-buffered for the log file. After it the main thread only waits.
 */

#define _GNU_SOURCE
#include <signal.h>
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "vnc_lume.h"

static const char *TAG = "lume";

void app_main(void); /* firmware/main/main.c */

int main(void)
{
    (void)esp_timer_get_time(); /* time zero of the log and esp_timer_get_time() */
    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGPIPE, SIG_IGN);
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        ESP_LOGW(TAG, "mlockall failed (not root?): the EtherCAT cycle may stall on page faults");
    }
    ESP_LOGI(TAG, "Phone button inspection, Luckfox Lume, " LUME_PANEL_NAME);
    app_main();
    lume_vnc_start();
    for (;;) {
        pause();
    }
}
