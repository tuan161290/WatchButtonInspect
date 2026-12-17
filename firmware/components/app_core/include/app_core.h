/*
 * Application core shared by every app in firmware/apps: machine data (machine_store, alarms),
 * the LVGL HMI, the EtherCAT master (topology Scan -> Accept -> Save, OP with
 * cyclic process data on core 1, slave recovery, axes, IO and SDO jobs), the alarm supervisor,
 * and the serial console (this machine's copy: no Wi-Fi, no clock).
 *
 * The General App (apps/general) is this and nothing else. A machine app starts as a copy of it
 * (docs/SETUP.md) and adds its own code after app_core_start().
 */

#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start everything, in the order internal RAM needs (the HMI's draw buffer first, then the
 * EtherCAT tasks). Call once from app_main(); returns when the tasks run.
 */
void app_core_start(void);

/**
 * Before a flash erase: true when the bus exchanges no process data (not in SAFE-OP or OP); then a
 * bring-up to SAFE-OP waits until app_flash_erase_end(). An erase stalls both cores for tens of ms,
 * longer than the drives' watchdog allows in SAFE-OP and OP. Not from the EtherCAT core.
 */
bool app_flash_erase_begin(void);
void app_flash_erase_end(void);
/** The bus exchanges process data (SAFE-OP or OP): flash writes should pause between pages. */
bool app_bus_pdo(void);

#ifdef __cplusplus
}
#endif
