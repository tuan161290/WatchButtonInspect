/*
 * The machine's screen on a PC in the LAN (vnc_lume.c): a VNC server for TightVNC Viewer and others.
 * What a viewer may not do is in luckfox/hmi/hmi_remote_lume.c.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Start the server thread and the console command 'vnc'. After hmi_start(). */
void lume_vnc_start(void);

/** LVGL thread, every touch read: `x`, `y`, `pressed` hold the machine's own touch and get the viewer's mouse if
 *  the machine is not being touched. The person at the machine always goes first. */
void lume_vnc_touch(int32_t *x, int32_t *y, bool *pressed);

/** In the LVGL thread, while the last press on the screen was a viewer's: the number of that press, not 0. What
 *  runs now was asked for by the viewer. 0: by somebody at the machine, or this is another thread. */
uint32_t lume_vnc_remote_press(void);

/** IPv4 address of the viewer connected (network byte order), 0: none. Any thread. */
uint32_t lume_vnc_peer(void);
/** Number of the connection there is now, another one each time a viewer connects; 0: none. Any thread. */
uint32_t lume_vnc_session(void);
/** The server is on (not switched off on the console). Any thread. */
bool lume_vnc_on(void);
/** LAN interface of the server, "eth0". */
const char *lume_vnc_ifname(void);
/** Its IPv4 address (network byte order), 0: none (no cable, no DHCP server). */
uint32_t lume_vnc_address(void);

/** VNC password check: `response` is the 16-byte `challenge` encrypted with `password` (vnc_auth_lume.c). */
bool lume_vnc_auth_ok(const char *password, const uint8_t challenge[16], const uint8_t response[16]);

/** The badge "Remote: <address>" and the lock (hmi_remote_lume.c). */
void hmi_remote_start(void);

#ifdef __cplusplus
}
#endif
