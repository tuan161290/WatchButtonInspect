/* remote_test.sh only: /dev/fb0 as a file, the touch as a FIFO, two servos that are always there, and a print ("REAL ...")
 * of every command that gets through the lock of the remote screen; none of them is carried out.
 * The emergency stop is pressed while /run/emg exists. */
#include <linux/fb.h>
#include <linux/input.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "ecat_axis.h"
#include "hmi_internal.h"
#include "inspect.h"
#include "panel.h"
int __real_ioctl(int fd, unsigned long r, ...);
static struct fb_var_screeninfo V;
int __wrap_ioctl(int fd, unsigned long r, ...)
{
    va_list a; va_start(a, r); void *p = va_arg(a, void *); va_end(a);
    if (((r >> 8) & 0xff) == 'E') {
        const unsigned nr = r & 0xff, len = (r >> 16) & 0x3fff;
        if (nr == 0x06) { snprintf(p, len, "fake touch"); return 0; }
        if (nr == 0x20 + EV_ABS) { memset(p, 0, len); unsigned long *b = p; const int n = 8 * sizeof(long);
            b[ABS_MT_POSITION_X / n] |= 1ul << (ABS_MT_POSITION_X % n); b[ABS_MT_POSITION_Y / n] |= 1ul << (ABS_MT_POSITION_Y % n); return 0; }
        if (nr == 0x40 + ABS_MT_POSITION_X || nr == 0x40 + ABS_MT_POSITION_Y) { struct input_absinfo *i = p; memset(i, 0, sizeof *i);
            i->maximum = nr == 0x40 + ABS_MT_POSITION_X ? 719 : 1279; return 0; }
        return 0;
    }
    if (((r >> 8) & 0xff) != 'F') return __real_ioctl(fd, r, p);
    if (!V.xres) { V.xres = V.xres_virtual = 720; V.yres = 1280; V.yres_virtual = 2560; V.bits_per_pixel = 32;
        V.red.offset = 16; V.red.length = 8; V.green.offset = 8; V.green.length = 8; V.blue.length = 8;
        V.transp.offset = 24; V.transp.length = 8; }
    if (r == FBIOGET_VSCREENINFO) memcpy(p, &V, sizeof V);
    else if (r == FBIOPUT_VSCREENINFO) memcpy(&V, p, sizeof V);
    else if (r == FBIOGET_FSCREENINFO) { struct fb_fix_screeninfo *f = p; memset(f, 0, sizeof *f);
        f->line_length = 720 * 4; f->smem_len = 720 * 4 * 2560; f->ypanstep = 1; }
    else if (r == FBIOPAN_DISPLAY) V.yoffset = ((struct fb_var_screeninfo *)p)->yoffset;
    return 0;
}
void __wrap_ecat_axes_read(ecat_axes_status_t *o)
{
    memset(o, 0, sizeof *o);
    o->in_op = o->bus_ok = true; o->n_axes = 2;
        for (int i = 0; i < 2; i++) { ecat_axis_status_t *a = &o->axis[i];
        snprintf(a->name, sizeof a->name, "%s", i ? "AX2" : "AX1");
        a->slave = i + 1; a->available = true; a->units_per_rev = 10000; a->homed = true;
        a->enabled = getenv("FAKE_ON") != NULL; a->cia_state = a->enabled ? ECAT_CIA_OP_ENABLED : ECAT_CIA_READY; }
}
void __real_inspect_view(inspect_view_t *v);
void __wrap_inspect_view(inspect_view_t *v)
{
    __real_inspect_view(v);
    v->emergency = access("/run/emg", F_OK) == 0;
    v->stop_on = v->no_watch = false; v->bus_ok = v->force_ok = true;
    if (!v->seq.busy) { v->seq.state = INSPECT_ST_IDLE; v->seq.error = 0; v->seq.err_axis = -1; }
    if (access("/run/emg_err", F_OK) == 0) { v->seq.state = INSPECT_ST_ERROR; v->seq.error = INSPECT_ERR_EMERGENCY; } /* no RESET yet */
}
static bool s_force;
void __real_panel_status(panel_status_t *p);
void __wrap_panel_status(panel_status_t *p) { __real_panel_status(p); p->link_ok = true; p->force = s_force; }
#define T(...) do { printf("REAL " __VA_ARGS__); printf("\n"); } while (0)
inspect_err_t __real_inspect_run(const inspect_request_t *rq, const char **why);
void __real_inspect_reset(void);
esp_err_t __real_inspect_hold(bool on);
inspect_err_t __real_inspect_auto_set(bool on, const char **why);
esp_err_t __real_panel_force_mode(bool on);
esp_err_t __real_panel_force_set(panel_out_t o, bool on);
esp_err_t __real_panel_brake_hold(const char **why);
esp_err_t __real_panel_cfg_set(const panel_cfg_t *cfg);
const char *__real_hmi_axis_refusal(uint8_t code, int8_t dir);
void __real_hmi_confirm(const char *t, const char *b, const char *o, bool d, hmi_confirm_cb_t cb, void *u);
void __real_hmi_strip_say(hmi_strip_t *s, const char *text, bool bad);
inspect_err_t trace_inspect_run(const inspect_request_t *rq, const char **why) { T("inspect_run %d", rq->run); return INSPECT_ERR_NONE; }
void trace_inspect_reset(void) { T("inspect_reset"); __real_inspect_reset(); }
esp_err_t trace_inspect_hold(bool on) { T("inspect_hold %d", on); return ESP_OK; }
esp_err_t trace_inspect_valve(bool fix, bool on) { T("inspect_valve %d %d", fix, on); return ESP_OK; }
esp_err_t trace_panel_force_ch(int ch, bool on) { T("panel_force_ch %d %d", ch, on); return ESP_OK; }
inspect_err_t trace_inspect_auto_set(bool on, const char **why) { T("inspect_auto_set %d", on); return __real_inspect_auto_set(on, why); }
bool trace_ecat_axis_command(const ecat_axis_cmd_t *c) { T("ecat_axis_command axis %d code %d dir %d", c->axis, c->code, c->dir); return true; }
esp_err_t trace_panel_force_mode(bool on) { T("panel_force_mode %d", on); s_force = on; return ESP_OK; }
esp_err_t trace_panel_force_set(panel_out_t o, bool on) { T("panel_force_set %d %d", o, on); return ESP_OK; }
esp_err_t trace_panel_brake_hold(const char **why) { T("panel_brake_hold"); return ESP_OK; }
esp_err_t trace_panel_cfg_set(const panel_cfg_t *c) { T("panel_cfg_set"); return __real_panel_cfg_set(c); }
const char *trace_hmi_axis_refusal(uint8_t code, int8_t dir) { return __real_hmi_axis_refusal(code, dir); }
void trace_hmi_confirm(const char *t, const char *b, const char *o, bool d, hmi_confirm_cb_t cb, void *u) { T("dialog \"%s\"", t); __real_hmi_confirm(t, b, o, d, cb, u); }
void trace_hmi_strip_say(hmi_strip_t *s, const char *text, bool bad) { if (text[0]) T("strip \"%s\"", text); __real_hmi_strip_say(s, text, bad); }
