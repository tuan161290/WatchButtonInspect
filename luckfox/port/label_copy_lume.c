/*
 * Text is copied before it is drawn.
 *
 * LVGL draws with several threads here (LV_USE_OS). A label with long mode DOTS keeps its "..." in its own text, and
 * takes them out for a moment whenever its size is asked for. That happens while its scroll bar is looked at, right
 * after the text was handed to a draw thread. The draw thread then takes the length of a line from the text without
 * dots, meets the end of the shorter text with dots inside that line and never leaves the line: the screen stands still
 * for good (seen on the machine 2026-12-29, the version line of Settings). LVGL's own copy (text_local) is freed with
 * the draw task. Linked with --wrap=lv_draw_label; test: luckfox/test/label_test.sh.
 */
#include "lvgl.h"

void __real_lv_draw_label(lv_layer_t *layer, const lv_draw_label_dsc_t *dsc, const lv_area_t *coords);

void __wrap_lv_draw_label(lv_layer_t *layer, const lv_draw_label_dsc_t *dsc, const lv_area_t *coords)
{
    if (dsc == NULL || dsc->text == NULL || dsc->text_static || dsc->text_local) {
        __real_lv_draw_label(layer, dsc, coords);
        return;
    }
    lv_draw_label_dsc_t own = *dsc;
    own.text_local = 1;
    __real_lv_draw_label(layer, &own, coords);
}
