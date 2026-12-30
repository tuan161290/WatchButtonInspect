/* A label with dots drawn by LVGL's draw threads, its text changing every frame: does the drawing ever end?
 * lv_text_get_size_attributes() is slowed down while a frame is drawn, so that the moment without dots is long enough to
 * be hit every time. Built twice by label_test.sh: with and without port/label_copy_lume.c. */
#include "lvgl.h"
#include "src/lvgl_private.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static volatile int s_drawing, s_frame, s_slowed;
static const char *volatile s_open; /* the text whose dots are out just now */
static volatile int s_hit;          /* times a draw thread read it then */
static pthread_t s_main;
static uint8_t s_buf[1280 * 120 * 4] __attribute__((aligned(64)));

void __real_lv_text_get_size_attributes(lv_point_t *r, const char *t, const lv_font_t *f, lv_text_attributes_t *a);
void __wrap_lv_text_get_size_attributes(lv_point_t *r, const char *t, const lv_font_t *f, lv_text_attributes_t *a)
{
    if (s_drawing) {
        s_slowed++;
        s_open = t;
        usleep(3000);
    }
    __real_lv_text_get_size_attributes(r, t, f, a);
    s_open = NULL;
}

/* A draw thread that takes the length of the line while the dots are out and draws the letters after they are back, as on
 * the machine, where a letter takes much longer to draw than a text to measure */
uint32_t __real_lv_text_get_next_line(const char *t, uint32_t len, const lv_font_t *f, int32_t *w, lv_text_attributes_t *a);
uint32_t __wrap_lv_text_get_next_line(const char *t, uint32_t len, const lv_font_t *f, int32_t *w, lv_text_attributes_t *a)
{
    const bool draws = s_drawing && !pthread_equal(pthread_self(), s_main);
    if (draws) {
        usleep(1000);
    }
    const uint32_t n = __real_lv_text_get_next_line(t, len, f, w, a);
    if (draws && t == s_open) {
        s_hit++;
        usleep(4000);
    }
    return n;
}

/* LVGL's memory: the program has its own, here the C library's */
void lv_mem_init(void) {}
void lv_mem_deinit(void) {}
void *lv_malloc_core(size_t n) { return malloc(n); }
void *lv_realloc_core(void *p, size_t n) { return realloc(p, n); }
void lv_free_core(void *p) { free(p); }
void lv_mem_monitor_core(lv_mem_monitor_t *m) { (void)m; }
lv_result_t lv_mem_test_core(void) { return LV_RESULT_OK; }

static uint32_t tick(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)(t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

static void flush(lv_display_t *d, const lv_area_t *a, uint8_t *p)
{
    (void)a, (void)p;
    lv_display_flush_ready(d);
}

static void render(lv_event_t *e)
{
    s_drawing = lv_event_get_code(e) == LV_EVENT_RENDER_START;
}

static void *watch(void *arg)
{
    (void)arg;
    for (int last = -1;;) {
        sleep(4);
        if (s_frame == last) {
            printf("STUCK in frame %d\n", last);
            fflush(stdout);
            _exit(2);
        }
        last = s_frame;
    }
}

int main(int argc, char **argv)
{
    const int frames = argc > 1 ? atoi(argv[1]) : 200;
    s_main = pthread_self();
    lv_init();
    lv_tick_set_cb(tick);
    lv_display_t *d = lv_display_create(1280, 720);
    lv_display_set_buffers(d, s_buf, NULL, sizeof(s_buf), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(d, flush);
    lv_display_add_event_cb(d, render, LV_EVENT_RENDER_START, NULL);
    lv_display_add_event_cb(d, render, LV_EVENT_RENDER_READY, NULL);
    pthread_t t;
    pthread_create(&t, NULL, watch, NULL);
    int dots = 0, first = 0;
    /* as the machine card of Settings: a line of fixed width, the label takes what a tag beside it leaves */
    lv_obj_t *box = NULL, *l = NULL;
    for (s_frame = 0; s_frame < frames; s_frame++) {
        if (s_frame % 5 == 0) { /* the page opened again; the other frames: only the text changes */
            if (box) lv_obj_delete(box);
            box = lv_obj_create(lv_screen_active());
            lv_obj_set_size(box, 150 + s_frame / 5, LV_SIZE_CONTENT);
            lv_obj_set_scrollable(box, false);
            lv_obj_set_flex_flow(box, LV_FLEX_FLOW_ROW);
            l = lv_label_create(box);
            lv_obj_set_width(l, 0);
            lv_obj_set_flex_grow(l, 1);
            lv_label_set_long_mode(l, LV_LABEL_LONG_MODE_DOTS);
            lv_obj_set_height(l, lv_font_get_line_height(LV_FONT_DEFAULT));
        }
        /* a two-byte sign (this font has no middle dot): without the dots a line then has more bytes than the text with
         * them, and that is what the draw thread never gets past */
        lv_label_set_text_fmt(l, "Version 675a9fe-fullrun-1229 \xC2\xB0 up 1 h %d min", s_frame % 60);
        const int before = s_slowed;
        lv_refr_now(d);
        dots += strstr(lv_label_get_text(l), "...") != NULL;
        first += s_frame % 5 == 0 && s_slowed > before;
    }
    printf("done: %d frames, %d with dots, measured while drawing %d times, %d of them the first time a page was drawn, read then %d times\n", frames, dots,
           s_slowed, first, s_hit);
    fflush(stdout);
    _exit(dots > frames / 4 && s_slowed > 0 ? 0 : 3);
}
