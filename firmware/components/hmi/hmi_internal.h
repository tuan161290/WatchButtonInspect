/*
 * Shared by the HMI sources. Every call here needs the LVGL lock (or runs in the LVGL task).
 */

#pragma once

#include <stdbool.h>
#include <time.h>
#include "board_display.h"
#include "hmi.h"
#include "inspect.h"
#include "inspect_recipe.h"
#include "lvgl.h"
#include "machine_params.h"
#include "sdkconfig.h"

/* What the module is called on the screen (Settings, About); luckfox/ builds these pages for Linux. */
#if CONFIG_BOARD_LUCKFOX_LUME
#define HMI_MODULE_NAME "Allwinner T153"
#define HMI_SDK_NAME    "Operating system"
#define HMI_RAM_NAME    "RAM"
#else
#define HMI_MODULE_NAME "ESP32-P4"
#define HMI_SDK_NAME    "ESP-IDF"
#define HMI_RAM_NAME    "PSRAM"
#endif

/* ---- Colour tokens: Windows 11 Fluent light (v3, user 2026-12-07: "thanh thoát như Windows") ----
 * The panel shows RGB565, which widens green to 6 bits and red and blue to 5: most light greys then
 * come out pink (#FBFBFB shows as 255/251/255). The greys below are the Windows ones moved to the
 * nearest level that stays grey: near white only 255, 247, 239 and 231 do. */
#define HMI_TEXT          0x1B1B1B
#define HMI_TEXT_2        0x5A5A5A /* captions, units, secondary text (Windows #5D5D5D) */
#define HMI_TEXT_3        0x8A8A8A /* tertiary text, axis letters, hints */
#define HMI_TEXT_OFF      0xA4A4A4 /* disabled */
#define HMI_ACCENT        0x005FB8 /* Windows default blue: apart from the green of OK and Running */
#define HMI_ACCENT_BG     0xDEECF9 /* light accent fill: running state, "Now", selection */
#define HMI_SUCCESS       0x0F7B0F
#define HMI_SUCCESS_BG    0xDFF6DD
#define HMI_CAUTION       0x9D5D00
#define HMI_CAUTION_BG    0xFFF4CE
#define HMI_CRITICAL      0xC42B1C
#define HMI_CRITICAL_BG   0xFDE7E9
#define HMI_RING          0x8A8A8A /* "off" lamps and dots */
#define HMI_WHITE         0xFFFFFF
/* Layers, as in Windows 11: Mica behind title bar and rail, the content layer of the page (rounded
 * top-left corner), white cards on it, white controls with a stroke on the cards. */
#define HMI_BG            0xEFEFEF /* Mica (Windows #F3F3F3) */
#define HMI_LAYER         0xF7F7F7 /* content layer (Windows #F9F9F9) */
#define HMI_CONTROL       0xFFFFFF /* control fill (Windows #FBFBFB, which shows pink here) */
#define HMI_PRESSED       0xEFEFEF /* pressed control */
#define HMI_SUBTLE        0xE7E7E7 /* selected rail item, subtle fills (Windows #E9E9E9) */
#define HMI_STROKE        0xBFBFBF /* card and layer stroke (Windows #E5E5E5; darker since 2026-12-15) */
#define HMI_PAGE_BG       0xCFCFCF /* under the cards of a page: darker than the cards so each area stands out
                                      (user, 2026-12-15, twice); was HMI_LAYER */
#define HMI_STROKE_CTRL   0xDCDCDC /* control stroke */
#define HMI_STROKE_ELEV   0xCCCCCC /* darker bottom edge of a control */
#define HMI_ELEV_OPA      41       /* black at 16 %: darker bottom edge of a control */
#define HMI_FIELD_OPA     115      /* black at 45 %: bottom edge of a text field */

#define HMI_C(hex) lv_color_hex(hex)

/* ---- Scale of the layout (7" JC1060 display, 2026-12-13) ----
 * Every size of the HMI is written as it was drawn for the 4" display (800 x 480) and goes through
 * HMI_S(), which turns it into pixels of this display: x 1.25 on the 7" 1024 x 600 (600 / 480, so
 * the pages keep their height; the 24 px of width left over go to whatever fills the width), x 1 on
 * the 4". On the 7" (about 6.6 px/mm against 9.2) everything then looks about 1.75 times as large,
 * with the same layout: the user wanted the pages as they are, only larger. Rounded half away from
 * zero; 1 px lines stay 1 px. */
#define HMI_SCALE_NUM BOARD_LCD_V_RES
#define HMI_SCALE_DEN 480
#define HMI_S(px)                                                                                              \
    ((px) >= 0 ? ((px) * HMI_SCALE_NUM + HMI_SCALE_DEN / 2) / HMI_SCALE_DEN                                    \
               : -((-(px)) * HMI_SCALE_NUM + HMI_SCALE_DEN / 2) / HMI_SCALE_DEN)

/* ---- Geometry of the shell (v3 mockup, canvas page "v3") ---- */
#define HMI_TITLE_H   HMI_S(44)
#define HMI_RAIL_W    HMI_S(76)
#define HMI_HEADER_H  HMI_S(44) /* page header row (title, caption, actions) */
#define HMI_GAP       HMI_S(8)  /* between the cards of a page */
#define HMI_PAGE_PAD_H HMI_S(14) /* content layer padding, left and right */
#define HMI_PAGE_PAD_V HMI_S(10) /* top and bottom */
/* Page area inside the content layer (1 px stroke on its top and left) and its padding: 695 x 415 on
 * the 4", 892 x 518 on the 7" */
#define HMI_PAGE_W    (BOARD_LCD_H_RES - HMI_RAIL_W - 1 - 2 * HMI_PAGE_PAD_H)
#define HMI_PAGE_H    (BOARD_LCD_V_RES - HMI_TITLE_H - 1 - 2 * HMI_PAGE_PAD_V)

/* ---- Type ramp and touch sizes (v3, user 2026-12-08: the Windows 11 look) ----
 * The 4-DSI-TOUCH-A shows 800 px on 87 mm (about 9.2 px/mm, 233 ppi). v3 started at the Windows type
 * ramp x 1.1 (15 px text, 46 px buttons); on the machine the user found the text small ("Chu hoi nho,
 * tang co chu va nut len", 2026-12-08), so it is x 1.2 more: 18 px text, 54 px buttons (5.9 mm). The
 * 2026-11-26 layout had 22 px and 64 px. Use these instead of literal sizes. On the 7" display HMI_S()
 * makes them 23 px text and 68 px buttons (about 3.5 mm and 10 mm). */
#define HMI_FS_CAPTION HMI_S(15) /* captions, units, table headers, tags */
#define HMI_FS_TEXT    HMI_S(18) /* body, buttons, list rows, values in fields */
#define HMI_FS_STRONG  HMI_S(20) /* card titles, emphasised lines */
#define HMI_FS_VALUE   HMI_S(24) /* dialog titles, counters, the selected item */
#define HMI_TITLE_PX   HMI_S(28) /* page titles */
#define HMI_FS_KPI     HMI_S(36) /* large values: an axis position */
#define HMI_FS_HERO    HMI_S(42) /* the live force */
#define HMI_BTN_H      HMI_S(54) /* buttons, fields, SelectorBars */
#define HMI_HDR_BTN_H  HMI_S(42) /* buttons in a page header or a card title row */
#define HMI_ICON_BTN   HMI_S(20) /* icon inside a button */

/* ---- Fonts: Selawik 400/600 (Microsoft's open stand-in for Segoe UI) rendered by TinyTTF ---- */
typedef enum {
    HMI_REGULAR,
    HMI_SEMIBOLD,
} hmi_weight_t;

/** @return Selawik at `px` (created on first use and kept); characters it lacks come from Open Sans */
const lv_font_t *hmi_font(int px, hmi_weight_t weight);
/** @return the Fluent UI System Icons font at `px`, regular or filled */
const lv_font_t *hmi_icon_font(int px, bool filled);

/* ---- Shared styles (hmi_theme.c) ---- */
extern lv_style_t hmi_st_card;        /* white, 1 px stroke, radius 8 */
extern lv_style_t hmi_st_control;     /* white button / combo, radius 4 */
extern lv_style_t hmi_st_pressed;     /* LV_STATE_PRESSED for white controls */
extern lv_style_t hmi_st_pressed_dim; /* LV_STATE_PRESSED for filled buttons: 20 % shade */

void hmi_theme_init(void);

/** Transparent, non-clickable, non-scrolling container; `flow` < 0 means no flex layout. */
lv_obj_t *hmi_box(lv_obj_t *parent, int flow, int32_t gap);
/**
 * Make `obj` (an hmi_box) a vertical scroll area. It is made clickable too: LVGL starts a drag at
 * the clickable object under the finger and looks for a scrollable one from there upwards, so a
 * list of plain rows inside a non-clickable box never scrolled (IO monitor inputs, 2026-10-11).
 */
void hmi_scroll_area(lv_obj_t *obj);

/** Label in Open Sans; `color` is 0xRRGGBB. */
lv_obj_t *hmi_label(lv_obj_t *parent, const char *text, int px, hmi_weight_t weight, uint32_t color);

/** Card (hmi_st_card) with flex column layout. */
lv_obj_t *hmi_card(lv_obj_t *parent, int32_t pad_ver, int32_t pad_hor, int32_t gap);

/** Clickable white control with flex row layout, centred content. */
lv_obj_t *hmi_control(lv_obj_t *parent, int32_t w, int32_t h);

/**
 * Windows 11 elevation: a 1 px darker edge along the bottom of `obj` (black at `opa`; 0 removes
 * it). Drawn inside the object, so a parent never clips it; left out while pressed and while the
 * object's fill is transparent (unselected segments).
 */
void hmi_elevation(lv_obj_t *obj, lv_opa_t opa);

typedef enum {
    HMI_FIELD_READONLY, /* plain value with a faint outline */
    HMI_FIELD_EDIT,     /* text field: control fill, stroke, dark bottom edge */
    HMI_FIELD_CHANGED,  /* edited but not written or saved: caution colours */
} hmi_field_t;

/** Value box of a settings list (Servo, Time): `value` is its label. */
void hmi_field_style(lv_obj_t *box, lv_obj_t *value, hmi_field_t state);

/** Clickable filled button (Start, Stop, accent actions). */
lv_obj_t *hmi_filled_button(lv_obj_t *parent, int32_t h, uint32_t bg, int32_t radius);

/** Fill an empty row so the next siblings sit at the far end. */
void hmi_spacer(lv_obj_t *parent);

/* ---- Widgets of the mockup (hmi_widgets.c) ---- */

typedef void (*hmi_seg_cb_t)(int index, void *user);

/**
 * Segmented control: tinted track, the selected segment white with accent text. `per_row` > 0
 * wraps the segments into rows of that many (axis pickers). `cb` runs on a tap (may be NULL).
 */
lv_obj_t *hmi_segmented(lv_obj_t *parent, const char *const *labels, int n, int per_row, int32_t h, int selected,
                        hmi_seg_cb_t cb, void *user);
void hmi_segmented_select(lv_obj_t *seg, int index);
/** Cancel a press whose finger slides off the control (no click on release), as on Windows. */
void hmi_touch_slide_cancel(lv_indev_t *indev);

/** A duration for display: "37 µs" up to 100 µs, above that in ms ("0.25 ms", "12.5 ms"). */
void hmi_fmt_us(uint32_t us, char *out, size_t len);

/** Change the text of one segment. */
void hmi_segmented_set_text(lv_obj_t *seg, int index, const char *text);
/** Text size of the segments, px (HMI_FS_TEXT until then). */
void hmi_segmented_set_px(lv_obj_t *seg, int px);
/** Dimmed segments are shown but cannot be selected. */
void hmi_segmented_set_enabled(lv_obj_t *seg, bool enabled);


/** Small rounded tag (24 px) with optional dot; recolour it with hmi_tag_set(). */
lv_obj_t *hmi_tag(lv_obj_t *parent, bool dot);
/** v3 badge (22 px, 13 px semibold): OK, NG, Now; recolour it with hmi_tag_set(). */
/**
 * v3 dialog on the top layer (Windows 11 ContentDialog): `body` a white column (pad 24, gap 12), `footer`
 * a grey row below a line (pad 20, buttons at the right). h <= 0: as high as the content, else fixed
 * with `body` taking the room. Delete the returned overlay to close it.
 */
lv_obj_t *hmi_dialog(int32_t w, int32_t h, lv_obj_t **body, lv_obj_t **footer);
lv_obj_t *hmi_badge(lv_obj_t *parent);
void hmi_tag_set(lv_obj_t *tag, const char *text, uint32_t bg, uint32_t fg);
/**
 * v3 SelectorBar: text items in a row, the selected one semibold with an accent line below it.
 * A tap selects the item, then `cb` gets LV_EVENT_CLICKED with the index as
 * lv_obj_get_index(lv_event_get_current_target_obj(e)) and `user` as its user data.
 */
lv_obj_t *hmi_selector_bar(lv_obj_t *parent, const char *const *labels, int n, int selected, lv_event_cb_t cb,
                           void *user);
void hmi_selector_bar_select(lv_obj_t *bar, int index);
void hmi_selector_bar_set_text(lv_obj_t *bar, int index, const char *text);

/** 12 px status lamp: filled when on, an outline ring when off. */
lv_obj_t *hmi_lamp(lv_obj_t *parent);
void hmi_lamp_set(lv_obj_t *lamp, bool on, uint32_t color);

/** Card title: 14 px semibold. */
lv_obj_t *hmi_card_title(lv_obj_t *card, const char *text);

/** Modal confirmation on the top layer. `cb` gets true for the OK button; with `cb` NULL a message with
 *  the OK button only. */
typedef void (*hmi_confirm_cb_t)(bool ok, void *user);
void hmi_confirm(const char *title, const char *body, const char *ok_text, bool danger, hmi_confirm_cb_t cb,
                 void *user);

/** Numeric keypad on the top layer; `cb` runs with the value when OK is pressed and it is in range. */
typedef void (*hmi_keypad_cb_t)(double value, void *user);
void hmi_keypad(const char *title, const char *unit, double current, double min, double max, int decimals,
                hmi_keypad_cb_t cb, void *user);

/** One choice out of a list (`options` separated by newlines), picked on a roller; `cb` gets the index. */
typedef void (*hmi_choice_cb_t)(int index, void *user);
void hmi_choice(const char *title, const char *options, int selected, hmi_choice_cb_t cb, void *user);

/**
 * Drop-down list (combo box) of `options` separated by newlines, `w` wide and HMI_TOUCH_H high,
 * whose list opens under it with touch-sized rows. `cb` gets the index picked (and `user`).
 */
typedef void (*hmi_dropdown_cb_t)(int index, void *user);
lv_obj_t *hmi_dropdown(lv_obj_t *parent, int32_t w, const char *options, int selected, hmi_dropdown_cb_t cb,
                       void *user);
void hmi_dropdown_set_enabled(lv_obj_t *dd, bool enabled);

/** Date and time picker (rollers as in Windows, years 2024..2099); `cb` gets the local time picked. */
typedef void (*hmi_datetime_cb_t)(const struct tm *local, void *user);
void hmi_datetime(const char *title, const struct tm *initial, hmi_datetime_cb_t cb, void *user);

/**
 * Text entry with an on-screen keyboard (printable ASCII) on the top layer. `password` hides the
 * text and adds a Show button. OK is refused below `min_len` characters. `cb` runs with the text
 * on OK and with NULL on Cancel.
 */
typedef void (*hmi_text_cb_t)(const char *text, void *user);
void hmi_text_input(const char *title, const char *hint, const char *initial, bool password, int min_len,
                    int max_len, hmi_text_cb_t cb, void *user);

/** Toggle switch of the mockup (40 x 20 track); the caller makes its row clickable. */
lv_obj_t *hmi_switch(lv_obj_t *parent, bool on);
void hmi_switch_set(lv_obj_t *sw, bool on);

/** Caution tag with a dot ("Unsaved changes"), created hidden; show it with hmi_show(). */
lv_obj_t *hmi_unsaved_tag(lv_obj_t *parent, const char *text);

/** Show or hide an object. */
void hmi_show(lv_obj_t *obj, bool show);

/** Set the text of a label only if it differs (no needless redraw). */
void hmi_set_text(lv_obj_t *label, const char *text);

/** `v` with `dec` decimals. What rounds to zero has no minus sign: "0.0", never "-0.0". */
void hmi_number(char *t, size_t n, int dec, double v);

/** 1 px divider (black 6 %) on the top edge of `obj`. */
void hmi_divider_top(lv_obj_t *obj);

/* ---- Icons: Fluent UI System Icons (Microsoft, MIT) from a font (hmi_icon.c) ---- */
typedef enum {
    HMI_ICON_APP,           /* smartwatch: title-bar tile */
    HMI_ICON_HOME,          /* ORG */
    HMI_ICON_MOVE,          /* four-way arrows: Manual */
    HMI_ICON_CHIP,          /* IO board */
    HMI_ICON_BELL,          /* Alarms */
    HMI_ICON_GEAR,          /* Settings */
    HMI_ICON_SYNC,
    HMI_ICON_CHEVRON_DOWN,
    HMI_ICON_CHEVRON_RIGHT,
    HMI_ICON_PLAY,          /* filled */
    HMI_ICON_STOP,          /* filled */
    HMI_ICON_RESET,
    HMI_ICON_ERROR,         /* red disc with a white cross; colour ignored */
    HMI_ICON_INFO,          /* outline circle with "i" */
    HMI_ICON_CLOCK,
    HMI_ICON_GAUGE,         /* Servo */
    HMI_ICON_DOCUMENT,      /* Recipe */
    HMI_ICON_USER,
    HMI_ICON_WRENCH,
    HMI_ICON_NETWORK,       /* EtherCAT */
    HMI_ICON_MONITOR,       /* System */
    HMI_ICON_DOWNLOAD,
    HMI_ICON_UPLOAD,
    HMI_ICON_SAVE,
    HMI_ICON_PLUS,
    HMI_ICON_WARNING,       /* amber triangle with a white "!"; colour ignored */
    HMI_ICON_WIFI,
    HMI_ICON_CHECK,
    /* v3 */
    HMI_ICON_PLAY_CIRCLE,   /* Home */
    HMI_ICON_HISTORY,       /* Results */
    HMI_ICON_TARGET,        /* Teaching */
    HMI_ICON_EYE_OFF,       /* Bypass sensor */
    HMI_ICON_QR,
    HMI_ICON_LOCK,
    HMI_ICON_SCALES,        /* Load cell */
    HMI_ICON_USB,
    HMI_ICON_CALENDAR,
    HMI_ICON_BRIGHTNESS,    /* Display */
    HMI_ICON_PULSE,
    HMI_ICON_ARROW_RIGHT,
    HMI_ICON_CHEVRON_LEFT,
    HMI_ICON_CHEVRON_UP,
    HMI_ICON_EDIT,
    HMI_ICON_MORE,
    HMI_ICON_MINUS,
    HMI_ICON_DISMISS,       /* plain cross: close */
    HMI_ICON_DELETE,
    HMI_ICON_OK_CIRCLE,     /* green disc with a white check; colour ignored */
    HMI_ICON_COUNT,
    /* Or-ed into an icon: the filled drawing (selected rail item) */
    HMI_ICON_FILLED = 0x100,
} hmi_icon_t;

/** Icon `size` px square in `color`; `icon` may be or-ed with HMI_ICON_FILLED. */
lv_obj_t *hmi_icon(lv_obj_t *parent, hmi_icon_t icon, int32_t size, uint32_t color);
void hmi_icon_set_color(lv_obj_t *icon, uint32_t color);
/** Switch an icon made by hmi_icon() to another glyph (or-ed with HMI_ICON_FILLED or not). */
void hmi_icon_set(lv_obj_t *icon, hmi_icon_t glyph);


/* ---- Shell (title bar, navigation rail, page area) and pages ---- */
/* Rail of the 4" layout (user, 2026-11-26): the four operator pages and Settings. The IO monitor is
 * a Settings sub-page; Jog and Teaching are the views of the Manual page, each with its own item. */
typedef enum {
    HMI_PAGE_MAIN,
    HMI_PAGE_RESULTS, /* the last watches (user, 2026-12-08: v3) */
    HMI_PAGE_TEACH,
    HMI_PAGE_JOG,
    HMI_PAGE_ALARMS,
    HMI_PAGE_SETTINGS,
    HMI_PAGE_COUNT,
    HMI_PAGE_IO = HMI_PAGE_COUNT, /* not on the rail: opened from Settings */
} hmi_page_t;

void hmi_shell_create(void);
void hmi_shell_show(hmi_page_t page);
/** Build `page` again even when it is the one shown (Manual view changes). */
void hmi_shell_reshow(hmi_page_t page);
hmi_page_t hmi_shell_page(void);
/** Open or close the menu of MANUAL: closed, the page takes the full width. Not kept over a restart. */
void hmi_shell_set_rail(bool shown);
bool hmi_shell_rail_shown(void);

/** Longest machine name (Settings), in bytes. */
#define HMI_MACHINE_NAME_MAX 64 /* 2026-12-15, was 32 */
/** The machine name of the title bar: the one set in Settings, else CONFIG_HMI_MACHINE_NAME. */
const char *hmi_machine_name(void);
/** Keep `name` (1..HMI_MACHINE_NAME_MAX bytes) in the machine store and show it in the title bar. */
esp_err_t hmi_machine_name_set(const char *name);

/** The password that opens the locked menu (rail): HMI_MENU_PW_MIN..HMI_MENU_PW_MAX characters, kept in
 *  the machine store. */
#define HMI_MENU_PW_MIN 4
#define HMI_MENU_PW_MAX 15
esp_err_t hmi_menu_password_set(const char *pw);

/** Page header row: title, then optional caption; returns the row so pages can add actions. */
lv_obj_t *hmi_page_header(lv_obj_t *page, const char *title, const char *caption, uint32_t caption_color);

void hmi_page_main_create(lv_obj_t *page);
/** The last watches: list, filter, the forces of one (hmi_page_results.c). */
void hmi_page_results_create(lv_obj_t *page);
/** A start of the machine's buttons that was refused is explained on every page (shell timer). */
void hmi_inspect_tick(void);
/** The dialog that says why something was refused and what to do; `err`, `why` as inspect_run() gave them. */
void hmi_refusal_show(const char *title, int err, const char *why);
/** ORG: asks, then homes the axes. */
void hmi_home_ask(void);
/** Date and time: the dialog that sets them. */
void hmi_clock_ask(void);
void hmi_page_io_create(lv_obj_t *page);
/** Its second view: IN1..IN6 of the servo drives, limit and home wiring (hmi_page_io_drives.c). */
lv_obj_t *hmi_io_drives_create(lv_obj_t *parent);
void hmi_page_alarms_create(lv_obj_t *page);
void hmi_page_settings_create(lv_obj_t *page);

/* ---- Manual: Jog (hmi_page_manual.c), Teaching (hmi_page_teach.c) ---- */
typedef enum {
    HMI_MANUAL_JOG,
    HMI_MANUAL_TEACH,
} hmi_manual_view_t;

/** Manual page in `view` (Jog under the Manual rail item, Teaching under its own). */
void hmi_page_manual_create(lv_obj_t *page, hmi_manual_view_t view);
/** Show a view of the Manual page; asynchronous, after the calling event. */
void hmi_manual_open(hmi_manual_view_t view);
/** Teaching view inside the Manual page root (hmi_page_teach.c). */
void hmi_teach_create(lv_obj_t *root);
/** The message line of a page; "" clears it. */
typedef void (*hmi_say_t)(const char *text, bool bad);
/** Where the brake button says why it was refused: the page's message line. */
typedef hmi_say_t hmi_brake_say_t;
/** Hold-to-run button that opens the IO board's motor brake with the servo off (hmi_brake.c, panel.h);
 *  NULL if this firmware has no brake output. */
lv_obj_t *hmi_brake_button(lv_obj_t *parent, int32_t w, int32_t h, hmi_brake_say_t say);
/** Company logo (user, 2026-12-08: HOYEON), ARGB8888 at the size shown (hmi_logo.c, made by
 *  tools/hmi_logo/make_logo.py), on the 7": mark and name 76 px high (top-left corner over the rail) and
 *  46 px (title bar, rail hidden), the mark 55 px (Settings), mark and name 213 px (About). */
extern const lv_image_dsc_t hmi_logo_corner, hmi_logo_bar, hmi_logo_mark, hmi_logo_full;

/** The upper left of the phone frame with its four keys (user, 2026-12-27), RGB565 made for the 720 px high
 *  display (hmi_phone_img.c, made by tools/hmi_phone/make_phone.py): Home draws the arrows of points 1 to 12
 *  to the keys. */
extern const lv_image_dsc_t hmi_phone_img;
/** Where a key lies on hmi_phone_img: its upper and lower end, as fractions of the picture's height */
typedef struct {
    float top, bottom;
} hmi_phone_key_t;
extern const hmi_phone_key_t hmi_phone_keys[INSPECT_KEYS]; /* in the order of inspect_key_name() */
/** The outer side of the keys, as a fraction of the picture's width */
extern const float hmi_phone_edge;

/** The Timers dialog (title bar): the fixed waits of the cycle in the machine setup (hmi_timers.c). */
void hmi_timers_open(void);

/* ---- The phone picture with its 12 arrows (hmi_phone.c) ---- */

/* What a point shows, on the picture, the charts and the table */
typedef enum {
    HMI_PT_OFF,      /* left out of the cycle, or not in the recipe */
    HMI_PT_NONE,     /* not measured yet; Teaching: not taught */
    HMI_PT_NOW,      /* being measured: blinks */
    HMI_PT_OK,       /* Teaching: taught */
    HMI_PT_NG,
    HMI_PT_MEASURED, /* Linear: the customer judges */
    HMI_PT_FAILED,   /* the run stopped at it */
    HMI_PT_SEL,      /* Teaching: the point being taught */
} hmi_pt_t;

#define HMI_BLINK_MS 400 /* the arrow of the point being pressed: on, off */

typedef void (*hmi_phone_tap_t)(int point, void *user);

/* Owned by the page, as long as its objects live */
typedef struct {
    lv_obj_t *arrows;
    lv_obj_t *pill[INSPECT_KEYS], *pill_text[INSPECT_KEYS]; /* the names of the keys */
    int16_t cy[INSPECT_PHONE_POINTS], ty[INSPECT_PHONE_POINTS]; /* the middle of a number; where it points */
    int16_t cx, tx; /* the same across, for all of them */
    uint8_t state[INSPECT_PHONE_POINTS]; /* hmi_pt_t drawn */
    bool blink_on;
    int8_t pill_look[INSPECT_KEYS]; /* drawn: 0 plain, 1 at work, 2 OK, 3 NG; -1 not yet */
    bool show_result; /* AUTO: the name of a key turns green or red, hmi_key_result() (Teaching: OK is "taught") */
    hmi_phone_tap_t tap;
    void *user;
} hmi_phone_t;

/** Fill `area` (an hmi_box already laid out) with the picture. `tap` gets the point tapped, NULL: none. */
void hmi_phone_create(hmi_phone_t *ph, lv_obj_t *area, hmi_phone_tap_t tap, void *user);
/** Show the points; call it every poll (the one being measured blinks). */
void hmi_phone_set(hmi_phone_t *ph, const uint8_t state[INSPECT_PHONE_POINTS]);

/** HMI_PT_NG: a point of `key` is NG or the run stopped at it; HMI_PT_OK: every one that is tested is OK; else
 *  HMI_PT_NONE. `state` as for hmi_phone_set() */
hmi_pt_t hmi_key_result(const uint8_t state[INSPECT_PHONE_POINTS], int key);

/** "Point 5 \xC2\xB7 VOL-DOWN" */
const char *hmi_point_title(int point, char *buf, size_t n);

/** The curve and the values of a point (hmi_page_main.c); in MANUAL with Test and Correct contact. `test`: ask
 *  to test it at once. */
void hmi_point_details(int point, bool test);
void hmi_point_details_close(void);

/* ---- Jog of the MANUAL pages (hmi_jog.c) ---- */
#define HMI_JOG_STEPS  5 /* 0.01, 0.1, 1, 10, hold to run */
#define HMI_JOG_HOLD   4 /* the last one */
#define HMI_JOG_SPEEDS 3
typedef enum {
    HMI_JOG_UP,   /* Y towards VOL-UP */
    HMI_JOG_DOWN, /* Y towards FUNCTION */
    HMI_JOG_OUT,  /* X away from the phone */
    HMI_JOG_IN,   /* X towards the phone */
} hmi_jog_way_t;
/** Labels of the steps, with "mm" once the axes have that unit */
const char *const *hmi_jog_step_labels(void);
extern const char *const hmi_jog_speed_labels[HMI_JOG_SPEEDS];
int hmi_jog_step(void);
void hmi_jog_set_step(int index);
int hmi_jog_speed(void);
void hmi_jog_set_speed(int index);
/** The speed chosen, motor rpm, for this axis */
double hmi_jog_rpm(const char *axis_name);
/** Sign of the axis position (+1, -1) for a way */
int hmi_jog_sign(hmi_jog_way_t way);
/** The way of Y follows from taught points; else hmi_jog_flip_y() turns it round. */
bool hmi_jog_y_known(void);
esp_err_t hmi_jog_flip_y(void);
/** Make `button` move the axis; `say` gets why it does not ("" when it starts). */
void hmi_jog_attach(lv_obj_t *button, hmi_jog_way_t way, hmi_say_t say);
/** Every poll of the page: says when the guard stopped an axis. */
void hmi_jog_poll(hmi_say_t say);
/** Let go of a button held (the page closes, a dialog opens). */
void hmi_jog_release(void);
/** Why the guard refused or stopped a move */
const char *hmi_jog_guard_text(inspect_jog_t why);
/** Buttons (in the order of hmi_jog_way_t) that would do nothing now are drawn pale; a tap still says why. */
void hmi_jog_pale(lv_obj_t *const jog[4], const inspect_view_t *v);

/** The line of a MANUAL page: what was done or refused stands there for some seconds, else what the machine
 *  does or needs, else what a tap on an arrow does. Owned by the page. */
typedef struct {
    lv_obj_t *box, *text;
    char notice[200];
    bool bad;
    uint32_t at; /* 0: no notice */
} hmi_strip_t;
void hmi_strip_create(hmi_strip_t *s, lv_obj_t *parent);
/** "" clears it. */
void hmi_strip_say(hmi_strip_t *s, const char *text, bool bad);
void hmi_strip_update(hmi_strip_t *s, const inspect_view_t *v);
/** Stop a run, a jog and every axis: STOP of the MANUAL pages (hmi_page_manual.c). */
void hmi_stop_all(void);

/** The arrow on a jog button: up, down, left (X away), right (X towards the phone) */
lv_obj_t *hmi_jog_arrow(lv_obj_t *parent, hmi_jog_way_t way, int32_t size, uint32_t color);

/* ---- Settings sub-pages ---- */
typedef enum {
    HMI_SET_SERVO,
    HMI_SET_ETHERCAT,
    HMI_SET_SYSTEM,
    HMI_SET_INFO,
    HMI_SET_IO, /* IO monitor (hmi_page_io.c), off the rail on the 4" layout */
    HMI_SET_LOADCELL, /* Load cell: live reading and calibration (hmi_page_loadcell.c) */
    HMI_SET_RESULT, /* Results: USB flash disk, QR scanner, clock, counter (hmi_page_result.c) */
    HMI_SET_PRESS,  /* Impact press: standby and contact search of every point (hmi_page_press.c) */
    HMI_SET_COUNT,
} hmi_settings_sub_t;

/** Open a Settings sub-page from another page; asynchronous, after the calling event. */
void hmi_settings_open(hmi_settings_sub_t sub);
static inline void hmi_settings_open_ethercat(void)
{
    hmi_settings_open(HMI_SET_ETHERCAT);
}

/** Settings > EtherCAT content below the breadcrumb row `head` (hmi_page_ethercat.c). */
void hmi_ethercat_create(lv_obj_t *root, lv_obj_t *head);
/** Settings > Servo (hmi_page_servo.c). */
void hmi_servo_create(lv_obj_t *root, lv_obj_t *head);

/** Settings > Load cell: live reading and calibration (hmi_page_loadcell.c). */
void hmi_loadcell_create(lv_obj_t *root, lv_obj_t *head);
/** Settings > Results and USB (hmi_page_result.c). */
void hmi_result_create(lv_obj_t *root, lv_obj_t *head);
/** Settings > Impact press: standby and contact search (hmi_page_press.c). */
void hmi_press_create(lv_obj_t *root, lv_obj_t *head);

/** Settings > About: memory, firmware, chip, uptime (hmi_page_info.c). */
void hmi_info_create(lv_obj_t *root, lv_obj_t *head);
/** Luckfox Lume: the LAN address and whether the remote screen (VNC) is on (luckfox/hmi/hmi_remote_lume.c). */
void hmi_net_text(char *t, size_t len);

/** Topology request to the EtherCAT task (hmi_config_t.bus_request). @return false if refused */
bool hmi_bus_request(hmi_bus_req_t req);


/** Card with an info icon, a bold title, a text and an optional button (`button` NULL = none). */
lv_obj_t *hmi_info_card(lv_obj_t *parent, const char *title, const char *text, const char *button,
                        lv_event_cb_t button_cb);

/* ---- Axis helpers shared by Manual, Teaching and Servo (hmi_axis.c) ---- */
#define HMI_ASSUMED_UNITS_PER_REV 10000u /* when the drive reports none (unverified) */

/** `units_per_rev`, or HMI_ASSUMED_UNITS_PER_REV if it is 0. */
uint32_t hmi_upr(uint32_t units_per_rev);
/** rpm (or rpm/s) to position units/s (or units/s^2), at least 1. */
uint32_t hmi_rpm_to_units(uint32_t upr, double rpm);

/** Display scale of an axis: its unit (mm, deg) once its Distance/Rev is set, else rev and rpm. */
typedef struct {
    double units_per_pos; /* drive position units per displayed position unit */
    double rpm_per_speed; /* motor rpm per displayed speed unit */
    const char *pos;      /* "mm" or "rev" */
    const char *speed;    /* "mm/s" or "rpm" */
    int speed_decimals;
} hmi_scale_t;

void hmi_axis_scale(const char *name, uint32_t units_per_rev, hmi_scale_t *out);
/** The same from settings not saved yet (Settings > Servo while editing). */
void hmi_scale_of(const machine_axis_cfg_t *cfg, uint32_t units_per_rev, hmi_scale_t *out);

#define HMI_AXIS_LABEL_LEN 16
/** Name of a drive as the operator knows it: "X · AX1" for one the machine setup gives a role, else "AX1". */
void hmi_axis_label(const char *name, char out[HMI_AXIS_LABEL_LEN]);
/** Short name of a unit: "rev", "mm", "deg". */
const char *hmi_unit_name(uint8_t unit);
double hmi_to_pos(const hmi_scale_t *s, int32_t units);
int32_t hmi_from_pos(const hmi_scale_t *s, double pos);
double hmi_rpm_to_speed(const hmi_scale_t *s, double rpm);
double hmi_speed_to_rpm(const hmi_scale_t *s, double speed);
/** Largest position (displayed unit) that fits the drive's 32-bit position. */
double hmi_pos_limit(const hmi_scale_t *s);

/**
 * Why the screen may not send this axis command now, NULL if it may (review, 2026-12-13):
 *   - while a run is in progress the run owns the axes: only Stop and jog release go;
 *   - with the emergency stop on nothing switches on or moves: servo off, reset and Stop go.
 */
const char *hmi_axis_refusal(uint8_t code, int8_t dir);
/** True while a run (cycle, homing, go-to...) is in progress: settings that change it are refused. */
bool hmi_run_in_progress(void);
/**
 * Queue a command for axis `index` (speed in motor rpm). The speed is limited to the axis' Max
 * speed and the ramps follow its Acc/Dec times (Settings > Servo).
 * A move of X or Y is asked of the guard first (inspect_jog_ask()), which may also slow it down.
 * @return false if refused (hmi_axis_refusal(), the guard) or the queue is full: hmi_axis_why()
 */
bool hmi_axis_cmd(int index, const char *name, uint32_t upr, uint8_t code, int8_t dir, int32_t position, double rpm);
/** Why the last hmi_axis_cmd() returned false */
const char *hmi_axis_why(void);
/** Tell the axis its new units per revolution after Pulse/Rev was written to the drive. */
bool hmi_axis_set_units_per_rev(int index, uint32_t units_per_rev);

/* ---- Display settings (hmi_display.c) ---- */
/** Load the settings from the machine store and hook the colour balance into `disp`; before the
 *  first frame. */
esp_err_t hmi_display_init(lv_display_t *disp, const hmi_config_t *cfg);

/** Watch `indev` for the screen timeouts (wraps its read callback); `indev` may be NULL. */
void hmi_screen_start(lv_indev_t *indev);

/** Switch the backlight on once the first frame is rendered; LVGL lock held. */
esp_err_t hmi_display_light(void);

/** Frame buffer of `panel` for the console command 'screenshot' (hmi_screenshot.c). */
void hmi_screenshot_init(esp_lcd_panel_handle_t panel);

#if CONFIG_BOARD_LCD_DOUBLE_FB
/** Tear-free flush on two frame buffers (hmi_flip.c); call with the LVGL lock held. */
esp_err_t hmi_flip_start(lv_display_t *disp, esp_lcd_panel_handle_t panel);
/** The frame buffer on screen (or about to be, at the next frame boundary). */
const void *hmi_flip_front(void);
#endif

/** Start measuring CPU load and frames of `disp` (hmi_cpu.c); LVGL lock held. */
void hmi_cpu_start(lv_display_t *disp);

/** Record touches for the console command 'touchlog' (hmi_touchlog.c); `indev` may be NULL. */
void hmi_touchlog_start(lv_indev_t *indev);

/** Seqlock read of the last hmi_publish_bus_status(). @return false if nothing published yet. */
bool hmi_bus_status_read(hmi_bus_status_t *out);
