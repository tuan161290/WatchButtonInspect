/*
 * VNC server (RFB 3.3 to 3.8, RFC 6143) for the screen of the Luckfox Lume: TightVNC Viewer on a PC in the LAN shows
 * the HMI and its mouse taps it. One viewer at a time.
 *
 * It must not slow the machine down:
 *   - one thread, SCHED_IDLE, on the CPUs besides the EtherCAT one: whatever else wants to run goes first;
 *   - it reads the picture LVGL keeps anyway (lume_present_shadow()) and takes no lock of LVGL's. It compares that
 *     with what the viewer has, in tiles of 16 x 16, at most every FRAME_MS, and sends the tiles that differ. A tile
 *     read while LVGL writes it is sent again next time;
 *   - without a viewer it only waits for a connection.
 * It listens on the LAN port only (eth0), never on the servos' port.
 *
 * No password is asked (user, 2026-12-28): whoever is in the LAN gets the screen. 'vnc password <6 to 8 characters>' on
 * the console sets one, 'vnc open' removes it, 'vnc off' switches the server off; the file vnc.pw in the settings
 * folder keeps that. VNC does not encrypt the picture: for the LAN of the factory, not the Internet.
 *
 * The mouse reaches LVGL through lume_vnc_touch(), in the touch read of the board (board_display_lume.c). What a viewer
 * may not do - start, home, jog, servos, valves - is refused in luckfox/hmi/hmi_remote_lume.c.
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "board_display.h"
#include "board_display_lume.h"
#include "esp_console.h"
#include "esp_log.h"
#include "lume_port.h"
#include "lvgl.h"
#include "vnc_lume.h"

static const char *TAG = "vnc";

#define PORT        5900
#define FRAME_MS    100   /* at most 10 pictures a second */
#define LOCAL_MS    3000  /* this long after a touch at the machine the viewer's mouse does nothing */
#define AUTH_MS     60000 /* time to type the password */
#define MSG_MS      5000  /* a message begun must be complete, and a write done, within this */
#define FAIL_MS     2000  /* after a wrong password */
#define PW_MIN      6
#define PW_MAX      8     /* the protocol uses no more */

#define UI_W BOARD_LCD_H_RES
#define UI_H BOARD_LCD_V_RES
#define TILE 16
#define COLS ((UI_W + TILE - 1) / TILE)
#define ROWS ((UI_H + TILE - 1) / TILE)
_Static_assert(sizeof(lume_px_t) == 2, "the server sends RGB565 pictures");

#define ENC_RAW     0
#define ENC_HEXTILE 5

static atomic_uint s_peer;   /* the viewer's IPv4 address */
static atomic_uint s_session; /* number of the connection, 0: none */
static atomic_uint s_cfg;    /* counts the changes of the password */
static atomic_bool s_on;

uint32_t lume_vnc_peer(void)
{
    return atomic_load(&s_peer);
}

uint32_t lume_vnc_session(void)
{
    return atomic_load(&s_session);
}

bool lume_vnc_on(void)
{
    return atomic_load(&s_on);
}

const char *lume_vnc_ifname(void)
{
    return lume_env("EHMI_VNC_IF", "eth0");
}

uint32_t lume_vnc_address(void)
{
    struct ifreq r = {0};
    snprintf(r.ifr_name, sizeof(r.ifr_name), "%s", lume_vnc_ifname());
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    const bool ok = fd >= 0 && ioctl(fd, SIOCGIFADDR, &r) == 0;
    if (fd >= 0) {
        close(fd);
    }
    struct sockaddr_in a = {0};
    memcpy(&a, &r.ifr_addr, sizeof(a));
    return ok ? a.sin_addr.s_addr : 0;
}

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

/* ---- The mouse: server thread -> LVGL thread, one writer and one reader ---- */

typedef struct {
    int16_t x, y;
    bool down, lost; /* lost: the viewer is gone, a button held must not count as pressed */
} mouse_t;

#define RING 64
static mouse_t s_ring[RING];
static atomic_uint s_wr, s_rd;

static void mouse_put(mouse_t m)
{
    static mouse_t last;
    const bool change = m.down != last.down || m.lost;
    const unsigned w = atomic_load_explicit(&s_wr, memory_order_relaxed);
    const unsigned used = w - atomic_load_explicit(&s_rd, memory_order_acquire);
    if (used >= (change ? RING : RING / 2)) {
        return; /* LVGL does not read: moves are dropped first, so there is room for the changes */
    }
    s_ring[w % RING] = m;
    atomic_store_explicit(&s_wr, w + 1, memory_order_release);
    last = m;
}

/* LVGL thread from here on */
static mouse_t s_mouse; /* where the viewer's mouse is */
static enum { NOBODY, MACHINE, VIEWER } s_owner; /* of the press in progress */
static bool s_ignore;       /* the viewer's button until it is let go */
static uint32_t s_press;    /* number of the last press if it was the viewer's, else 0 */
static uint32_t s_presses;
static bool s_touched;
static int64_t s_touched_ms;
static pthread_t s_ui;
static bool s_ui_known;

/* Take the moves waiting, up to and including one change of the button: a quick click is not lost. */
static void mouse_take(void)
{
    const unsigned w = atomic_load_explicit(&s_wr, memory_order_acquire);
    unsigned r = atomic_load_explicit(&s_rd, memory_order_relaxed);
    bool changed = false;
    while (r != w && !changed) {
        const mouse_t m = s_ring[r++ % RING];
        changed = m.down != s_mouse.down || m.lost;
        s_mouse = m;
    }
    atomic_store_explicit(&s_rd, r, memory_order_release);
}

/* End the viewer's press without a click */
static void press_drop(void)
{
    lv_indev_t *indev = lv_indev_active();
    if (indev) {
        lv_indev_wait_release(indev);
    }
    s_owner = NOBODY;
}

void lume_vnc_touch(int32_t *x, int32_t *y, bool *pressed)
{
    s_ui = pthread_self();
    s_ui_known = true;
    mouse_take();
    if (!s_mouse.down) {
        s_ignore = false;
    }
    if (*pressed) { /* touched at the machine */
        s_touched = true;
        s_touched_ms = now_ms();
        s_ignore = s_mouse.down;
        if (s_owner == VIEWER) {
            press_drop();
            *pressed = false; /* once: the next read is the machine's press */
            return;
        }
        s_owner = MACHINE;
        s_press = 0;
        return;
    }
    if (s_owner == MACHINE) { /* let go at the machine */
        s_owner = NOBODY;
        return;
    }
    if (s_owner == NOBODY && s_mouse.down && !s_ignore) {
        if (s_touched && now_ms() - s_touched_ms < LOCAL_MS) {
            s_ignore = true;
        } else {
            s_owner = VIEWER;
            s_press = ++s_presses ? s_presses : ++s_presses;
        }
    }
    if (s_owner != VIEWER) {
        return;
    }
    *x = s_mouse.x;
    *y = s_mouse.y;
    *pressed = s_mouse.down;
    if (s_mouse.lost) {
        press_drop();
        *pressed = false;
    } else if (!s_mouse.down) {
        s_owner = NOBODY;
    }
}

uint32_t lume_vnc_remote_press(void)
{
    return s_ui_known && pthread_equal(pthread_self(), s_ui) ? s_press : 0;
}

/* ---- Output ---- */

static struct {
    int fd;
    bool failed;
    size_t n;
    uint8_t b[32 * 1024];
} s_out;

static void out_flush(void)
{
    size_t at = 0;
    while (!s_out.failed && at < s_out.n) {
        const ssize_t k = send(s_out.fd, s_out.b + at, s_out.n - at, MSG_NOSIGNAL); /* SO_SNDTIMEO */
        if (k > 0) {
            at += (size_t)k;
        } else if (k == 0 || errno != EINTR) {
            s_out.failed = true;
        }
    }
    s_out.n = 0;
}

static void out(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n) {
        size_t k = sizeof(s_out.b) - s_out.n;
        k = k < n ? k : n;
        memcpy(s_out.b + s_out.n, b, k);
        s_out.n += k;
        b += k;
        n -= k;
        if (s_out.n == sizeof(s_out.b)) {
            out_flush();
        }
    }
}

static void out8(uint8_t v)
{
    out(&v, 1);
}

static void out16(uint16_t v)
{
    const uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
    out(b, 2);
}

static void out32(uint32_t v)
{
    const uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
    out(b, 4);
}

/* ---- Input ---- */

static bool in(int fd, void *p, size_t n, int timeout_ms)
{
    uint8_t *b = p;
    const int64_t end = now_ms() + timeout_ms;
    while (n) {
        const int64_t left = end - now_ms();
        struct pollfd pf = {.fd = fd, .events = POLLIN};
        const int r = left > 0 ? poll(&pf, 1, (int)left) : 0;
        if (r < 0 && errno == EINTR) {
            continue;
        }
        const ssize_t k = r > 0 ? recv(fd, b, n, 0) : -1;
        if (k <= 0) {
            return false;
        }
        b += k;
        n -= (size_t)k;
    }
    return true;
}

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(p[0] << 8 | p[1]);
}

static uint32_t be32(const uint8_t *p)
{
    return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* ---- Pixels as the viewer wants them ---- */

static struct {
    int bytes;                   /* per pixel */
    uint32_t r[32], g[64], b[32]; /* channel -> its part of the pixel, for writing the low byte first */
} s_px;

static bool px_set(const uint8_t f[16])
{
    const int bpp = f[0];
    const bool big = f[2] != 0;
    if ((bpp != 8 && bpp != 16 && bpp != 32) || !f[3] || f[10] > 31 || f[11] > 31 || f[12] > 31) {
        return false; /* no colour maps */
    }
    s_px.bytes = bpp / 8;
    const uint32_t rm = be16(f + 4), gm = be16(f + 6), bm = be16(f + 8);
    for (uint32_t i = 0; i < 64; i++) {
        uint32_t v[3] = {(i * rm + 15) / 31 << f[10], (i * gm + 31) / 63 << f[11], (i * bm + 15) / 31 << f[12]};
        for (int k = 0; k < 3 && big; k++) {
            v[k] = bpp == 32 ? __builtin_bswap32(v[k]) : bpp == 16 ? __builtin_bswap16((uint16_t)v[k]) : v[k];
        }
        s_px.g[i] = v[1];
        if (i < 32) {
            s_px.r[i] = v[0];
            s_px.b[i] = v[2];
        }
    }
    return true;
}

static uint8_t *px_put(uint8_t *to, lume_px_t c)
{
    uint32_t v = s_px.r[c >> 11] | s_px.g[c >> 5 & 63] | s_px.b[c & 31];
    for (int i = 0; i < s_px.bytes; i++, v >>= 8) {
        *to++ = (uint8_t)v;
    }
    return to;
}

/* ---- Picture ---- */

static lume_px_t *s_sent; /* what the viewer has; kept after the first viewer */
static bool s_dirty[ROWS][COLS];

static int tile_w(int col)
{
    return col == COLS - 1 ? UI_W - col * TILE : TILE;
}

static int tile_h(int row)
{
    return row == ROWS - 1 ? UI_H - row * TILE : TILE;
}

/* Copy the tiles LVGL changed since the last time and mark them. */
static void picture_compare(const lume_px_t *shadow)
{
    for (int row = 0; row < ROWS; row++) {
        for (int col = 0; col < COLS; col++) {
            const size_t len = (size_t)tile_w(col) * sizeof(lume_px_t);
            size_t at = (size_t)row * TILE * UI_W + (size_t)col * TILE;
            for (int y = tile_h(row); y > 0; y--, at += UI_W) {
                if (memcmp(s_sent + at, shadow + at, len) != 0) {
                    memcpy(s_sent + at, shadow + at, len);
                    s_dirty[row][col] = true;
                }
            }
        }
    }
}

enum { HX_RAW = 1, HX_BG = 2, HX_FG = 4, HX_RECTS = 8, HX_COLOURED = 16 };

/* One tile as hextile; `bg`: the background of the tile before, `known` false: it had none. */
static void tile_hextile(int x0, int y0, int w, int h, lume_px_t *bg, bool *known)
{
    const lume_px_t *p = s_sent + (size_t)y0 * UI_W + x0;
    const lume_px_t a = p[0];
    lume_px_t b = a;
    int n_a = 0, n_b = 0, n_more = 0;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            const lume_px_t c = p[y * UI_W + x];
            if (c == a) {
                n_a++;
            } else if (n_b == 0 || c == b) {
                b = c;
                n_b++;
            } else {
                n_more++;
            }
        }
    }
    const lume_px_t back = n_a >= n_b ? a : b, fore = n_a >= n_b ? b : a;
    uint8_t t[2 + 2 * 4 + TILE * TILE * 4], *q = t + 1;
    uint8_t flags = 0;
    if (!*known || *bg != back) {
        flags |= HX_BG;
        q = px_put(q, back);
    }
    const uint8_t *const limit = t + 1 + w * h * s_px.bytes; /* not longer than raw */
    bool fits = true;
    if (n_b) {
        flags |= HX_RECTS | (n_more ? HX_COLOURED : HX_FG);
        if (!n_more) {
            q = px_put(q, fore);
        }
        uint8_t *const count = q++;
        int n = 0;
        uint32_t done[TILE] = {0};
        for (int y = 0; y < h && fits; y++) {
            for (int x = 0; x < w && fits; x++) {
                const lume_px_t c = p[y * UI_W + x];
                if (c == back || (done[y] >> x & 1)) {
                    continue;
                }
                int rw = 1, rh = 1;
                while (x + rw < w && p[y * UI_W + x + rw] == c && !(done[y] >> (x + rw) & 1)) {
                    rw++;
                }
                const uint32_t mask = ((1u << rw) - 1) << x;
                for (; y + rh < h; rh++) {
                    int k = 0;
                    while (k < rw && p[(y + rh) * UI_W + x + k] == c) {
                        k++;
                    }
                    if (k < rw || (done[y + rh] & mask)) {
                        break;
                    }
                }
                for (int k = 0; k < rh; k++) {
                    done[y + k] |= mask;
                }
                if (n == 255 || q + s_px.bytes + 2 > limit) {
                    fits = false;
                    break;
                }
                if (n_more) {
                    q = px_put(q, c);
                }
                *q++ = (uint8_t)(x << 4 | y);
                *q++ = (uint8_t)((rw - 1) << 4 | (rh - 1));
                n++;
            }
        }
        *count = (uint8_t)n;
    }
    if (fits) {
        *bg = back;
        *known = true;
    } else {
        flags = HX_RAW;
        q = t + 1;
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                q = px_put(q, p[y * UI_W + x]);
            }
        }
        *known = false; /* the next tile must name its colours */
    }
    t[0] = flags;
    out(t, (size_t)(q - t));
}

static void rect_send(int x, int y, int w, int h, bool hextile)
{
    out16((uint16_t)x);
    out16((uint16_t)y);
    out16((uint16_t)w);
    out16((uint16_t)h);
    out32(hextile ? ENC_HEXTILE : ENC_RAW);
    if (!hextile) {
        uint8_t line[UI_W * 4];
        for (int k = 0; k < h; k++) {
            uint8_t *q = line;
            for (int i = 0; i < w; i++) {
                q = px_put(q, s_sent[(size_t)(y + k) * UI_W + x + i]);
            }
            out(line, (size_t)(q - line));
        }
        return;
    }
    lume_px_t bg = 0;
    bool known = false;
    for (int ty = 0; ty < h; ty += TILE) {
        for (int tx = 0; tx < w; tx += TILE) {
            tile_hextile(x + tx, y + ty, w - tx < TILE ? w - tx : TILE, h - ty < TILE ? h - ty : TILE, &bg, &known);
        }
    }
}

typedef struct {
    uint8_t col, row, cols, rows;
} span_t;

/* Send the changed tiles that touch the area asked for. @return false if there are none */
static bool update_send(int ax, int ay, int aw, int ah, bool hextile)
{
    static span_t span[ROWS * COLS / 2 + 1];
    int n = 0, above = 0, above_end = 0; /* the spans that end at the row above */
    for (int row = ay / TILE; row < ROWS && row * TILE < ay + ah; row++) {
        const int first = n;
        for (int col = ax / TILE; col < COLS && col * TILE < ax + aw; col++) {
            if (!s_dirty[row][col]) {
                continue;
            }
            const int from = col;
            for (; col < COLS && col * TILE < ax + aw && s_dirty[row][col]; col++) {
                s_dirty[row][col] = false;
            }
            int k = above;
            while (k < above_end && !(span[k].col == from && span[k].cols == col - from && span[k].row + span[k].rows == row)) {
                k++;
            }
            if (k < above_end) {
                span[k].rows++;
            } else {
                span[n++] = (span_t){(uint8_t)from, (uint8_t)row, (uint8_t)(col - from), 1};
            }
        }
        if (n > first) {
            above = first;
        }
        above_end = n;
    }
    if (n == 0) {
        return false;
    }
    out8(0); /* FramebufferUpdate */
    out8(0);
    out16((uint16_t)n);
    for (int i = 0; i < n; i++) {
        const int x = span[i].col * TILE, y = span[i].row * TILE;
        int w = span[i].cols * TILE, h = span[i].rows * TILE;
        w = x + w > UI_W ? UI_W - x : w;
        h = y + h > UI_H ? UI_H - y : h;
        rect_send(x, y, w, h, hextile);
    }
    out_flush();
    return true;
}

/* ---- Connection ---- */

typedef enum {
    ACCESS_OFF,
    ACCESS_OPEN, /* no password asked */
    ACCESS_PASSWORD,
} access_t;

static void password_path(char *path, size_t len)
{
    snprintf(path, len, "%s/vnc.pw", lume_data_dir());
}

/* No file: open. A file without a password in it is "off", or was cut short by a power failure: off as well, so a
 * password that was set is never lost silently. */
static access_t access_read(char pw[PW_MAX + 1])
{
    char path[280];
    password_path(path, sizeof(path));
    pw[0] = '\0';
    if (access(path, F_OK) != 0 && errno == ENOENT) {
        return ACCESS_OPEN;
    }
    return lume_read_text(path, pw, PW_MAX + 1) && strlen(pw) >= PW_MIN ? ACCESS_PASSWORD : ACCESS_OFF;
}

/* For root only, whatever file was there before */
static bool password_write(const char *path, const char *pw)
{
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
    if (fd < 0) {
        return false;
    }
    const ssize_t n = (ssize_t)strlen(pw);
    const bool ok = fchmod(fd, 0600) == 0 && write(fd, pw, (size_t)n) == n && fsync(fd) == 0;
    return close(fd) == 0 && ok;
}

/* VNC authentication. @return false: wrong, and the viewer was told */
static bool password_ask(int fd, const char *pw, int minor)
{
    uint8_t challenge[16], response[16];
    const int rnd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    const bool got = rnd >= 0 && read(rnd, challenge, sizeof(challenge)) == (ssize_t)sizeof(challenge);
    if (rnd >= 0) {
        close(rnd);
    }
    if (!got) {
        return false;
    }
    out(challenge, sizeof(challenge));
    out_flush();
    if (!in(fd, response, sizeof(response), AUTH_MS)) {
        return false;
    }
    if (lume_vnc_auth_ok(pw, challenge, response)) {
        return true;
    }
    ESP_LOGW(TAG, "wrong password");
    usleep(FAIL_MS * 1000);
    out32(1);
    if (minor >= 8) {
        static const char why[] = "Wrong password";
        out32(sizeof(why) - 1);
        out(why, sizeof(why) - 1);
    }
    out_flush();
    return false;
}

static bool handshake(int fd)
{
    char pw[PW_MAX + 1];
    const access_t access = access_read(pw);
    if (access == ACCESS_OFF) {
        return false;
    }
    const uint8_t kind = access == ACCESS_OPEN ? 1 : 2; /* None, VNC authentication */
    out("RFB 003.008\n", 12);
    out_flush();
    char v[13] = "";
    int major = 0, minor = 0;
    if (!in(fd, v, 12, MSG_MS) || sscanf(v, "RFB %3d.%3d", &major, &minor) != 2 || major != 3) {
        return false;
    }
    if (minor >= 7) {
        uint8_t type = 0;
        out8(1); /* one kind to choose from */
        out8(kind);
        out_flush();
        if (!in(fd, &type, 1, AUTH_MS) || type != kind) {
            return false;
        }
    } else {
        out32(kind);
    }
    if (kind == 2 && !password_ask(fd, pw, minor)) {
        return false;
    }
    if (kind == 2 || minor >= 8) { /* before 3.8 there is no result without a password */
        out32(0);
    }
    out_flush();
    uint8_t shared;
    if (!in(fd, &shared, 1, MSG_MS)) {
        return false;
    }
    static const uint8_t native[16] = {16, 16, 0, 1, 0, 31, 0, 63, 0, 31, 11, 5, 0};
    static const char name[] = "Phone Button Inspect";
    (void)px_set(native);
    out16(UI_W);
    out16(UI_H);
    out(native, sizeof(native));
    out32(sizeof(name) - 1);
    out(name, sizeof(name) - 1);
    out_flush();
    return !s_out.failed;
}

typedef struct {
    bool hextile;
    bool asked; /* the viewer waits for a picture */
    int x, y, w, h;
} viewer_t;

static bool message(int fd, viewer_t *v)
{
    uint8_t type, m[20];
    if (!in(fd, &type, 1, MSG_MS)) {
        return false;
    }
    switch (type) {
    case 0: /* SetPixelFormat */
        if (!in(fd, m, 19, MSG_MS) || !px_set(m + 3)) {
            return false;
        }
        memset(s_dirty, 1, sizeof(s_dirty));
        return true;
    case 2: /* SetEncodings */
        if (!in(fd, m, 3, MSG_MS)) {
            return false;
        }
        v->hextile = false;
        for (int n = be16(m + 1); n > 0; n--) {
            if (!in(fd, m, 4, MSG_MS)) {
                return false;
            }
            v->hextile |= be32(m) == ENC_HEXTILE;
        }
        return true;
    case 3: /* FramebufferUpdateRequest */
        if (!in(fd, m, 9, MSG_MS)) {
            return false;
        }
        v->x = be16(m + 1);
        v->y = be16(m + 3);
        v->w = be16(m + 5);
        v->h = be16(m + 7);
        v->asked = true;
        for (int row = v->y / TILE; !m[0] && row < ROWS && row * TILE < v->y + v->h; row++) { /* not incremental */
            for (int col = v->x / TILE; col < COLS && col * TILE < v->x + v->w; col++) {
                s_dirty[row][col] = true;
            }
        }
        return true;
    case 4: /* KeyEvent: the HMI has its own keyboard on the screen */
        return in(fd, m, 7, MSG_MS);
    case 5: /* PointerEvent */
        if (!in(fd, m, 5, MSG_MS)) {
            return false;
        }
        const int x = be16(m + 1), y = be16(m + 3);
        mouse_put((mouse_t){.x = (int16_t)(x < UI_W ? x : UI_W - 1),
                            .y = (int16_t)(y < UI_H ? y : UI_H - 1),
                            .down = m[0] & 1});
        return true;
    case 6: /* ClientCutText */
        if (!in(fd, m, 7, MSG_MS)) {
            return false;
        }
        for (uint32_t n = be32(m + 3); n > 0;) {
            const uint32_t k = n < sizeof(m) ? n : sizeof(m);
            if (n > 1024 * 1024 || !in(fd, m, k, MSG_MS)) {
                return false;
            }
            n -= k;
        }
        return true;
    default:
        ESP_LOGW(TAG, "unknown message %u", type);
        return false;
    }
}

static void serve(int fd, int listener, unsigned cfg)
{
    viewer_t v = {0};
    int64_t next = 0;
    memset(s_dirty, 1, sizeof(s_dirty));
    while (!s_out.failed && atomic_load(&s_cfg) == cfg) {
        const int64_t left = next - now_ms();
        struct pollfd pf[2] = {{.fd = fd, .events = POLLIN}, {.fd = listener, .events = POLLIN}};
        const int r = poll(pf, 2, !v.asked ? 1000 : left > 0 ? (int)left : 0);
        if (r < 0 && errno != EINTR) {
            return;
        }
        if (r > 0 && pf[1].revents) { /* a second viewer: not while this one is here */
            const int other = accept4(listener, NULL, NULL, SOCK_CLOEXEC);
            if (other >= 0) {
                close(other);
            }
        }
        if (r > 0 && pf[0].revents && !message(fd, &v)) {
            return;
        }
        const lume_px_t *shadow = lume_present_shadow();
        if (v.asked && shadow && now_ms() >= next) {
            next = now_ms() + FRAME_MS;
            picture_compare(shadow);
            v.asked = !update_send(v.x, v.y, v.w, v.h, v.hextile);
        }
    }
}

static void viewer(int fd, int listener, uint32_t addr)
{
    const int on = 1, idle = 5, every = 2, count = 3;
    const unsigned gone = 10000; /* ms without an answer: a cable pulled out */
    const struct timeval tv = {.tv_sec = MSG_MS / 1000};
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &gone, sizeof(gone));
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &every, sizeof(every));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    s_out.fd = fd;
    s_out.n = 0;
    s_out.failed = false;
    const unsigned cfg = atomic_load(&s_cfg);
    if (s_sent == NULL) {
        s_sent = calloc((size_t)UI_W * UI_H, sizeof(lume_px_t));
    }
    if (s_sent == NULL || !handshake(fd)) {
        return;
    }
    char name[INET_ADDRSTRLEN] = "";
    inet_ntop(AF_INET, &addr, name, sizeof(name));
    ESP_LOGI(TAG, "viewer %s connected", name);
    static unsigned n;
    n = n + 1 ? n + 1 : 1;
    atomic_store(&s_session, n);
    atomic_store(&s_peer, addr);
    serve(fd, listener, cfg);
    atomic_store(&s_session, 0);
    atomic_store(&s_peer, 0);
    mouse_put((mouse_t){.lost = true});
    ESP_LOGI(TAG, "viewer %s gone", name);
}

static int listen_open(void)
{
    const int fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    const int on = 1;
    const char *ifname = lume_vnc_ifname();
    const struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(PORT)};
    if (fd >= 0 && setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) == 0 &&
        setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, ifname, (socklen_t)strlen(ifname) + 1) == 0 &&
        bind(fd, (const struct sockaddr *)&a, sizeof(a)) == 0 && listen(fd, 2) == 0) {
        ESP_LOGI(TAG, "on: %s port %d", ifname, PORT);
        return fd;
    }
    static bool said;
    if (!said) {
        said = true;
        ESP_LOGE(TAG, "%s port %d: %s (tried again every 10 s)", ifname, PORT, strerror(errno));
    }
    if (fd >= 0) {
        close(fd);
    }
    return -1;
}

static void *server(void *arg)
{
    (void)arg;
    pthread_setname_np(pthread_self(), "vnc");
    lume_keep_off_rt_cpu();
    const struct sched_param sp = {0};
    if (sched_setscheduler(0, SCHED_IDLE, &sp) != 0) {
        ESP_LOGW(TAG, "SCHED_IDLE refused: %s", strerror(errno));
    }
    int listener = -1;
    for (;;) {
        char pw[PW_MAX + 1] = "";
        const unsigned cfg = atomic_load(&s_cfg);
        const bool on = access_read(pw) != ACCESS_OFF;
        atomic_store(&s_on, on);
        if (on && listener < 0) {
            listener = listen_open();
        } else if (!on && listener >= 0) {
            close(listener);
            listener = -1;
            ESP_LOGI(TAG, "off");
        }
        for (int i = 0; i < 10 && atomic_load(&s_cfg) == cfg; i++) {
            if (listener < 0) {
                sleep(1);
                continue;
            }
            i = 0;
            struct pollfd pf = {.fd = listener, .events = POLLIN};
            if (poll(&pf, 1, 1000) <= 0) {
                continue;
            }
            struct sockaddr_in from = {0};
            socklen_t len = sizeof(from);
            const int fd = accept4(listener, (struct sockaddr *)&from, &len, SOCK_CLOEXEC);
            if (fd >= 0) {
                viewer(fd, listener, from.sin_addr.s_addr);
                close(fd);
            }
        }
    }
    return NULL;
}

/* ---- Console ---- */

static int cmd_vnc(int argc, char **argv)
{
    char path[280];
    password_path(path, sizeof(path));
    if (argc == 1) {
        static const char *const how[] = {"off", "on without a password", "on with a password"};
        char pw[PW_MAX + 1];
        char name[INET_ADDRSTRLEN] = "none";
        const uint32_t peer = lume_vnc_peer();
        if (peer) {
            inet_ntop(AF_INET, &peer, name, sizeof(name));
        }
        printf("VNC %s, %s port %d, viewer: %s\n", how[access_read(pw)], lume_vnc_ifname(), PORT, name);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0) {
        if (!password_write(path, "off")) { /* shorter than a password */
            printf("%s: %s\n", path, strerror(errno));
            return 1;
        }
    } else if (argc == 2 && strcmp(argv[1], "open") == 0) {
        if (unlink(path) != 0 && errno != ENOENT) {
            printf("%s: %s\n", path, strerror(errno));
            return 1;
        }
    } else if (argc == 3 && strcmp(argv[1], "password") == 0) {
        const size_t n = strlen(argv[2]);
        if (n < PW_MIN || n > PW_MAX) {
            printf("The password needs %d to %d characters.\n", PW_MIN, PW_MAX);
            return 1;
        }
        if (!password_write(path, argv[2])) {
            printf("%s: %s\n", path, strerror(errno));
            return 1;
        }
    } else {
        printf("vnc | vnc open | vnc password <%d to %d characters> | vnc off\n", PW_MIN, PW_MAX);
        return 1;
    }
    atomic_fetch_add(&s_cfg, 1); /* a viewer connected is sent away */
    printf("VNC %s.\n", argc == 3 ? "on with a password" : argv[1][1] == 'p' ? "on without a password" : "off");
    return 0;
}

void lume_vnc_start(void)
{
    const esp_console_cmd_t cmd = {.command = "vnc",
                                   .hint = "[open | password <pw> | off]",
                                   .help = "The screen on a PC (TightVNC Viewer): state, with or without a password, or off",
                                   .func = cmd_vnc};
    (void)esp_console_cmd_register(&cmd);
    hmi_remote_start();
    pthread_t t;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setstacksize(&a, 64 * 1024); /* locked in RAM */
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    if (pthread_create(&t, &a, server, NULL) != 0) {
        ESP_LOGE(TAG, "thread not started: no VNC");
    }
    pthread_attr_destroy(&a);
}
