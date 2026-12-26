/*
 * NVS on Linux (Luckfox Lume): LUME_DATA_DIR/nvs/<namespace>/<key>, one file per key holding a type
 * byte and the value. A set writes <key>.tmp, syncs it and renames it over the key, so a power cut
 * leaves either value; nvs_commit() has nothing left to do.
 */

#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "lume_port.h"
#include "nvs.h"
#include "nvs_flash.h"

#define MAX_HANDLES 32
#define MAX_VALUE   (64 * 1024)

typedef struct {
    bool used;
    bool writable;
    char ns[NVS_NS_NAME_MAX_SIZE];
} handle_t;

static handle_t s_h[MAX_HANDLES];
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static char s_root[256];

static const char *root(void)
{
    if (s_root[0] == 0) {
        snprintf(s_root, sizeof(s_root), "%s/nvs", lume_data_dir());
        lume_mkdirs(s_root);
    }
    return s_root;
}

static bool name_ok(const char *s)
{
    if (s == NULL || *s == 0 || strlen(s) >= NVS_KEY_NAME_MAX_SIZE) {
        return false;
    }
    for (; *s; s++) {
        if (*s == '/' || *s == '.' || (unsigned char)*s < 0x20) {
            return false;
        }
    }
    return true;
}

static handle_t *get(nvs_handle_t h)
{
    return (h >= 1 && h <= MAX_HANDLES && s_h[h - 1].used) ? &s_h[h - 1] : NULL;
}

esp_err_t nvs_flash_init(void)
{
    return lume_mkdirs(root()) ? ESP_OK : ESP_FAIL;
}

static void remove_tree(const char *path)
{
    DIR *d = opendir(path);
    if (d == NULL) {
        return;
    }
    struct dirent *e;
    char p[512];
    while ((e = readdir(d)) != NULL) {
        if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) {
            continue;
        }
        snprintf(p, sizeof(p), "%s/%s", path, e->d_name);
        struct stat st;
        if (stat(p, &st) == 0 && S_ISDIR(st.st_mode)) {
            remove_tree(p);
            rmdir(p);
        } else {
            unlink(p);
        }
    }
    closedir(d);
}

esp_err_t nvs_flash_erase(void)
{
    pthread_mutex_lock(&s_lock);
    remove_tree(root());
    pthread_mutex_unlock(&s_lock);
    return ESP_OK;
}

esp_err_t nvs_open(const char *ns, nvs_open_mode_t mode, nvs_handle_t *out)
{
    if (!name_ok(ns) || out == NULL) {
        return ESP_ERR_NVS_INVALID_NAME;
    }
    char dir[320];
    snprintf(dir, sizeof(dir), "%s/%s", root(), ns);
    if (mode == NVS_READONLY) {
        struct stat st;
        if (stat(dir, &st) != 0) {
            return ESP_ERR_NVS_NOT_FOUND; /* as NVS: a namespace that was never written */
        }
    } else if (!lume_mkdirs(dir)) {
        return ESP_FAIL;
    }
    pthread_mutex_lock(&s_lock);
    for (int i = 0; i < MAX_HANDLES; i++) {
        if (!s_h[i].used) {
            s_h[i].used = true;
            s_h[i].writable = mode == NVS_READWRITE;
            snprintf(s_h[i].ns, sizeof(s_h[i].ns), "%s", ns);
            *out = (nvs_handle_t)(i + 1);
            pthread_mutex_unlock(&s_lock);
            return ESP_OK;
        }
    }
    pthread_mutex_unlock(&s_lock);
    return ESP_ERR_NO_MEM;
}

void nvs_close(nvs_handle_t h)
{
    pthread_mutex_lock(&s_lock);
    handle_t *p = get(h);
    if (p) {
        p->used = false;
    }
    pthread_mutex_unlock(&s_lock);
}

esp_err_t nvs_commit(nvs_handle_t h)
{
    return get(h) ? ESP_OK : ESP_ERR_NVS_INVALID_HANDLE;
}

static esp_err_t key_path(nvs_handle_t h, const char *key, bool write, char *out, size_t len)
{
    handle_t *p = get(h);
    if (p == NULL) {
        return ESP_ERR_NVS_INVALID_HANDLE;
    }
    if (write && !p->writable) {
        return ESP_ERR_NVS_READ_ONLY;
    }
    if (!name_ok(key)) {
        return strlen(key ? key : "") >= NVS_KEY_NAME_MAX_SIZE ? ESP_ERR_NVS_KEY_TOO_LONG : ESP_ERR_NVS_INVALID_NAME;
    }
    snprintf(out, len, "%s/%s/%s", root(), p->ns, key);
    return ESP_OK;
}

static esp_err_t write_value(nvs_handle_t h, const char *key, nvs_type_t type, const void *v, size_t n)
{
    char path[400], tmp[410];
    esp_err_t err = key_path(h, key, true, path, sizeof(path));
    if (err != ESP_OK) {
        return err;
    }
    if (n > MAX_VALUE) {
        return ESP_ERR_NVS_INVALID_LENGTH;
    }
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        return ESP_FAIL;
    }
    const uint8_t t = (uint8_t)type;
    bool ok = write(fd, &t, 1) == 1 && (n == 0 || write(fd, v, n) == (ssize_t)n) && fsync(fd) == 0;
    ok = close(fd) == 0 && ok;
    if (!ok || rename(tmp, path) != 0) {
        unlink(tmp);
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* Reads the value into out (up to *len bytes); *len = its size. out NULL: size only. */
static esp_err_t read_value(nvs_handle_t h, const char *key, nvs_type_t type, void *out, size_t *len)
{
    char path[400];
    esp_err_t err = key_path(h, key, false, path, sizeof(path));
    if (err != ESP_OK) {
        return err;
    }
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    struct stat st;
    uint8_t t = 0;
    if (fstat(fd, &st) != 0 || st.st_size < 1 || read(fd, &t, 1) != 1) {
        close(fd);
        return ESP_ERR_NVS_NOT_FOUND;
    }
    if (t != (uint8_t)type) {
        close(fd);
        return ESP_ERR_NVS_TYPE_MISMATCH;
    }
    const size_t size = (size_t)st.st_size - 1;
    if (out == NULL) {
        close(fd);
        *len = size;
        return ESP_OK;
    }
    if (*len < size) {
        close(fd);
        *len = size;
        return ESP_ERR_NVS_INVALID_LENGTH;
    }
    ssize_t r = size ? read(fd, out, size) : 0;
    close(fd);
    if (r != (ssize_t)size) {
        return ESP_FAIL;
    }
    *len = size;
    return ESP_OK;
}

esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *value, size_t len)
{
    return write_value(h, key, NVS_TYPE_BLOB, value, len);
}

esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *len)
{
    return len ? read_value(h, key, NVS_TYPE_BLOB, out, len) : ESP_ERR_INVALID_ARG;
}

esp_err_t nvs_set_str(nvs_handle_t h, const char *key, const char *value)
{
    return write_value(h, key, NVS_TYPE_STR, value, strlen(value) + 1);
}

esp_err_t nvs_get_str(nvs_handle_t h, const char *key, char *out, size_t *len)
{
    return len ? read_value(h, key, NVS_TYPE_STR, out, len) : ESP_ERR_INVALID_ARG;
}

#define NVS_INT(sfx, type, tcode)                                                                        \
    esp_err_t nvs_set_##sfx(nvs_handle_t h, const char *key, type value)                                 \
    {                                                                                                    \
        return write_value(h, key, tcode, &value, sizeof(value));                                        \
    }                                                                                                    \
    esp_err_t nvs_get_##sfx(nvs_handle_t h, const char *key, type *out)                                  \
    {                                                                                                    \
        size_t n = sizeof(*out);                                                                         \
        type v;                                                                                          \
        esp_err_t err = read_value(h, key, tcode, &v, &n);                                               \
        if (err == ESP_OK && n == sizeof(v)) {                                                           \
            *out = v;                                                                                    \
        }                                                                                                \
        return err == ESP_OK && n != sizeof(v) ? ESP_ERR_NVS_TYPE_MISMATCH : err;                        \
    }
NVS_INT(u8, uint8_t, NVS_TYPE_U8)
NVS_INT(i8, int8_t, NVS_TYPE_I8)
NVS_INT(u16, uint16_t, NVS_TYPE_U16)
NVS_INT(i16, int16_t, NVS_TYPE_I16)
NVS_INT(u32, uint32_t, NVS_TYPE_U32)
NVS_INT(i32, int32_t, NVS_TYPE_I32)
NVS_INT(u64, uint64_t, NVS_TYPE_U64)
NVS_INT(i64, int64_t, NVS_TYPE_I64)

esp_err_t nvs_erase_key(nvs_handle_t h, const char *key)
{
    char path[400];
    esp_err_t err = key_path(h, key, true, path, sizeof(path));
    if (err != ESP_OK) {
        return err;
    }
    return unlink(path) == 0 ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}

esp_err_t nvs_erase_all(nvs_handle_t h)
{
    handle_t *p = get(h);
    if (p == NULL) {
        return ESP_ERR_NVS_INVALID_HANDLE;
    }
    if (!p->writable) {
        return ESP_ERR_NVS_READ_ONLY;
    }
    char dir[320];
    snprintf(dir, sizeof(dir), "%s/%s", root(), p->ns);
    remove_tree(dir);
    return ESP_OK;
}

/* ---- iterator over one namespace ---- */

struct nvs_opaque_iterator_t {
    DIR *dir;
    char ns[NVS_NS_NAME_MAX_SIZE];
    char path[320];
    nvs_type_t want;
    nvs_entry_info_t cur;
};

static bool next_entry(struct nvs_opaque_iterator_t *it)
{
    struct dirent *e;
    while ((e = readdir(it->dir)) != NULL) {
        if (!name_ok(e->d_name)) {
            continue; /* ".", "..", "*.tmp" */
        }
        char p[400];
        snprintf(p, sizeof(p), "%s/%s", it->path, e->d_name);
        int fd = open(p, O_RDONLY | O_CLOEXEC);
        uint8_t t = 0;
        bool ok = fd >= 0 && read(fd, &t, 1) == 1;
        if (fd >= 0) {
            close(fd);
        }
        if (!ok || (it->want != NVS_TYPE_ANY && t != (uint8_t)it->want)) {
            continue;
        }
        snprintf(it->cur.namespace_name, sizeof(it->cur.namespace_name), "%s", it->ns);
        snprintf(it->cur.key, sizeof(it->cur.key), "%s", e->d_name);
        it->cur.type = (nvs_type_t)t;
        return true;
    }
    return false;
}

esp_err_t nvs_entry_find(const char *part, const char *ns, nvs_type_t type, nvs_iterator_t *out)
{
    (void)part;
    *out = NULL;
    if (!name_ok(ns)) {
        return ESP_ERR_NVS_NOT_FOUND;
    }
    struct nvs_opaque_iterator_t *it = calloc(1, sizeof(*it));
    if (it == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(it->ns, sizeof(it->ns), "%s", ns);
    snprintf(it->path, sizeof(it->path), "%s/%s", root(), ns);
    it->want = type;
    it->dir = opendir(it->path);
    if (it->dir == NULL || !next_entry(it)) {
        nvs_release_iterator(it);
        return ESP_ERR_NVS_NOT_FOUND;
    }
    *out = it;
    return ESP_OK;
}

esp_err_t nvs_entry_next(nvs_iterator_t *it)
{
    if (it == NULL || *it == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!next_entry(*it)) {
        nvs_release_iterator(*it);
        *it = NULL;
        return ESP_ERR_NVS_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *out)
{
    if (it == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = it->cur;
    return ESP_OK;
}

void nvs_release_iterator(nvs_iterator_t it)
{
    if (it) {
        if (it->dir) {
            closedir(it->dir);
        }
        free(it);
    }
}
