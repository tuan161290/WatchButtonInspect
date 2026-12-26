/*
 * The flash partitions of the ESP firmware (firmware/partitions.csv) as files in LUME_DATA_DIR: mstore.bin
 * (machine data) and reslog.bin (history of the tested watches), erased bytes 0xFF. Writes behave like NOR
 * flash (only 1 -> 0, the file keeps the AND), so machine_store.c's and result_log.c's append-only logs and
 * their checks work unchanged. Each write and erase is followed by fdatasync(): a record survives a power
 * cut once the save returned.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "esp_log.h"
#include "esp_partition.h"
#include "lume_port.h"

static const char *TAG = "partition";

#define ERASE_SIZE 4096

static esp_partition_t s_parts[] = {
    {.label = "mstore", .size = LUME_MSTORE_SIZE, .fd = -1},
    {.label = "reslog", .size = LUME_RESLOG_SIZE, .fd = -1},
};
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;

static bool fill_ff(int fd, off_t from, off_t to)
{
    static uint8_t ff[ERASE_SIZE];
    memset(ff, 0xFF, sizeof(ff));
    for (off_t o = from; o < to; o += ERASE_SIZE) {
        size_t n = (size_t)(to - o < ERASE_SIZE ? to - o : ERASE_SIZE);
        if (pwrite(fd, ff, n, o) != (ssize_t)n) {
            return false;
        }
    }
    return true;
}

const esp_partition_t *esp_partition_find_first(esp_partition_type_t type, esp_partition_subtype_t subtype,
                                                const char *label)
{
    (void)subtype;
    esp_partition_t *p = NULL;
    for (size_t i = 0; label && i < sizeof(s_parts) / sizeof(s_parts[0]); i++) {
        p = strcmp(label, s_parts[i].label) == 0 ? &s_parts[i] : p;
    }
    if (type != ESP_PARTITION_TYPE_DATA || p == NULL) {
        return NULL;
    }
    pthread_mutex_lock(&s_lock);
    if (p->fd < 0) {
        char path[300];
        snprintf(path, sizeof(path), "%s/%s.bin", lume_data_dir(), p->label);
        int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
        struct stat st;
        if (fd < 0 || fstat(fd, &st) != 0) {
            ESP_LOGE(TAG, "%s: %s", path, strerror(errno));
            if (fd >= 0) {
                close(fd);
            }
            pthread_mutex_unlock(&s_lock);
            return NULL;
        }
        if (st.st_size < (off_t)p->size) { /* new (or short) file: the rest is erased flash */
            if (!fill_ff(fd, st.st_size, (off_t)p->size) || fdatasync(fd) != 0) {
                ESP_LOGE(TAG, "%s: cannot size it: %s", path, strerror(errno));
                close(fd);
                pthread_mutex_unlock(&s_lock);
                return NULL;
            }
        }
        p->type = ESP_PARTITION_TYPE_DATA;
        p->subtype = ESP_PARTITION_SUBTYPE_ANY;
        p->erase_size = ERASE_SIZE;
        p->fd = fd;
    }
    pthread_mutex_unlock(&s_lock);
    return p;
}

static bool in_range(const esp_partition_t *p, size_t off, size_t size)
{
    return p && p->fd >= 0 && off <= p->size && size <= p->size - off;
}

esp_err_t esp_partition_read(const esp_partition_t *p, size_t offset, void *dst, size_t size)
{
    if (!in_range(p, offset, size) || dst == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return pread(p->fd, dst, size, (off_t)offset) == (ssize_t)size ? ESP_OK : ESP_FAIL;
}

esp_err_t esp_partition_write(const esp_partition_t *p, size_t offset, const void *src, size_t size)
{
    if (!in_range(p, offset, size) || src == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t *old = malloc(size);
    if (old == NULL) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = ESP_FAIL;
    pthread_mutex_lock(&s_lock);
    if (pread(p->fd, old, size, (off_t)offset) == (ssize_t)size) {
        const uint8_t *s = src;
        for (size_t i = 0; i < size; i++) {
            old[i] &= s[i];
        }
        if (pwrite(p->fd, old, size, (off_t)offset) == (ssize_t)size && fdatasync(p->fd) == 0) {
            err = ESP_OK;
        }
    }
    pthread_mutex_unlock(&s_lock);
    free(old);
    return err;
}

esp_err_t esp_partition_erase_range(const esp_partition_t *p, size_t offset, size_t size)
{
    if (!in_range(p, offset, size) || offset % ERASE_SIZE || size % ERASE_SIZE) {
        return ESP_ERR_INVALID_ARG;
    }
    pthread_mutex_lock(&s_lock);
    esp_err_t err = fill_ff(p->fd, (off_t)offset, (off_t)(offset + size)) && fdatasync(p->fd) == 0 ? ESP_OK : ESP_FAIL;
    pthread_mutex_unlock(&s_lock);
    return err;
}
