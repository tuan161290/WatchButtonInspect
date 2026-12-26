/* A data partition as a file in LUME_DATA_DIR (<label>.bin, erased = 0xFF): "mstore" (machine_store.c) and
 * "reslog" (result.c). */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { ESP_PARTITION_TYPE_APP = 0, ESP_PARTITION_TYPE_DATA = 1 } esp_partition_type_t;
typedef enum { ESP_PARTITION_SUBTYPE_ANY = 0xff } esp_partition_subtype_t;
typedef enum { ESP_PARTITION_MMAP_DATA, ESP_PARTITION_MMAP_INST } esp_partition_mmap_memory_t;
typedef uint32_t esp_partition_mmap_handle_t;

typedef struct {
    esp_partition_type_t type;
    esp_partition_subtype_t subtype;
    uint32_t address;
    uint32_t size;
    uint32_t erase_size;
    char label[17];
    int fd; /* the backing file */
} esp_partition_t;

/** NULL for a label that is not known. */
const esp_partition_t *esp_partition_find_first(esp_partition_type_t type, esp_partition_subtype_t subtype,
                                                const char *label);
esp_err_t esp_partition_read(const esp_partition_t *p, size_t offset, void *dst, size_t size);
/** Like NOR flash: bits only go from 1 to 0 (the file keeps the AND of old and new). fdatasync after. */
esp_err_t esp_partition_write(const esp_partition_t *p, size_t offset, const void *src, size_t size);
esp_err_t esp_partition_erase_range(const esp_partition_t *p, size_t offset, size_t size);
/** Never maps: mlockall() in main would pin all 8 MB of the history in RAM. Callers read instead. */
static inline esp_err_t esp_partition_mmap(const esp_partition_t *p, size_t offset, size_t size,
                                           esp_partition_mmap_memory_t memory, const void **out,
                                           esp_partition_mmap_handle_t *handle)
{
    (void)p; (void)offset; (void)size; (void)memory; (void)handle;
    *out = NULL;
    return ESP_ERR_NOT_SUPPORTED;
}

#ifdef __cplusplus
}
#endif
