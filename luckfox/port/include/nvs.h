/* NVS on Linux: one file per key, LUME_DATA_DIR/nvs/<namespace>/<key> (luckfox/port/nvs_file.c).
 * A value is written to <key>.tmp, synced and renamed, so a power cut leaves the old or the new. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NVS_DEFAULT_PART_NAME "nvs"
#define NVS_KEY_NAME_MAX_SIZE 16
#define NVS_NS_NAME_MAX_SIZE  NVS_KEY_NAME_MAX_SIZE

typedef uint32_t nvs_handle_t;
typedef enum { NVS_READONLY, NVS_READWRITE } nvs_open_mode_t;
typedef enum {
    NVS_TYPE_U8 = 0x01, NVS_TYPE_I8 = 0x11, NVS_TYPE_U16 = 0x02, NVS_TYPE_I16 = 0x12,
    NVS_TYPE_U32 = 0x04, NVS_TYPE_I32 = 0x14, NVS_TYPE_U64 = 0x08, NVS_TYPE_I64 = 0x18,
    NVS_TYPE_STR = 0x21, NVS_TYPE_BLOB = 0x42, NVS_TYPE_ANY = 0xff,
} nvs_type_t;

typedef struct {
    char namespace_name[NVS_NS_NAME_MAX_SIZE];
    char key[NVS_KEY_NAME_MAX_SIZE];
    nvs_type_t type;
} nvs_entry_info_t;
typedef struct nvs_opaque_iterator_t *nvs_iterator_t;

esp_err_t nvs_open(const char *ns, nvs_open_mode_t mode, nvs_handle_t *out);
void nvs_close(nvs_handle_t h);
esp_err_t nvs_commit(nvs_handle_t h);
esp_err_t nvs_erase_key(nvs_handle_t h, const char *key);
esp_err_t nvs_erase_all(nvs_handle_t h);

esp_err_t nvs_set_blob(nvs_handle_t h, const char *key, const void *value, size_t len);
/** `out` NULL: only the length. */
esp_err_t nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *len);
esp_err_t nvs_set_str(nvs_handle_t h, const char *key, const char *value);
esp_err_t nvs_get_str(nvs_handle_t h, const char *key, char *out, size_t *len);

#define NVS_INT_ACCESSORS(sfx, type)                                                                     \
    esp_err_t nvs_set_##sfx(nvs_handle_t h, const char *key, type value);                                \
    esp_err_t nvs_get_##sfx(nvs_handle_t h, const char *key, type *out);
NVS_INT_ACCESSORS(u8, uint8_t)
NVS_INT_ACCESSORS(i8, int8_t)
NVS_INT_ACCESSORS(u16, uint16_t)
NVS_INT_ACCESSORS(i16, int16_t)
NVS_INT_ACCESSORS(u32, uint32_t)
NVS_INT_ACCESSORS(i32, int32_t)
NVS_INT_ACCESSORS(u64, uint64_t)
NVS_INT_ACCESSORS(i64, int64_t)
#undef NVS_INT_ACCESSORS

/** Keys of `ns` (of any type when NVS_TYPE_ANY). */
esp_err_t nvs_entry_find(const char *part, const char *ns, nvs_type_t type, nvs_iterator_t *out);
esp_err_t nvs_entry_next(nvs_iterator_t *it);
esp_err_t nvs_entry_info(nvs_iterator_t it, nvs_entry_info_t *out);
void nvs_release_iterator(nvs_iterator_t it);

#ifdef __cplusplus
}
#endif
