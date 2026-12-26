/* heap_caps on Linux: every capability is plain malloc; sizes come from /proc/meminfo. */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MALLOC_CAP_EXEC     (1 << 0)
#define MALLOC_CAP_32BIT    (1 << 1)
#define MALLOC_CAP_8BIT     (1 << 2)
#define MALLOC_CAP_DMA      (1 << 3)
#define MALLOC_CAP_SPIRAM   (1 << 10)
#define MALLOC_CAP_INTERNAL (1 << 11)
#define MALLOC_CAP_DEFAULT  (1 << 12)
#define MALLOC_CAP_CACHE_ALIGNED (1 << 19)

typedef struct {
    size_t total_free_bytes;
    size_t total_allocated_bytes;
    size_t largest_free_block;
    size_t minimum_free_bytes;
    size_t allocated_blocks;
    size_t free_blocks;
    size_t total_blocks;
} multi_heap_info_t;

static inline void *heap_caps_malloc(size_t size, uint32_t caps) { (void)caps; return malloc(size); }
static inline void *heap_caps_calloc(size_t n, size_t size, uint32_t caps) { (void)caps; return calloc(n, size); }
static inline void *heap_caps_realloc(void *p, size_t size, uint32_t caps) { (void)caps; return realloc(p, size); }
static inline void heap_caps_free(void *p) { free(p); }
void *heap_caps_aligned_alloc(size_t alignment, size_t size, uint32_t caps);
#define heap_caps_aligned_free free
#define heap_caps_malloc_prefer(size, n, ...) malloc(size)
#define heap_caps_realloc_prefer(p, size, n, ...) realloc((p), (size))
#define heap_caps_calloc_prefer(n, size, num, ...) calloc((n), (size))

/* MemAvailable / MemTotal of the system, the lowest MemAvailable seen by this process. */
size_t heap_caps_get_free_size(uint32_t caps);
size_t heap_caps_get_total_size(uint32_t caps);
size_t heap_caps_get_minimum_free_size(uint32_t caps);
size_t heap_caps_get_largest_free_block(uint32_t caps);
void heap_caps_get_info(multi_heap_info_t *info, uint32_t caps);
static inline int heap_caps_check_integrity(uint32_t caps, int print_errors) { (void)caps; (void)print_errors; return 1; }
static inline int heap_caps_check_integrity_all(int print_errors) { (void)print_errors; return 1; }

#ifdef __cplusplus
}
#endif
