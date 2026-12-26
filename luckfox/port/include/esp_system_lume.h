/* System information the HMI's info page and the console show (esp_chip_info.h, esp_app_desc.h, ...). */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int model;
    uint32_t features;
    uint16_t revision; /* major * 100 + minor */
    uint8_t cores;
} esp_chip_info_t;

typedef struct {
    uint32_t magic_word;
    uint32_t secure_version;
    char version[32];
    char project_name[32];
    char time[16];
    char date[16];
    char idf_ver[32];
    uint8_t app_elf_sha256[32];
} esp_app_desc_t;

void esp_chip_info(esp_chip_info_t *out);
const esp_app_desc_t *esp_app_get_description(void);
const char *esp_get_idf_version(void);
/** MAC of the LAN port (eth0) from sysfs. */
esp_err_t esp_efuse_mac_get_default(uint8_t mac[6]);
esp_err_t esp_read_mac(uint8_t mac[6], int type);
/** RAM of the system (the Lume has no PSRAM: its DDR3 plays that part). */
size_t esp_psram_get_size(void);
esp_err_t esp_flash_get_size(void *chip, uint32_t *out_size);
static inline void esp_rom_delay_us(uint32_t us) { extern void esp_port_delay_us(uint32_t); esp_port_delay_us(us); }
uint32_t esp_rom_crc32_le(uint32_t crc, const uint8_t *buf, uint32_t len);
void esp_restart(void) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif
