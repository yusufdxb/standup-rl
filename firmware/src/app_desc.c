// Strong esp_app_desc overriding the Arduino libraries' weak one, so each OTA
// slot reports this firmware's version (esp_ota_get_partition_description).
// Bootloader-checked fields come from the libraries' sdkconfig.
#include "esp_app_desc.h"
#include "sdkconfig.h"

#ifndef FW_VERSION
#define FW_VERSION "0.0.0-unknown"
#endif
#ifndef IDF_VER
#define IDF_VER "unknown"
#endif

__attribute__((section(".rodata_desc"), used)) const esp_app_desc_t esp_app_desc = {
    .magic_word = ESP_APP_DESC_MAGIC_WORD,
    .secure_version = 0,
    .version = FW_VERSION,
    .project_name = "standup-c3-r3d",
    .time = __TIME__,
    .date = __DATE__,
    .idf_ver = IDF_VER,
    .app_elf_sha256 = {0},
    .min_efuse_blk_rev_full = CONFIG_ESP_EFUSE_BLOCK_REV_MIN_FULL,
    .max_efuse_blk_rev_full = CONFIG_ESP_EFUSE_BLOCK_REV_MAX_FULL,
    .mmu_page_size = 16,  // log2(64 KB) on ESP32-C3; checked by static assert below
};
_Static_assert(CONFIG_MMU_PAGE_SIZE == 65536, "mmu_page_size assumes 64 KB pages");
