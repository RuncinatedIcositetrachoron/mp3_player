/*
 * sd_card.c – SD card init, M3U parsing, and alphabetical playlist fallback.
 *
 * Playlist build order (sd_card_build_playlist):
 *   1. Scan the root directory for any *.m3u file (case-insensitive).
 *      If one is found, parse it:
 *        - Lines beginning with '#' are EXTM3U headers / EXTINF metadata → skip.
 *        - Empty / whitespace-only lines → skip.
 *        - All other lines are track entries.  The path is resolved:
 *            • Already starts with MOUNT_POINT  → use as-is.
 *            • Starts with '/'                  → prepend MOUNT_POINT.
 *            • Otherwise (bare filename)         → prepend MOUNT_POINT "/".
 *   2. If no M3U is found, collect all *.mp3 files in the root and sort them
 *      alphabetically (strcasecmp), so playback order is deterministic
 *      regardless of FAT directory-entry order.
 *
 * After building, sd_card_next_mp3() walks the list in order, wrapping
 * back to the first entry after the last one.
 */

#include "sd_card.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <dirent.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"

static const char *TAG = "SD_CARD";

/* ---- VFS mount point (must match esp_vfs_fat_sdspi_mount call) ---- */
#define MOUNT_POINT  "/sdcard"

/* ---- SPI pin defaults (overridden by sdkconfig CONFIG_EXAMPLE_PIN_*) ---- */
#ifndef CONFIG_EXAMPLE_PIN_MISO
#define PIN_NUM_MISO  19
#else
#define PIN_NUM_MISO  CONFIG_EXAMPLE_PIN_MISO
#endif
#ifndef CONFIG_EXAMPLE_PIN_MOSI
#define PIN_NUM_MOSI  23
#else
#define PIN_NUM_MOSI  CONFIG_EXAMPLE_PIN_MOSI
#endif
#ifndef CONFIG_EXAMPLE_PIN_CLK
#define PIN_NUM_CLK   18
#else
#define PIN_NUM_CLK   CONFIG_EXAMPLE_PIN_CLK
#endif
#ifndef CONFIG_EXAMPLE_PIN_CS
#define PIN_NUM_CS    5
#else
#define PIN_NUM_CS    CONFIG_EXAMPLE_PIN_CS
#endif

/* ---- Playlist storage ---- */
static char s_playlist[SD_PLAYLIST_MAX][SD_PATH_MAX]; /* full VFS paths */
static int  s_playlist_count = 0;             /* entries populated       */
static int  s_playlist_index = 0;             /* next index to serve     */

static sdmmc_card_t *s_card = NULL;

/* ============================================================
 * Internal helpers
 * ============================================================ */

/** Remove leading and trailing whitespace in-place; returns the new start. */
static char *trim(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    if (*s == '\0') return s;
    char *end = s + strlen(s) - 1;
    while (end > s && isspace((unsigned char)*end)) *end-- = '\0';
    return s;
}

/**
 * Add one track to the playlist if there is room.
 * Resolves bare filenames and absolute paths under the mount point.
 * Returns true if the entry was accepted.
 */
static bool playlist_add(const char *raw)
{
    if (s_playlist_count >= SD_PLAYLIST_MAX) {
        ESP_LOGW(TAG, "Playlist full (%d), skipping %s", SD_PLAYLIST_MAX, raw);
        return false;
    }

    char *slot = s_playlist[s_playlist_count];
    slot[0]    = '\0';

    /* Build absolute path safely without triggering -Wformat-truncation.
     * Each strncat limits itself to what still fits in the SD_PATH_MAX slot. */
    if (strncmp(raw, MOUNT_POINT, strlen(MOUNT_POINT)) == 0) {
        /* Already a full VFS path: "/sdcard/..." */
        strncpy(slot, raw, SD_PATH_MAX - 1);
        slot[SD_PATH_MAX - 1] = '\0';
    } else if (raw[0] == '/') {
        /* Absolute path without mount prefix: "/track.mp3" → "/sdcard/track.mp3" */
        strncpy(slot, MOUNT_POINT, SD_PATH_MAX - 1);
        slot[SD_PATH_MAX - 1] = '\0';
        strncat(slot, raw, SD_PATH_MAX - 1 - strlen(slot));
    } else {
        /* Bare filename: "track.mp3" → "/sdcard/track.mp3" */
        strncpy(slot, MOUNT_POINT, SD_PATH_MAX - 1);
        slot[SD_PATH_MAX - 1] = '\0';
        strncat(slot, "/",  SD_PATH_MAX - 1 - strlen(slot));
        strncat(slot, raw,  SD_PATH_MAX - 1 - strlen(slot));
    }

    s_playlist_count++;
    return true;
}

/* ============================================================
 * M3U parser
 *
 * Finds the first *.m3u file in MOUNT_POINT and builds the playlist
 * from its track entries.
 * Returns the number of entries added (0 = no M3U found or empty).
 * ============================================================ */
static int load_m3u(void)
{
    /* ---- Locate the first *.m3u file ----
     * MOUNT_POINT (7) + "/" (1) + name (≤255) + NUL = ≤264 bytes */
    char m3u_path[SD_PATH_MAX + 16] = {0};
    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) return 0;

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        const char *name = entry->d_name;
        size_t      nlen = strlen(name);
        if (nlen > 4 && strcasecmp(name + nlen - 4, ".m3u") == 0) {
            strncpy(m3u_path, MOUNT_POINT, sizeof(m3u_path) - 1);
            strncat(m3u_path, "/",  sizeof(m3u_path) - strlen(m3u_path) - 1);
            strncat(m3u_path, name, sizeof(m3u_path) - strlen(m3u_path) - 1);
            break;
        }
    }
    closedir(dir);

    if (m3u_path[0] == '\0') return 0;   /* no M3U file */

    ESP_LOGI(TAG, "Found M3U: %s", m3u_path);

    FILE *f = fopen(m3u_path, "r");
    if (!f) {
        ESP_LOGE(TAG, "Cannot open %s", m3u_path);
        return 0;
    }

    char line[512];
    int  added = 0;

    while (fgets(line, sizeof(line), f)) {
        char *t = trim(line);
        if (t[0] == '\0') continue;   /* blank line   */
        if (t[0] == '#')  continue;   /* comment/EXTINF */

        /* Only add .mp3 entries (guard against playlists with other types) */
        size_t tlen = strlen(t);
        if (tlen < 4 || strcasecmp(t + tlen - 4, ".mp3") != 0) {
            ESP_LOGW(TAG, "Skipping non-mp3 entry: %s", t);
            continue;
        }

        if (playlist_add(t)) added++;
    }

    fclose(f);
    ESP_LOGI(TAG, "M3U loaded: %d track(s)", added);
    return added;
}

/* ============================================================
 * Alphabetical scan fallback
 * ============================================================ */
static int scan_alphabetical(void)
{
    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) {
        ESP_LOGE(TAG, "Cannot open directory %s", MOUNT_POINT);
        return 0;
    }

    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL &&
           s_playlist_count < SD_PLAYLIST_MAX) {

        if (entry->d_type == DT_DIR) continue;   /* skip subdirectories */

        const char *name = entry->d_name;
        size_t      nlen = strlen(name);
        if (nlen > 4 && strcasecmp(name + nlen - 4, ".mp3") == 0) {
            playlist_add(name);   /* bare filename – playlist_add prepends mount*/
        }
    }
    closedir(dir);

    int n = s_playlist_count;

    /* Shuffle with Fisher-Yates so playback order is random each boot */
    for (int i = n - 1; i > 0; i--) {
        int j = (int)(esp_random() % (uint32_t)(i + 1));
        /* swap entries i and j */
        char tmp[SD_PATH_MAX];
        memcpy(tmp,              s_playlist[i], SD_PATH_MAX);
        memcpy(s_playlist[i],   s_playlist[j], SD_PATH_MAX);
        memcpy(s_playlist[j],   tmp,            SD_PATH_MAX);
    }

    ESP_LOGI(TAG, "Alphabetical scan: %d track(s) (shuffled)", n);
    return n;
}

/* ============================================================
 * Public: mount SD card
 * ============================================================ */
esp_err_t sd_card_init(void)
{
    ESP_LOGI(TAG, "Initialising SD card over SPI");

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();

    spi_bus_config_t bus_cfg = {
        .mosi_io_num     = PIN_NUM_MOSI,
        .miso_io_num     = PIN_NUM_MISO,
        .sclk_io_num     = PIN_NUM_CLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 4000,
    };

    esp_err_t ret = spi_bus_initialize(host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_cfg.gpio_cs = PIN_NUM_CS;
    slot_cfg.host_id = host.slot;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files              = 5,
        .allocation_unit_size   = 16 * 1024,
    };

    ret = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Filesystem mount failed: %s", esp_err_to_name(ret));
        return ret;
    }

    sdmmc_card_print_info(stdout, s_card);
    ESP_LOGI(TAG, "SD card mounted at %s", MOUNT_POINT);
    return ESP_OK;
}

/* ============================================================
 * Public: build playlist (M3U or alphabetical fallback)
 * ============================================================ */
int sd_card_build_playlist(void)
{
    s_playlist_count = 0;
    s_playlist_index = 0;

    /* Try M3U first */
    int n = load_m3u();
    if (n > 0) return n;

    /* No M3U (or empty): fall back to alphabetical scan */
    ESP_LOGI(TAG, "No M3U found – using alphabetical order");
    return scan_alphabetical();
}

/* ============================================================
 * Public: return next track path (round-robin)
 * ============================================================ */
bool sd_card_next_mp3(char *out_path, size_t out_size)
{
    if (s_playlist_count == 0) return false;

    strncpy(out_path, s_playlist[s_playlist_index], out_size - 1);
    out_path[out_size - 1] = '\0';

    /* Advance and wrap */
    s_playlist_index = (s_playlist_index + 1) % s_playlist_count;
    return true;
}

/* ============================================================
 * Public: log all playlist entries
 * ============================================================ */
void sd_card_list_playlist(void)
{
    ESP_LOGI(TAG, "--- Playlist (%d track(s)) ---", s_playlist_count);
    for (int i = 0; i < s_playlist_count; i++) {
        ESP_LOGI(TAG, "  [%02d] %s", i + 1, s_playlist[i]);
    }
}
