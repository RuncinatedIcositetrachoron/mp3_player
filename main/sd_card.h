#pragma once

/*
 * sd_card.h – SD card initialisation and playlist management.
 *
 * Wraps the ESP-IDF SDSPI + VFS FAT driver and owns a playlist that can be
 * populated in two ways (tried in order):
 *
 *   1. M3U file  – the first *.m3u file found in the root is parsed; tracks
 *                  play in the order listed.  Lines starting with '#' are
 *                  treated as comments / EXTINF metadata and are skipped.
 *                  Entry paths may be bare filenames ("track01.mp3") or full
 *                  VFS paths ("/sdcard/track01.mp3"); both are handled.
 *
 *   2. Fallback  – if no M3U is present, every *.mp3 file in the root is
 *                  collected and sorted alphabetically.
 *
 * After sd_card_build_playlist() the caller may call sd_card_next_mp3()
 * repeatedly to walk forward through the list (it wraps at the end).
 */

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>

/** Maximum number of tracks held in the playlist. */
#define SD_PLAYLIST_MAX  200  /* 200 × 128 B = 25 KB BSS – fine on ESP32 */
#define SD_PATH_MAX      128  /* /sdcard/ + up to 119-char filename      */

/**
 * Initialise the SPI bus and mount the FAT filesystem on the SD card.
 *
 * @return ESP_OK on success.
 */
esp_err_t sd_card_init(void);

/**
 * Build the in-memory playlist.
 *
 * Searches the SD card root for a *.m3u file.  If one is found its entries
 * define the playlist order; otherwise all *.mp3 files are collected and
 * sorted alphabetically.
 *
 * @return Number of tracks in the playlist (0 = nothing playable found).
 */
int sd_card_build_playlist(void);

/**
 * Copy the path of the next track (round-robin) into @p out_path.
 *
 * @param out_path  Buffer receiving the full VFS path.
 * @param out_size  Size of @p out_path in bytes.
 * @return true if a path was written, false if the playlist is empty.
 */
bool sd_card_next_mp3(char *out_path, size_t out_size);

/**
 * Log every playlist entry via ESP_LOGI for diagnostic purposes.
 */
void sd_card_list_playlist(void);
