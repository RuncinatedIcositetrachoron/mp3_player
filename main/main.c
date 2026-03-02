/*
 * main.c – ESP32 Bluetooth MP3 Player
 *
 * Orchestration only.  All complex logic lives in dedicated modules:
 *
 *   sd_card.c      – SPI bus init, VFS FAT mount, MP3 file discovery
 *   mp3_decoder.c  – minimp3 decode loop, resampler, StreamBuffer producer
 *   bt_audio.c     – GAP discovery, A2DP source, AVRCP, connection state machine
 *
 * High-level startup sequence:
 *   1. Initialise NVS (required by the BT stack).
 *   2. Create the PCM StreamBuffer that connects the decoder to the BT stack.
 *   3. Mount the SD card and find the first .mp3 file.
 *   4. Start the decode task; it pre-buffers PCM before enabling the BT callback.
 *   5. Initialise the Bluetooth controller and Bluedroid stack.
 *   6. Hand off to bt_audio_init() which discovers the speaker and starts A2DP.
 *
 * If no SD card / MP3 file is found, the A2DP data callback falls back to
 * a 440 Hz sine tone so the stream stays alive for testing purposes.
 */

#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"

#include "sd_card.h"
#include "mp3_decoder.h"
#include "bt_audio.h"

static const char *TAG = "MAIN";

/* ============================================================
 * app_main
 * ============================================================ */
void app_main(void)
{
    /* ---- 1. Non-volatile storage (required by BT stack) ---- */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ---- 2. PCM StreamBuffer ----
     * Single-producer (decode task) / single-consumer (A2DP callback).
     * FreeRTOS StreamBuffer is lock-free for this exact pattern. */
    StreamBufferHandle_t stream_buf = mp3_decoder_init();
    if (!stream_buf) {
        ESP_LOGE(TAG, "PCM StreamBuffer allocation failed – halting");
        return;
    }

    /* ---- 3. SD card: mount, build playlist (M3U or alphabetical), start decoder ---- */
    char mp3_path[512] = {0};

    if (sd_card_init() == ESP_OK) {
        int n = sd_card_build_playlist();  /* try M3U first, then alpha fallback */
        if (n > 0) {
            sd_card_list_playlist();       /* log every track so you can verify  */
            sd_card_next_mp3(mp3_path, sizeof(mp3_path));

            /* Register sd_card_next_mp3 as the on-EOF callback so the decoder
             * automatically advances through the playlist when each track ends. */
            mp3_decoder_set_next_track_cb(sd_card_next_mp3);

            if (mp3_decoder_start_task(mp3_path)) {
                ESP_LOGI(TAG, "Decode task started: %s  (%d track(s) in playlist)",
                         mp3_path, n);
            } else {
                ESP_LOGW(TAG, "Decode task failed – using 440 Hz fallback");
            }
        } else {
            ESP_LOGW(TAG, "SD card mounted but no MP3 files found – using 440 Hz fallback");
        }
    } else {
        ESP_LOGW(TAG, "SD card mount failed – using 440 Hz fallback");
    }

    /* ---- 4. Bluetooth controller ---- */
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    /* ---- 5. Bluedroid stack ---- */
    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
#if (CONFIG_EXAMPLE_SSP_ENABLED == false)
    bluedroid_cfg.ssp_en = false;
#endif
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    /* Numeric-comparison SSP – IO capability: display + confirm */
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t   iocap      = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

    /* Variable PIN mode: PIN is negotiated at pairing time */
    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
    esp_bt_pin_code_t pin_code;
    esp_bt_gap_set_pin(pin_type, 0, pin_code);

    /* Log our own BT address for debugging */
    const uint8_t *bda = (const uint8_t *)esp_bt_dev_get_address();
    ESP_LOGI(TAG, "BT address: %02x:%02x:%02x:%02x:%02x:%02x",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);

    /* ---- 6. Start BT audio (discovery → A2DP → AVRCP) ---- */
    bt_audio_init(stream_buf);
}
