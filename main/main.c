/*
 * MP3 Player ESP32 Project
 * Reads .mp3 files from SD card, decodes them on-chip via minimp3,
 * and streams decoded PCM over Bluetooth A2DP source.
 * Based on Espressif a2dp_source and sdspi examples.
 */

/*
 * Enable the minimp3 implementation (single-header library).
 * MINIMP3_ONLY_MP3  – strips Layer 1/2 support to save flash.
 * No explicit MINIMP3_NO_SIMD needed: Xtensa LX6 does not define
 * any of the SSE/NEON macros that minimp3 looks for.
 */
#define MINIMP3_IMPLEMENTATION
#define MINIMP3_ONLY_MP3
#include "minimp3.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <strings.h>
#include <inttypes.h>
#include <dirent.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/stream_buffer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_log.h"

#include "esp_bt.h"
#include "bt_app_core.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"

#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"

/* ============================================================
 * Configuration
 * ============================================================ */
#define TAG              "MP3_PLAYER"
#define BT_AV_TAG        "BT_AV"
#define BT_RC_CT_TAG     "RC_CT"

#define LOCAL_DEVICE_NAME   "ESP_MP3_PLAYER"
#define MOUNT_POINT         "/sdcard"

/* MP3 decoder / stream-buffer tunables.
 * STREAM_BUF_BYTES: FreeRTOS StreamBuffer shared between decode task and
 *   A2DP callback.  48 KB ≈ 272 ms of stereo 44100-Hz audio – enough
 *   headroom to hide SD-card sector-read latency spikes without a mutex.
 * MP3_IN_BUF_BYTES: working buffer for compressed MP3 bytes fed into
 *   minimp3.  4 KB fits ≥ two worst-case frames (max ~1440 B each).
 */
#define STREAM_BUF_BYTES    (48 * 1024)
/* Larger input buffer = fewer, longer SPI bursts = lower RF duty cycle.
 * 16 KB holds ~40 frames, so the SPI bus is only active ~once per second. */
#define MP3_IN_BUF_BYTES    (16 * 1024)
/* Don't start playback until this many bytes are pre-buffered, so the
 * A2DP callback always finds data on its first call. */
#define PCM_PREBUF_BYTES    (16 * 1024)
#define A2DP_SAMPLE_RATE    44100
#define A2DP_CHANNELS       2

/* SD SPI pin defaults (overridden by sdkconfig) */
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

/* AVRCP transaction labels */
#define APP_RC_CT_TL_GET_CAPS            (0)
#define APP_RC_CT_TL_RN_VOLUME_CHANGE    (1)

/* ============================================================
 * A2DP / BT state enums
 * ============================================================ */
enum {
    BT_APP_STACK_UP_EVT   = 0x0000,
    BT_APP_HEART_BEAT_EVT = 0xff00,
};

enum {
    APP_AV_STATE_IDLE,
    APP_AV_STATE_DISCOVERING,
    APP_AV_STATE_DISCOVERED,
    APP_AV_STATE_UNCONNECTED,
    APP_AV_STATE_CONNECTING,
    APP_AV_STATE_CONNECTED,
    APP_AV_STATE_DISCONNECTING,
};

enum {
    APP_AV_MEDIA_STATE_IDLE,
    APP_AV_MEDIA_STATE_STARTING,
    APP_AV_MEDIA_STATE_STARTED,
    APP_AV_MEDIA_STATE_STOPPING,
};

/* ============================================================
 * Forward declarations
 * ============================================================ */
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param);
static void bt_av_hdl_avrc_ct_evt(uint16_t event, void *p_param);
static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param);
static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);
static int32_t bt_app_a2d_data_cb(uint8_t *data, int32_t len);
static void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param);
static void bt_app_a2d_heart_beat(TimerHandle_t arg);
static void bt_app_av_sm_hdlr(uint16_t event, void *param);
static void bt_app_av_state_unconnected_hdlr(uint16_t event, void *param);
static void bt_app_av_state_connecting_hdlr(uint16_t event, void *param);
static void bt_app_av_state_connected_hdlr(uint16_t event, void *param);
static void bt_app_av_state_disconnecting_hdlr(uint16_t event, void *param);

/* ============================================================
 * Static variables
 * ============================================================ */
static esp_bd_addr_t s_peer_bda = {0};
static uint8_t s_peer_bdname[ESP_BT_GAP_MAX_BDNAME_LEN + 1];
static int s_a2d_state = APP_AV_STATE_IDLE;
static int s_media_state = APP_AV_MEDIA_STATE_IDLE;
static int s_intv_cnt = 0;
static int s_connecting_intv = 0;
static uint32_t s_pkt_cnt = 0;
static esp_avrc_rn_evt_cap_mask_t s_avrc_peer_rn_cap;
static TimerHandle_t s_tmr;

/* Target device name to connect to (set in Kconfig / sdkconfig.defaults) */
static const char remote_device_name[] = CONFIG_EXAMPLE_PEER_DEVICE_NAME;

/* ============================================================
 * MP3 decoder state
 * ============================================================ */
static mp3dec_t          s_mp3dec;          /* minimp3 decoder context    */
static FILE             *s_audio_file = NULL;
static char              s_mp3_path[512];   /* path of the file being decoded */

/* ============================================================
 * PCM stream buffer  (stereo, 16-bit, 44100 Hz)
 * Single-producer (mp3_decode_task) / single-consumer (bt_app_a2d_data_cb).
 * FreeRTOS StreamBuffer is lock-free for this pattern – no mutex needed.
 * ============================================================ */
static StreamBufferHandle_t s_stream_buf = NULL;

static TaskHandle_t      s_decode_task = NULL;
static volatile bool     s_decode_active = false;

/* ============================================================
 * Utility
 * ============================================================ */
static char *bda2str(esp_bd_addr_t bda, char *str, size_t size)
{
    if (bda == NULL || str == NULL || size < 18) {
        return NULL;
    }
    sprintf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return str;
}

static bool get_name_from_eir(uint8_t *eir, uint8_t *bdname, uint8_t *bdname_len)
{
    uint8_t *rmt_bdname = NULL;
    uint8_t rmt_bdname_len = 0;
    if (!eir) {
        return false;
    }
    rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME, &rmt_bdname_len);
    if (!rmt_bdname) {
        rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME, &rmt_bdname_len);
    }
    if (rmt_bdname) {
        if (rmt_bdname_len > ESP_BT_GAP_MAX_BDNAME_LEN) {
            rmt_bdname_len = ESP_BT_GAP_MAX_BDNAME_LEN;
        }
        if (bdname) {
            memcpy(bdname, rmt_bdname, rmt_bdname_len);
            bdname[rmt_bdname_len] = '\0';
        }
        if (bdname_len) {
            *bdname_len = rmt_bdname_len;
        }
        return true;
    }
    return false;
}

/* ============================================================
 * SD card helpers
 * ============================================================ */
static sdmmc_card_t *s_card = NULL;

static esp_err_t sd_card_init(void)
{
    esp_err_t ret;

    ESP_LOGI(TAG, "Initializing SD card over SPI");

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    spi_bus_config_t bus_cfg = {
        .mosi_io_num = PIN_NUM_MOSI,
        .miso_io_num = PIN_NUM_MISO,
        .sclk_io_num = PIN_NUM_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };

    ret = spi_bus_initialize(host.slot, &bus_cfg, SDSPI_DEFAULT_DMA);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init SPI bus: %s", esp_err_to_name(ret));
        return ret;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = PIN_NUM_CS;
    slot_config.host_id = host.slot;

    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    ret = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot_config, &mount_config, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount filesystem: %s", esp_err_to_name(ret));
        return ret;
    }

    sdmmc_card_print_info(stdout, s_card);
    ESP_LOGI(TAG, "SD card mounted at %s", MOUNT_POINT);
    return ESP_OK;
}



/* ============================================================
 * MP3 file discovery
 * ============================================================ */
/**
 * Scan MOUNT_POINT for the first *.mp3 file (case-insensitive).
 * Returns true and fills s_mp3_path if found.
 */
static bool find_mp3_file(void)
{
    DIR *dir = opendir(MOUNT_POINT);
    if (!dir) {
        ESP_LOGE(TAG, "Cannot open directory %s", MOUNT_POINT);
        return false;
    }

    struct dirent *entry;
    bool found = false;
    while ((entry = readdir(dir)) != NULL) {
        const char *name = entry->d_name;
        size_t nlen = strlen(name);
        if (nlen > 4 && strcasecmp(name + nlen - 4, ".mp3") == 0) {
            snprintf(s_mp3_path, sizeof(s_mp3_path), "%s/%s", MOUNT_POINT, name);
            ESP_LOGI(TAG, "Found MP3 file: %s", s_mp3_path);
            found = true;
            break;
        }
    }
    closedir(dir);
    if (!found) {
        ESP_LOGW(TAG, "No .mp3 files found on %s", MOUNT_POINT);
    }
    return found;
}

/** Open (or reopen) the MP3 file and reset the decoder. */
static bool mp3_file_open(void)
{
    if (s_audio_file) {
        fclose(s_audio_file);
        s_audio_file = NULL;
    }
    s_audio_file = fopen(s_mp3_path, "rb");
    if (!s_audio_file) {
        ESP_LOGE(TAG, "Cannot open %s", s_mp3_path);
        return false;
    }
    mp3dec_init(&s_mp3dec);
    ESP_LOGI(TAG, "Opened for decoding: %s", s_mp3_path);
    return true;
}

/* ============================================================
 * Sample-rate resampler  (linear interpolation)
 *
 * Converts the minimp3 output – which may be mono or stereo at any
 * standard MPEG sample rate (32000 / 44100 / 48000 Hz and their
 * MPEG-2.5 halves) – to the 44100 Hz stereo that A2DP requires.
 *
 * src        : decoded PCM from minimp3 (interleaved if stereo)
 * src_frames : samples per channel returned by mp3dec_decode_frame
 * src_rate   : info.hz from minimp3
 * src_ch     : info.channels from minimp3 (1 or 2)
 * dst        : output buffer (must fit dst_max_frames stereo frames)
 * dst_max_frames: upper bound on output frames
 *
 * Returns number of output stereo frames written.
 * ============================================================ */
static int resample_to_stereo_44100(const int16_t *src,
                                     int            src_frames,
                                     int            src_rate,
                                     int            src_ch,
                                     int16_t       *dst,
                                     int            dst_max_frames)
{
    if (src_frames <= 0) return 0;

    /* Fast-path: already 44100 Hz */
    if (src_rate == A2DP_SAMPLE_RATE) {
        int n = (src_frames < dst_max_frames) ? src_frames : dst_max_frames;
        if (src_ch == 2) {
            memcpy(dst, src, (size_t)n * 2 * sizeof(int16_t));
        } else {
            for (int i = 0; i < n; i++) {
                dst[2*i]   = src[i];
                dst[2*i+1] = src[i];
            }
        }
        return n;
    }

    /* General path: linear interpolation */
    double ratio     = (double)A2DP_SAMPLE_RATE / (double)src_rate;
    int    out_frames = (int)((double)src_frames * ratio);
    if (out_frames > dst_max_frames) out_frames = dst_max_frames;

    for (int i = 0; i < out_frames; i++) {
        double src_pos = (double)i / ratio;
        int    i0      = (int)src_pos;
        int    i1      = i0 + 1;
        if (i1 >= src_frames) i1 = src_frames - 1;
        double frac    = src_pos - (double)i0;

        int16_t l0, r0, l1, r1;
        if (src_ch == 2) {
            l0 = src[2*i0];     r0 = src[2*i0 + 1];
            l1 = src[2*i1];     r1 = src[2*i1 + 1];
        } else {
            l0 = r0 = src[i0];
            l1 = r1 = src[i1];
        }

        dst[2*i]   = (int16_t)((double)l0 + frac * ((double)l1 - (double)l0));
        dst[2*i+1] = (int16_t)((double)r0 + frac * ((double)r1 - (double)r0));
    }
    return out_frames;
}

/* ============================================================
 * MP3 decode task
 *
 * Runs on Core 1 (away from the BT stack on Core 0).
 * Keeps the PCM ring buffer fed from the decoded MP3 stream.
 * When the file ends it loops back to the beginning.
 * Falls back to the sine-tone path if no file was opened.
 * ============================================================ */
static void mp3_decode_task(void *arg)
{
    /* Heap-allocate the compressed-data input buffer so a large size
     * doesn't bloat BSS.  16 KB means we only hit the SPI bus roughly
     * once per second, keeping the RF duty cycle very low. */
    uint8_t *mp3_in = (uint8_t *)malloc(MP3_IN_BUF_BYTES);
    if (!mp3_in) {
        ESP_LOGE(TAG, "OOM allocating mp3_in buffer");
        vTaskDelete(NULL);
        return;
    }

    /* Decoded PCM before/after resampling – modest size, stack is fine */
    static int16_t pcm_raw[MINIMP3_MAX_SAMPLES_PER_FRAME];
    static int16_t pcm_out[MINIMP3_MAX_SAMPLES_PER_FRAME * 2];

    /* Offset-based input window: valid compressed data is
     *   mp3_in[mp3_in_ofs .. mp3_in_ofs + mp3_in_len - 1]
     * Compaction (memmove) only occurs when the window nears the end of
     * the buffer, not on every decoded frame. */
    int mp3_in_ofs = 0;
    int mp3_in_len = 0;

    mp3dec_frame_info_t info;
    int mp3_hz = A2DP_SAMPLE_RATE, mp3_ch = 2;
    static bool reported = false;

    ESP_LOGI(TAG, "MP3 decode task started – pre-buffering %d KB before playback",
             PCM_PREBUF_BYTES / 1024);

    while (1) {
        if (!s_audio_file) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* --- Refill the compressed input window when it drops below 25% ---
         *
         * Compact first (one memmove per ~40 decoded frames instead of one
         * per frame), then do a single large fread to top up the buffer.
         * The SPI bus is active only during this block. */
        if (mp3_in_len < MP3_IN_BUF_BYTES / 4) {
            if (mp3_in_ofs > 0) {
                memmove(mp3_in, mp3_in + mp3_in_ofs, (size_t)mp3_in_len);
                mp3_in_ofs = 0;
            }
            size_t want = (size_t)(MP3_IN_BUF_BYTES - mp3_in_len);
            size_t got  = fread(mp3_in + mp3_in_len, 1, want, s_audio_file);
            if (got == 0) {
                ESP_LOGI(TAG, "MP3 EOF, rewinding %s", s_mp3_path);
                rewind(s_audio_file);
                mp3dec_init(&s_mp3dec);
                mp3_in_ofs = 0;
                mp3_in_len = 0;
                continue;
            }
            mp3_in_len += (int)got;
        }

        if (mp3_in_len < 4) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        /* --- Decode one MP3 frame --- */
        int samples = mp3dec_decode_frame(&s_mp3dec,
                                          mp3_in + mp3_in_ofs, mp3_in_len,
                                          pcm_raw, &info);

        if (info.frame_bytes > 0) {
            mp3_in_ofs += info.frame_bytes;
            mp3_in_len -= info.frame_bytes;
        } else {
            /* No frame header found – skip one byte to re-sync */
            mp3_in_ofs++;
            mp3_in_len--;
            continue;
        }

        if (samples <= 0) continue;

        if (!reported) {
            ESP_LOGI(TAG, "MP3 stream: %d Hz, %d ch, %d kbps",
                     info.hz, info.channels, info.bitrate_kbps);
            if (info.hz != A2DP_SAMPLE_RATE) {
                ESP_LOGI(TAG, "  -> resampling %d Hz -> %d Hz",
                         info.hz, A2DP_SAMPLE_RATE);
            }
            reported = true;
        }
        mp3_hz = info.hz;
        mp3_ch = info.channels;

        /* --- Resample to 44100 Hz stereo --- */
        int out_frames = resample_to_stereo_44100(pcm_raw, samples,
                                                   mp3_hz, mp3_ch,
                                                   pcm_out,
                                                   MINIMP3_MAX_SAMPLES_PER_FRAME);
        if (out_frames <= 0) continue;

        uint32_t out_bytes = (uint32_t)(out_frames * 2 * (int)sizeof(int16_t));

        /* Push to stream buffer – blocks until all bytes fit (no mutex needed). */
        xStreamBufferSend(s_stream_buf, pcm_out, out_bytes, portMAX_DELAY);

        /* --- Pre-buffer gate ---
         * Keep the A2DP callback dormant until we have enough data that the
         * very first callback call will be satisfied without an underrun. */
        if (!s_decode_active &&
            xStreamBufferBytesAvailable(s_stream_buf) >= PCM_PREBUF_BYTES) {
            s_decode_active = true;
            ESP_LOGI(TAG, "Pre-buffer ready (%d KB), activating playback",
                     PCM_PREBUF_BYTES / 1024);
        }
    }
    free(mp3_in);
    vTaskDelete(NULL);
}

/* ============================================================
 * A2DP data callback
 *
 * Reads from the PCM ring buffer that mp3_decode_task fills.
 * If the ring buffer has not been populated yet (decode task not
 * running or buffer underrun), falls back to a 440 Hz sine tone so
 * the A2DP stream stays alive without audible glitches.
 * ============================================================ */
static int32_t bt_app_a2d_data_cb(uint8_t *data, int32_t len)
{
    if (data == NULL || len <= 0) {
        return 0;
    }

    int32_t provided = 0;

    if (s_decode_active && s_stream_buf) {
        /* Non-blocking receive: grab however many bytes are ready right now.
         * Align the read to a stereo frame (4 bytes) to keep L/R in phase. */
        size_t aligned_len = (size_t)len & ~(size_t)3;
        size_t got = xStreamBufferReceive(s_stream_buf, data, aligned_len, 0);
        got &= ~(size_t)3; /* ensure we only use whole stereo frames */
        provided = (int32_t)got;

        if (provided < len) {
            /* Underrun: fill the remainder with a linear fade from the last
             * real sample to silence.  A smooth ramp is inaudible; a hard
             * cut to zero causes a click that accumulates into white noise. */
            static int16_t s_last_l = 0, s_last_r = 0;

            if (provided >= 4) {
                const int16_t *pcm = (const int16_t *)data;
                int last = (int)(provided / 4) - 1;
                s_last_l = pcm[last * 2];
                s_last_r = pcm[last * 2 + 1];
            }

            int16_t *fill        = (int16_t *)(data + provided);
            int      fill_frames = (int)((len - (size_t)provided) / 4);
            for (int i = 0; i < fill_frames; i++) {
                /* Ramp: 1.0 → 0.0 over the gap duration (~3 ms max) */
                float t        = (fill_frames > 1)
                                 ? (float)i / (float)(fill_frames - 1)
                                 : 1.0f;
                float gain     = 1.0f - t;
                fill[2 * i]     = (int16_t)((float)s_last_l * gain);
                fill[2 * i + 1] = (int16_t)((float)s_last_r * gain);
            }

            if (provided == 0) {
                s_last_l = s_last_r = 0;
                ESP_LOGW(BT_AV_TAG, "PCM underrun (buf=%u B)",
                         (unsigned)xStreamBufferBytesAvailable(s_stream_buf));
            }
        }

        s_pkt_cnt++;
        if (s_pkt_cnt % 500 == 0) {
            ESP_LOGI(BT_AV_TAG, "A2DP pkts=%"PRIu32" stream_buf=%u B",
                     s_pkt_cnt,
                     (unsigned)xStreamBufferBytesAvailable(s_stream_buf));
        }
        return len;
    }

    /* Fallback: 440 Hz sine tone (used when no MP3 file is available) */
    int16_t *p_buf = (int16_t *)data;
    int frames = len / 4;
    static float phase = 0.0f;
    const float amplitude  = 3000.0f;
    const float freq       = 440.0f;
    const float delta      = 2.0f * (float)M_PI * freq / 44100.0f;

    for (int i = 0; i < frames; i++) {
        int16_t s = (int16_t)(amplitude * sinf(phase));
        p_buf[2 * i]     = s;
        p_buf[2 * i + 1] = s;
        phase += delta;
        if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
    }
    return len;
}

/* ============================================================
 * GAP callback – discovers target device by name
 * ============================================================ */
static void filter_inquiry_scan_result(esp_bt_gap_cb_param_t *param)
{
    char bda_str[18];
    uint32_t cod = 0;
    int32_t rssi = -129;
    uint8_t *eir = NULL;
    esp_bt_gap_dev_prop_t *p;

    ESP_LOGI(BT_AV_TAG, "Scanned device: %s", bda2str(param->disc_res.bda, bda_str, 18));
    for (int i = 0; i < param->disc_res.num_prop; i++) {
        p = param->disc_res.prop + i;
        switch (p->type) {
        case ESP_BT_GAP_DEV_PROP_COD:
            cod = *(uint32_t *)(p->val);
            ESP_LOGI(BT_AV_TAG, "--Class of Device: 0x%"PRIx32, cod);
            break;
        case ESP_BT_GAP_DEV_PROP_RSSI:
            rssi = *(int8_t *)(p->val);
            ESP_LOGI(BT_AV_TAG, "--RSSI: %"PRId32, rssi);
            break;
        case ESP_BT_GAP_DEV_PROP_EIR:
            eir = (uint8_t *)(p->val);
            break;
        default:
            break;
        }
    }

    if (!esp_bt_gap_is_valid_cod(cod) ||
            !(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING)) {
        return;
    }

    if (eir) {
        get_name_from_eir(eir, s_peer_bdname, NULL);
        if (strcmp((char *)s_peer_bdname, remote_device_name) == 0) {
            ESP_LOGI(BT_AV_TAG, "Found target device: %s  addr: %s", s_peer_bdname, bda_str);
            s_a2d_state = APP_AV_STATE_DISCOVERED;
            memcpy(s_peer_bda, param->disc_res.bda, ESP_BD_ADDR_LEN);
            esp_bt_gap_cancel_discovery();
        }
    }
}

static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        if (s_a2d_state == APP_AV_STATE_DISCOVERING) {
            filter_inquiry_scan_result(param);
        }
        break;
    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            if (s_a2d_state == APP_AV_STATE_DISCOVERED) {
                s_a2d_state = APP_AV_STATE_CONNECTING;
                ESP_LOGI(BT_AV_TAG, "Discovery stopped. Connecting to: %s", s_peer_bdname);
                esp_a2d_source_connect(s_peer_bda);
            } else {
                ESP_LOGI(BT_AV_TAG, "Device not found, restarting discovery...");
                esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
            }
        } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            ESP_LOGI(BT_AV_TAG, "Discovery started.");
        }
        break;
    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(BT_AV_TAG, "Authentication success: %s", param->auth_cmpl.device_name);
        } else {
            ESP_LOGE(BT_AV_TAG, "Authentication failed, status: %d", param->auth_cmpl.stat);
        }
        break;
    case ESP_BT_GAP_PIN_REQ_EVT:
        ESP_LOGI(BT_AV_TAG, "PIN request, min_16_digit: %d", param->pin_req.min_16_digit);
        if (param->pin_req.min_16_digit) {
            esp_bt_pin_code_t pin_code = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin_code);
        } else {
            esp_bt_pin_code_t pin_code = {'1','2','3','4'};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
        }
        break;
#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(BT_AV_TAG, "SSP confirm: %06"PRIu32, param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(BT_AV_TAG, "SSP passkey: %06"PRIu32, param->key_notif.passkey);
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        ESP_LOGI(BT_AV_TAG, "SSP passkey requested");
        break;
#endif
    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(BT_AV_TAG, "GAP mode change: %d", param->mode_chg.mode);
        break;
    case ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT:
        if (param->get_dev_name_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(BT_AV_TAG, "Local device name: %s", param->get_dev_name_cmpl.name);
        }
        break;
    default:
        ESP_LOGI(BT_AV_TAG, "GAP event: %d", event);
        break;
    }
}

/* ============================================================
 * A2DP callback – dispatches to state machine
 * ============================================================ */
static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    bt_app_work_dispatch(bt_app_av_sm_hdlr, event, param, sizeof(esp_a2d_cb_param_t), NULL);
}

/* ============================================================
 * Heart-beat timer
 * ============================================================ */
static void bt_app_a2d_heart_beat(TimerHandle_t arg)
{
    bt_app_work_dispatch(bt_app_av_sm_hdlr, BT_APP_HEART_BEAT_EVT, NULL, 0, NULL);
}

/* ============================================================
 * A2DP state machine
 * ============================================================ */
static void bt_app_av_sm_hdlr(uint16_t event, void *param)
{
    ESP_LOGD(BT_AV_TAG, "state %d event 0x%x", s_a2d_state, event);
    switch (s_a2d_state) {
    case APP_AV_STATE_DISCOVERING:
    case APP_AV_STATE_DISCOVERED:
        break;
    case APP_AV_STATE_UNCONNECTED:
        bt_app_av_state_unconnected_hdlr(event, param);
        break;
    case APP_AV_STATE_CONNECTING:
        bt_app_av_state_connecting_hdlr(event, param);
        break;
    case APP_AV_STATE_CONNECTED:
        bt_app_av_state_connected_hdlr(event, param);
        break;
    case APP_AV_STATE_DISCONNECTING:
        bt_app_av_state_disconnecting_hdlr(event, param);
        break;
    default:
        ESP_LOGE(BT_AV_TAG, "invalid state %d", s_a2d_state);
        break;
    }
}

static void bt_app_av_state_unconnected_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = NULL;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        break;
    case BT_APP_HEART_BEAT_EVT: {
        uint8_t *bda = s_peer_bda;
        ESP_LOGI(BT_AV_TAG, "Connecting to %02x:%02x:%02x:%02x:%02x:%02x",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
        esp_a2d_source_connect(s_peer_bda);
        s_a2d_state = APP_AV_STATE_CONNECTING;
        s_connecting_intv = 0;
        break;
    }
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        ESP_LOGI(BT_AV_TAG, "Sink delay: %u * 0.1 ms", a2d->a2d_report_delay_value_stat.delay_value);
        break;
    default:
        ESP_LOGE(BT_AV_TAG, "Unhandled event in UNCONNECTED: %d", event);
        break;
    }
}

static void bt_app_av_state_connecting_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = NULL;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            ESP_LOGI(BT_AV_TAG, "A2DP connected");
            s_a2d_state = APP_AV_STATE_CONNECTED;
            s_media_state = APP_AV_MEDIA_STATE_IDLE;
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case BT_APP_HEART_BEAT_EVT:
        if (++s_connecting_intv >= 2) {
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
            s_connecting_intv = 0;
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        ESP_LOGI(BT_AV_TAG, "Sink delay: %u * 0.1 ms", a2d->a2d_report_delay_value_stat.delay_value);
        break;
    default:
        ESP_LOGE(BT_AV_TAG, "Unhandled event in CONNECTING: %d", event);
        break;
    }
}

static void bt_app_av_media_proc(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = NULL;
    switch (s_media_state) {
    case APP_AV_MEDIA_STATE_IDLE:
        if (event == BT_APP_HEART_BEAT_EVT) {
            ESP_LOGI(BT_AV_TAG, "Checking source ready...");
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        } else if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
            a2d = (esp_a2d_cb_param_t *)param;
            if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
                    a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                ESP_LOGI(BT_AV_TAG, "Source ready, starting media...");
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
                s_media_state = APP_AV_MEDIA_STATE_STARTING;
            }
        }
        break;
    case APP_AV_MEDIA_STATE_STARTING:
        if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
            a2d = (esp_a2d_cb_param_t *)param;
            if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_START &&
                    a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                ESP_LOGI(BT_AV_TAG, "Media started");
                s_intv_cnt = 0;
                s_media_state = APP_AV_MEDIA_STATE_STARTED;
            } else {
                ESP_LOGI(BT_AV_TAG, "Media start failed, retrying...");
                s_media_state = APP_AV_MEDIA_STATE_IDLE;
            }
        }
        break;
    case APP_AV_MEDIA_STATE_STARTED:
        /* Keep playing indefinitely – no timeout */
        if (event == BT_APP_HEART_BEAT_EVT) {
            ESP_LOGD(BT_AV_TAG, "Streaming... pkt=%"PRIu32, s_pkt_cnt);
        }
        break;
    case APP_AV_MEDIA_STATE_STOPPING:
        if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
            a2d = (esp_a2d_cb_param_t *)param;
            if (a2d->media_ctrl_stat.cmd == ESP_A2D_MEDIA_CTRL_SUSPEND &&
                    a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                ESP_LOGI(BT_AV_TAG, "Media suspended, disconnecting...");
                s_media_state = APP_AV_MEDIA_STATE_IDLE;
                esp_a2d_source_disconnect(s_peer_bda);
                s_a2d_state = APP_AV_STATE_DISCONNECTING;
            } else {
                esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_SUSPEND);
            }
        }
        break;
    default:
        break;
    }
}

static void bt_app_av_state_connected_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = NULL;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            ESP_LOGI(BT_AV_TAG, "A2DP disconnected");
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        if (a2d->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
            s_pkt_cnt = 0;
        }
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        break;
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
    case BT_APP_HEART_BEAT_EVT:
        bt_app_av_media_proc(event, param);
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        ESP_LOGI(BT_AV_TAG, "Sink delay: %u * 0.1 ms", a2d->a2d_report_delay_value_stat.delay_value);
        break;
    default:
        ESP_LOGE(BT_AV_TAG, "Unhandled event in CONNECTED: %d", event);
        break;
    }
}

static void bt_app_av_state_disconnecting_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = NULL;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            ESP_LOGI(BT_AV_TAG, "A2DP fully disconnected");
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        a2d = (esp_a2d_cb_param_t *)param;
        ESP_LOGI(BT_AV_TAG, "Sink delay: %u * 0.1 ms", a2d->a2d_report_delay_value_stat.delay_value);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
    case BT_APP_HEART_BEAT_EVT:
        break;
    default:
        ESP_LOGE(BT_AV_TAG, "Unhandled event in DISCONNECTING: %d", event);
        break;
    }
}

/* ============================================================
 * AVRCP controller callback
 * ============================================================ */
static void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
    case ESP_AVRC_CT_METADATA_RSP_EVT:
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        bt_app_work_dispatch(bt_av_hdl_avrc_ct_evt, event, param, sizeof(esp_avrc_ct_cb_param_t), NULL);
        break;
    default:
        ESP_LOGE(BT_RC_CT_TAG, "Invalid AVRC event: %d", event);
        break;
    }
}

static void bt_av_volume_changed(void)
{
    if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &s_avrc_peer_rn_cap,
                                           ESP_AVRC_RN_VOLUME_CHANGE)) {
        esp_avrc_ct_send_register_notification_cmd(APP_RC_CT_TL_RN_VOLUME_CHANGE,
                                                   ESP_AVRC_RN_VOLUME_CHANGE, 0);
    }
}

static void bt_av_notify_evt_handler(uint8_t event_id, esp_avrc_rn_param_t *event_parameter)
{
    switch (event_id) {
    case ESP_AVRC_RN_VOLUME_CHANGE:
        ESP_LOGI(BT_RC_CT_TAG, "Volume changed: %d", event_parameter->volume);
        esp_avrc_ct_send_set_absolute_volume_cmd(APP_RC_CT_TL_RN_VOLUME_CHANGE,
                                                 event_parameter->volume + 5);
        bt_av_volume_changed();
        break;
    default:
        break;
    }
}

static void bt_av_hdl_avrc_ct_evt(uint16_t event, void *p_param)
{
    ESP_LOGD(BT_RC_CT_TAG, "avrc_ct event %d", event);
    esp_avrc_ct_cb_param_t *rc = (esp_avrc_ct_cb_param_t *)p_param;
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT: {
        uint8_t *bda = rc->conn_stat.remote_bda;
        ESP_LOGI(BT_RC_CT_TAG, "AVRC %s [%02x:%02x:%02x:%02x:%02x:%02x]",
                 rc->conn_stat.connected ? "connected" : "disconnected",
                 bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
        if (rc->conn_stat.connected) {
            esp_avrc_ct_send_get_rn_capabilities_cmd(APP_RC_CT_TL_GET_CAPS);
        } else {
            s_avrc_peer_rn_cap.bits = 0;
        }
        break;
    }
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "Passthrough rsp key=0x%x state=%d",
                 rc->psth_rsp.key_code, rc->psth_rsp.key_state);
        break;
    case ESP_AVRC_CT_METADATA_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "Metadata attr=0x%x: %s",
                 rc->meta_rsp.attr_id, rc->meta_rsp.attr_text);
        free(rc->meta_rsp.attr_text);
        break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        bt_av_notify_evt_handler(rc->change_ntf.event_id, &rc->change_ntf.event_parameter);
        break;
    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "Remote features 0x%"PRIx32, rc->rmt_feats.feat_mask);
        break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "RN caps count=%d bits=0x%x",
                 rc->get_rn_caps_rsp.cap_count, rc->get_rn_caps_rsp.evt_set.bits);
        s_avrc_peer_rn_cap.bits = rc->get_rn_caps_rsp.evt_set.bits;
        bt_av_volume_changed();
        break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        ESP_LOGI(BT_RC_CT_TAG, "Set volume rsp: %d", rc->set_volume_rsp.volume);
        break;
    default:
        ESP_LOGE(BT_RC_CT_TAG, "Unhandled AVRC event: %d", event);
        break;
    }
}

/* ============================================================
 * Stack-up handler – called once BT stack is ready
 * ============================================================ */
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param)
{
    switch (event) {
    case BT_APP_STACK_UP_EVT: {
        esp_bt_gap_set_device_name(LOCAL_DEVICE_NAME);
        esp_bt_gap_register_callback(bt_app_gap_cb);

        esp_avrc_ct_init();
        esp_avrc_ct_register_callback(bt_app_rc_ct_cb);

        esp_avrc_rn_evt_cap_mask_t evt_set = {0};
        esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &evt_set, ESP_AVRC_RN_VOLUME_CHANGE);
        ESP_ERROR_CHECK(esp_avrc_tg_set_rn_evt_cap(&evt_set));

        esp_a2d_source_init();
        esp_a2d_register_callback(&bt_app_a2d_cb);
        esp_a2d_source_register_data_callback(bt_app_a2d_data_cb);

        /* Non-connectable/discoverable during discovery to avoid unsolicited connections */
        esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
        esp_bt_gap_get_device_name();

        ESP_LOGI(BT_AV_TAG, "Starting device discovery for \"%s\"...", remote_device_name);
        s_a2d_state = APP_AV_STATE_DISCOVERING;
        esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);

        /* Heart-beat timer every 10 s */
        int tmr_id = 0;
        s_tmr = xTimerCreate("connTmr", pdMS_TO_TICKS(10000),
                             pdTRUE, (void *)&tmr_id, bt_app_a2d_heart_beat);
        xTimerStart(s_tmr, portMAX_DELAY);
        break;
    }
    default:
        ESP_LOGE(BT_AV_TAG, "Unhandled stack event: %d", event);
        break;
    }
}

/* ============================================================
 * app_main
 * ============================================================ */
void app_main(void)
{
    char bda_str[18] = {0};

    /* ---- NVS ---- */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ---- Create PCM stream buffer (lock-free single-producer/consumer) ---- */
    /* xTriggerLevelBytes=1: xStreamBufferReceive unblocks as soon as any
     * byte is available (we use timeout=0 in the callback anyway). */
    s_stream_buf = xStreamBufferCreate(STREAM_BUF_BYTES, 1);
    if (!s_stream_buf) {
        ESP_LOGE(TAG, "Failed to create PCM stream buffer (%d bytes)", STREAM_BUF_BYTES);
    }

    /* ---- SD card + MP3 file ---- */
    if (sd_card_init() == ESP_OK) {
        if (find_mp3_file() && mp3_file_open()) {
            /* Spawn the decode task on Core 1, away from BT (Core 0) */
            xTaskCreatePinnedToCore(mp3_decode_task, "mp3_dec",
                                    32768,   /* 32 KB stack – minimp3 scratch is ~16 KB */
                                    NULL,
                                    5,       /* higher than BT tasks */
                                    &s_decode_task,
                                    1);      /* Core 1 */
            ESP_LOGI(TAG, "MP3 decode task created");
        } else {
            ESP_LOGW(TAG, "No MP3 file found – will fall back to 440 Hz sine tone");
        }
    } else {
        ESP_LOGW(TAG, "SD card not available – will use 440 Hz sine tone fallback");
    }

    /* ---- Bluetooth ---- */
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_BLE));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT));

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
#if (CONFIG_EXAMPLE_SSP_ENABLED == false)
    bluedroid_cfg.ssp_en = false;
#endif
    ESP_ERROR_CHECK(esp_bluedroid_init_with_cfg(&bluedroid_cfg));
    ESP_ERROR_CHECK(esp_bluedroid_enable());

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    esp_bt_sp_param_t param_type = ESP_BT_SP_IOCAP_MODE;
    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(param_type, &iocap, sizeof(uint8_t));
#endif

    esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
    esp_bt_pin_code_t pin_code;
    esp_bt_gap_set_pin(pin_type, 0, pin_code);

    ESP_LOGI(BT_AV_TAG, "Local BT address: [%s]",
             bda2str((uint8_t *)esp_bt_dev_get_address(), bda_str, sizeof(bda_str)));

    bt_app_task_start_up();
    bt_app_work_dispatch(bt_av_hdl_stack_evt, BT_APP_STACK_UP_EVT, NULL, 0, NULL);
}