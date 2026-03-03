/*
 * mp3_decoder.c – minimp3-based decode task and PCM StreamBuffer producer.
 *
 * This file owns the single MINIMP3_IMPLEMENTATION define, keeping the
 * heavy codec code out of main.c and away from all other translation units.
 *
 * Decode flow (Core 1):
 *   1. fread() compressed bytes from the SD card into a heap-allocated
 *      ring window (mp3_in).  One large read per ~40 frames keeps SPI
 *      bus activity – and its RF noise – very low.
 *   2. mp3dec_decode_frame() consumes one MPEG frame and produces raw PCM.
 *   3. resample_to_stereo_44100() converts any standard MPEG sample rate
 *      (32000 / 44100 / 48000 Hz, mono or stereo) to 44100 Hz stereo via
 *      linear interpolation.
 *   4. xStreamBufferSend() pushes the resampled PCM into s_stream_buf.
 *      The A2DP data callback in bt_audio.c drains this buffer from Core 0.
 *   5. When EOF is reached the file is rewound and playback loops.
 *
 * Because there is exactly one producer (this task) and one consumer
 * (the A2DP callback), the FreeRTOS StreamBuffer is used lock-free –
 * no mutex or critical section is needed.
 */

/* ---- Pull in the single-header minimp3 implementation ---- */
#define MINIMP3_IMPLEMENTATION
#define MINIMP3_ONLY_MP3   /* strip Layer 1/2 to save flash */
#include "minimp3.h"

#include "mp3_decoder.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"

static const char *TAG = "MP3_DEC";

/* ============================================================
 * Module-private state
 * ============================================================ */
/* Module-private state
 * s_mp3dec is heap-allocated inside mp3_decode_task to keep it out of BSS
 * so it does not consume DRAM before BT initialises. */
static mp3dec_t            *s_mp3dec_p      = NULL;
static FILE                *s_audio_file    = NULL;  /* currently open file       */
static char                 s_mp3_path[512];         /* path of current file      */
static char                 s_next_path[512];        /* pending immediate switch  */
static volatile bool        s_track_change  = false; /* set by change_track()     */
static mp3_next_track_cb_t  s_next_track_cb = NULL;  /* called on EOF for advance */
static StreamBufferHandle_t s_stream_buf    = NULL;
static volatile bool        s_decode_active = false;

/* ============================================================
 * resample_to_stereo_44100
 *
 * Converts minimp3 output to the 44100 Hz stereo PCM that A2DP requires.
 *
 * Fast path  : if the stream is already 44100 Hz, memcpy (stereo) or
 *              duplicate (mono) with no arithmetic.
 * General path: linear interpolation between adjacent source frames.
 *              This is O(n) and avoids malloc; quality is sufficient for
 *              Bluetooth audio where the codec itself is lossy.
 *
 * src            – interleaved PCM from minimp3 (ch * src_frames samples)
 * src_frames     – samples per channel from mp3dec_frame_info_t
 * src_rate       – info.hz (32000 / 44100 / 48000 …)
 * src_ch         – info.channels (1 = mono, 2 = stereo)
 * dst            – output buffer; must hold dst_max_frames stereo frames
 * dst_max_frames – upper bound on output (prevents buffer overrun)
 *
 * Returns the number of stereo frames written to dst.
 * ============================================================ */
static int resample_to_stereo_44100(const int16_t *src,
                                     int            src_frames,
                                     int            src_rate,
                                     int            src_ch,
                                     int16_t       *dst,
                                     int            dst_max_frames)
{
    if (src_frames <= 0) return 0;

    /* ---- Fast path: stream is already 44100 Hz ---- */
    if (src_rate == A2DP_SAMPLE_RATE) {
        int n = (src_frames < dst_max_frames) ? src_frames : dst_max_frames;
        if (src_ch == 2) {
            memcpy(dst, src, (size_t)n * 2 * sizeof(int16_t));
        } else {
            /* Mono → stereo: duplicate each sample to both channels */
            for (int i = 0; i < n; i++) {
                dst[2*i]   = src[i];
                dst[2*i+1] = src[i];
            }
        }
        return n;
    }

    /* ---- General path: linear interpolation to 44100 Hz ---- */
    double ratio      = (double)A2DP_SAMPLE_RATE / (double)src_rate;
    int    out_frames = (int)((double)src_frames * ratio);
    if (out_frames > dst_max_frames) out_frames = dst_max_frames;

    for (int i = 0; i < out_frames; i++) {
        double  src_pos = (double)i / ratio;
        int     i0      = (int)src_pos;
        int     i1      = (i0 + 1 < src_frames) ? i0 + 1 : src_frames - 1;
        double  frac    = src_pos - (double)i0;

        int16_t l0, r0, l1, r1;
        if (src_ch == 2) {
            l0 = src[2*i0];     r0 = src[2*i0 + 1];
            l1 = src[2*i1];     r1 = src[2*i1 + 1];
        } else {
            /* Mono source: identical L and R */
            l0 = r0 = src[i0];
            l1 = r1 = src[i1];
        }

        dst[2*i]   = (int16_t)((double)l0 + frac * ((double)l1 - (double)l0));
        dst[2*i+1] = (int16_t)((double)r0 + frac * ((double)r1 - (double)r0));
    }
    return out_frames;
}

/* ============================================================
 * mp3_decode_task  – runs on Core 1
 *
 * Keeps the PCM StreamBuffer filled so the A2DP data callback
 * (Core 0) always finds data ready to send.
 * When EOF is reached the track loops from the beginning.
 * ============================================================ */
static void mp3_decode_task(void *arg)
{
    /* Heap-allocate the compressed input buffer to avoid bloating BSS.
     * 16 KB ≈ 40 MPEG frames; one fread() per ~1 s at 128 kbps. */
    uint8_t *mp3_in = (uint8_t *)malloc(MP3_IN_BUF_BYTES);
    if (!mp3_in) {
        ESP_LOGE(TAG, "OOM: mp3_in buffer (%d B)", MP3_IN_BUF_BYTES);
        vTaskDelete(NULL);
        return;
    }

    /* Heap-allocate PCM scratch buffers and the minimp3 decoder state here
     * (rather than BSS) so they come from the D/IRAM heap pool and do not
     * consume the limited BSS DRAM before Bluetooth initialises.
     * pcm_raw – raw output from minimp3 (up to MINIMP3_MAX_SAMPLES_PER_FRAME)
     * pcm_out – after resampling (worst case: 48000→44100 adds ~10% frames) */
    s_mp3dec_p = (mp3dec_t *)malloc(sizeof(mp3dec_t));
    int16_t *pcm_raw = (int16_t *)malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * sizeof(int16_t));
    int16_t *pcm_out = (int16_t *)malloc(MINIMP3_MAX_SAMPLES_PER_FRAME * 2 * sizeof(int16_t));
    if (!s_mp3dec_p || !pcm_raw || !pcm_out) {
        ESP_LOGE(TAG, "OOM: decode buffers");
        free(mp3_in); free(s_mp3dec_p); free(pcm_raw); free(pcm_out);
        vTaskDelete(NULL);
        return;
    }
    mp3dec_init(s_mp3dec_p);

    /* Sliding window into mp3_in:
     *   valid compressed data = mp3_in[mp3_in_ofs .. mp3_in_ofs + mp3_in_len - 1]
     * We compact (memmove) only when the window approaches the buffer end,
     * not on every frame, to amortise the copy cost over ~40 frames. */
    int mp3_in_ofs = 0;
    int mp3_in_len = 0;

    mp3dec_frame_info_t info;
    int  mp3_hz = A2DP_SAMPLE_RATE, mp3_ch = 2;
    bool reported = false;   /* log stream parameters on first real frame */

    ESP_LOGI(TAG, "Decode task started – pre-buffering %d KB", PCM_PREBUF_BYTES / 1024);

    while (1) {

        /* ---- Handle an immediate track-change request ----
         * mp3_decoder_change_track() sets this flag from outside the task.
         * We service it here so the FILE* is only ever touched by this task. */
        if (s_track_change) {
            s_track_change  = false;
            s_decode_active = false;
            if (s_audio_file) { fclose(s_audio_file); s_audio_file = NULL; }
            strncpy(s_mp3_path, s_next_path, sizeof(s_mp3_path) - 1);
            s_audio_file = fopen(s_mp3_path, "rb");
            if (!s_audio_file) {
                ESP_LOGE(TAG, "Track change: cannot open %s", s_mp3_path);
            } else {
                xStreamBufferReset(s_stream_buf);
                mp3dec_init(s_mp3dec_p);
                mp3_in_ofs = 0; mp3_in_len = 0;
                reported   = false;
                ESP_LOGI(TAG, "Now playing: %s", s_mp3_path);
            }
            continue;
        }

        /* Wait for the file to be open (set by mp3_decoder_start_task) */
        if (!s_audio_file) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* ---- Refill compressed window when it drops below 25% ----
         *
         * Compact first (one memmove per ~40 frames instead of per frame),
         * then a single large fread() to top up.  The SPI bus is active
         * only during this block, keeping RF noise low.               */
        if (mp3_in_len < MP3_IN_BUF_BYTES / 4) {
            if (mp3_in_ofs > 0) {
                memmove(mp3_in, mp3_in + mp3_in_ofs, (size_t)mp3_in_len);
                mp3_in_ofs = 0;
            }
            size_t want = (size_t)(MP3_IN_BUF_BYTES - mp3_in_len);
            size_t got  = fread(mp3_in + mp3_in_len, 1, want, s_audio_file);
            if (got == 0) {
                /* ---- End of file ----
                 * If a next-track callback is registered, ask it for the
                 * next path.  On success switch files; on failure (or no
                 * callback) rewind the current track so playback never stops. */
                char next[512] = {0};
                if (s_next_track_cb && s_next_track_cb(next, sizeof(next))) {
                    ESP_LOGI(TAG, "EOF – advancing to %s", next);
                    fclose(s_audio_file);
                    s_audio_file = fopen(next, "rb");
                    if (s_audio_file) {
                        strncpy(s_mp3_path, next, sizeof(s_mp3_path) - 1);
                        mp3dec_init(s_mp3dec_p);
                        mp3_in_ofs = 0; mp3_in_len = 0;
                        reported   = false;
                        continue;
                    }
                    ESP_LOGE(TAG, "Cannot open next track %s – rewinding", next);
                    s_audio_file = fopen(s_mp3_path, "rb"); /* reopen original */
                }
                /* Default: rewind current track */
                ESP_LOGI(TAG, "EOF – rewinding %s", s_mp3_path);
                rewind(s_audio_file);
                mp3dec_init(s_mp3dec_p);
                mp3_in_ofs = 0; mp3_in_len = 0;
                continue;
            }
            mp3_in_len += (int)got;
        }

        /* Need at least 4 bytes to test for a sync header */
        if (mp3_in_len < 4) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        /* ---- Decode one MPEG frame ---- */
        int samples = mp3dec_decode_frame(s_mp3dec_p,
                                          mp3_in + mp3_in_ofs, mp3_in_len,
                                          pcm_raw, &info);

        if (info.frame_bytes > 0) {
            /* Advance the window past the bytes that minimp3 consumed */
            mp3_in_ofs += info.frame_bytes;
            mp3_in_len -= info.frame_bytes;
        } else {
            /* No sync header found at current offset – skip one byte to re-sync */
            mp3_in_ofs++;
            mp3_in_len--;
            continue;
        }

        if (samples <= 0) continue;   /* stuffing / padding frame – no PCM */

        /* Log stream parameters exactly once */
        if (!reported) {
            ESP_LOGI(TAG, "Stream: %d Hz  %d ch  %d kbps",
                     info.hz, info.channels, info.bitrate_kbps);
            if (info.hz != A2DP_SAMPLE_RATE) {
                ESP_LOGI(TAG, "  resampling %d -> %d Hz", info.hz, A2DP_SAMPLE_RATE);
            }
            reported = true;
        }
        mp3_hz = info.hz;
        mp3_ch = info.channels;

        /* ---- Resample to 44100 Hz stereo ---- */
        int out_frames = resample_to_stereo_44100(pcm_raw, samples,
                                                   mp3_hz, mp3_ch,
                                                   pcm_out,
                                                   MINIMP3_MAX_SAMPLES_PER_FRAME);
        if (out_frames <= 0) continue;

        size_t out_bytes = (size_t)(out_frames * 2) * sizeof(int16_t);

        /* Push to the StreamBuffer.  Blocks until space is available;
         * no mutex needed (single-producer / single-consumer). */
        xStreamBufferSend(s_stream_buf, pcm_out, out_bytes, portMAX_DELAY);

        /* ---- Pre-buffer gate ----
         * Keep s_decode_active false until enough PCM is staged so that
         * the A2DP callback's very first call can be satisfied in full. */
        if (!s_decode_active &&
            xStreamBufferBytesAvailable(s_stream_buf) >= PCM_PREBUF_BYTES) {
            s_decode_active = true;
            ESP_LOGI(TAG, "Pre-buffer threshold reached (%d KB) – playback active",
                     PCM_PREBUF_BYTES / 1024);
        }
    }

    /* Unreachable in normal operation */
    free(mp3_in);
    vTaskDelete(NULL);
}

/* ============================================================
 * Public API
 * ============================================================ */

StreamBufferHandle_t mp3_decoder_init(void)
{
    /* xTriggerLevel = 1: xStreamBufferReceive unblocks as soon as any
     * single byte is available (the callback uses timeout = 0 anyway). */
    s_stream_buf = xStreamBufferCreate(STREAM_BUF_BYTES, 1);
    if (!s_stream_buf) {
        ESP_LOGE(TAG, "StreamBuffer alloc failed (%d B)", STREAM_BUF_BYTES);
        return NULL;
    }
    return s_stream_buf;
}

bool mp3_decoder_start_task(const char *mp3_path)
{
    if (!s_stream_buf) {
        ESP_LOGE(TAG, "Call mp3_decoder_init() first");
        return false;
    }

    /* Open the file and store its path for the EOF-rewind logic */
    strncpy(s_mp3_path, mp3_path, sizeof(s_mp3_path) - 1);
    s_mp3_path[sizeof(s_mp3_path) - 1] = '\0';

    s_audio_file = fopen(s_mp3_path, "rb");
    if (!s_audio_file) {
        ESP_LOGE(TAG, "Cannot open %s", s_mp3_path);
        return false;
    }
    ESP_LOGI(TAG, "Opened: %s", s_mp3_path);

    /* Pin to Core 1, away from the BT stack (Core 0).
     * 32 KB stack: minimp3 needs ~16 KB of scratch internally. */
    BaseType_t ok = xTaskCreatePinnedToCore(mp3_decode_task,
                                             "mp3_dec",
                                             32768,
                                             NULL,
                                             5,           /* priority > most BT tasks */
                                             NULL,         /* task handle not needed   */
                                             1);          /* Core 1 */
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create decode task");
        fclose(s_audio_file);
        s_audio_file = NULL;
        return false;
    }
    return true;
}

bool mp3_decoder_is_active(void)
{
    return s_decode_active;
}

void mp3_decoder_set_next_track_cb(mp3_next_track_cb_t cb)
{
    s_next_track_cb = cb;
}

void mp3_decoder_change_track(const char *new_path)
{
    strncpy(s_next_path, new_path, sizeof(s_next_path) - 1);
    s_next_path[sizeof(s_next_path) - 1] = '\0';
    s_track_change = true;
    ESP_LOGI(TAG, "Track change queued: %s", new_path);
}
