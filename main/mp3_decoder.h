#pragma once

/*
 * mp3_decoder.h – minimp3-based decode task and PCM StreamBuffer.
 *
 * Owns the FreeRTOS task that reads compressed MP3 bytes from the SD card,
 * decodes them with minimp3, resamples to 44100 Hz stereo as required by
 * A2DP, and pushes the resulting PCM into a FreeRTOS StreamBuffer.
 *
 * The StreamBuffer is the only shared state between this module and the
 * A2DP data callback in bt_audio.c.  Because there is exactly one producer
 * (the decode task) and one consumer (the A2DP callback), the StreamBuffer
 * is used lock-free – no mutex is required.
 */

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

/* ============================================================
 * Tunables
 * ============================================================ */

/** FreeRTOS StreamBuffer capacity in bytes.
 *  48 KB ≈ 272 ms of stereo 44100-Hz 16-bit PCM – enough to absorb
 *  SD-card sector-read latency without a mutex. */
#define STREAM_BUF_BYTES    (24 * 1024)

/** Compressed MP3 input buffer size.
 *  16 KB holds ~40 MPEG frames, so the SPI bus is active only ~once per
 *  second, keeping its RF duty cycle very low. */
#define MP3_IN_BUF_BYTES    (16 * 1024)

/** Minimum bytes pre-buffered before the A2DP callback is allowed to read.
 *  Prevents an underrun on the very first A2DP data request. */
#define PCM_PREBUF_BYTES    (16 * 1024)

/** A2DP target sample rate and channel count. */
#define A2DP_SAMPLE_RATE    44100
#define A2DP_CHANNELS       2

/* ============================================================
 * Public API
 * ============================================================ */

/**
 * Allocate the PCM StreamBuffer and initialise the minimp3 decoder context.
 * Must be called before mp3_decoder_start_task().
 *
 * @return Handle to the StreamBuffer on success, NULL on allocation failure.
 */
StreamBufferHandle_t mp3_decoder_init(void);

/**
 * Open @p mp3_path on the SD card and spawn the FreeRTOS decode task
 * pinned to Core 1 (away from the Bluetooth stack on Core 0).
 *
 * mp3_decoder_init() must have succeeded before calling this function.
 *
 * @param mp3_path  Absolute path to the .mp3 file (e.g. "/sdcard/track.mp3").
 * @return true on success, false if the file cannot be opened or the task
 *         cannot be created.
 */
bool mp3_decoder_start_task(const char *mp3_path);

/**
 * Returns true once the pre-buffer threshold (PCM_PREBUF_BYTES) has been
 * reached and the A2DP data callback may begin draining the StreamBuffer.
 */
bool mp3_decoder_is_active(void);

/**
 * Callback type invoked by the decode task when a track reaches EOF.
 *
 * The callback must:
 *   - write the full VFS path of the next track into @p out_path (\0-terminated)
 *   - return true  → the decoder opens that path and continues
 *   - return false → the decoder rewinds the current track (loop)
 *
 * The callback is called from Core 1 (decode task context).
 */
typedef bool (*mp3_next_track_cb_t)(char *out_path, size_t out_size);

/**
 * Register the callback that supplies the next track path on EOF.
 * Pass NULL to revert to loop-the-current-track behaviour.
 *
 * @param cb  Function matching mp3_next_track_cb_t, or NULL.
 */
void mp3_decoder_set_next_track_cb(mp3_next_track_cb_t cb);

/**
 * Signal the decode task to switch to a new file immediately.
 * The task closes the current file, flushes the StreamBuffer, opens
 * @p new_path, and restarts decoding – all inside the task itself so
 * that the FILE* is never touched from two contexts simultaneously.
 *
 * Safe to call from any task or context.
 *
 * @param new_path  Full VFS path to the next MP3 file.
 */
void mp3_decoder_change_track(const char *new_path);
