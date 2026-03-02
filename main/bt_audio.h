#pragma once

/*
 * bt_audio.h – Bluetooth audio subsystem (GAP, A2DP source, AVRCP).
 *
 * Encapsulates everything related to Classic Bluetooth audio streaming:
 *   • GAP device discovery (scanning for the target speaker by name)
 *   • A2DP source connection, media control, and PCM data callback
 *   • AVRCP controller for remote volume negotiation
 *
 * The A2DP data callback reads decoded PCM from the StreamBuffer that
 * mp3_decoder.c produces.  When the buffer is empty (underrun) it fades the
 * last real sample to silence instead of emitting a hard zero-crossing click.
 * When no MP3 file is loaded at all it falls back to a 440 Hz sine tone so
 * the A2DP stream stays alive.
 *
 * Usage:
 *   1. Initialise and enable the Bluedroid stack (in main.c).
 *   2. Call bt_audio_init() once, passing the StreamBuffer handle from
 *      mp3_decoder_init().
 */

#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

/**
 * Initialise all Bluetooth audio subsystems and start device discovery.
 *
 * Registers GAP, A2DP, and AVRCP callbacks, kicks off inquiry for the
 * peer device named CONFIG_EXAMPLE_PEER_DEVICE_NAME, and arms the
 * heart-beat timer that drives the connection retry logic.
 *
 * @param stream_buf  PCM StreamBuffer handle from mp3_decoder_init().
 *                    May be NULL if only fallback tone playback is needed.
 */
void bt_audio_init(StreamBufferHandle_t stream_buf);
