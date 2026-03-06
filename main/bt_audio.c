/*
 * bt_audio.c – Bluetooth audio layer (GAP, A2DP source, AVRCP controller).
 *
 * Responsibilities:
 *   • bt_audio_init()            – register callbacks, start inquiry
 *   • bt_app_gap_cb()            – GAP events: discovery, auth, PIN/SSP
 *   • bt_app_a2d_cb()            – A2DP events: dispatched to state machine
 *   • bt_app_a2d_data_cb()       – A2DP PCM data: drain StreamBuffer or sine
 *   • bt_app_rc_ct_cb()          – AVRCP events: volume negotiation
 *   • bt_app_av_sm_hdlr()        – top-level connection state machine
 *   • bt_app_av_media_proc()     – media sub-state machine
 *
 * Connection state machine:
 *
 *   IDLE ──stack_up──> DISCOVERING ──found──> DISCOVERED
 *                                   ──timeout──> DISCOVERING (restart)
 *   DISCOVERED ──disc_stop──> CONNECTING ──connected──> CONNECTED
 *   CONNECTING ──timeout(×2)──> UNCONNECTED
 *   UNCONNECTED ──heartbeat──> CONNECTING
 *   CONNECTED ──disconnected──> UNCONNECTED
 *   CONNECTED ──stop media──> DISCONNECTING ──disconnected──> UNCONNECTED
 */

#include "bt_audio.h"

#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/stream_buffer.h"
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_bt_api.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "bt_app_core.h"
#include "mp3_decoder.h"   /* mp3_decoder_is_active() */

static const char *TAG    = "BT_AV";
static const char *TAG_RC = "RC_CT";

/* ---- Target speaker name (set in Kconfig / sdkconfig.defaults) ---- */
static const char remote_device_name[] = CONFIG_EXAMPLE_PEER_DEVICE_NAME;

/* ---- Local BT device name broadcast during inquiry ---- */
#define LOCAL_DEVICE_NAME  "ESP_MP3_PLAYER"

/* ---- AVRCP transaction labels ---- */
#define TL_GET_CAPS          (0)
#define TL_RN_VOLUME_CHANGE  (1)

/* ============================================================
 * Internal event codes (passed through bt_app_work_dispatch)
 * ============================================================ */
enum {
    BT_APP_STACK_UP_EVT   = 0x0000,   /* BT stack is ready */
    BT_APP_HEART_BEAT_EVT = 0xff00,   /* periodic timer tick */
};

/* ============================================================
 * A2DP connection state
 * ============================================================ */
enum {
    APP_AV_STATE_IDLE,
    APP_AV_STATE_DISCOVERING,
    APP_AV_STATE_DISCOVERED,
    APP_AV_STATE_UNCONNECTED,
    APP_AV_STATE_CONNECTING,
    APP_AV_STATE_CONNECTED,
    APP_AV_STATE_DISCONNECTING,
};

/* ============================================================
 * A2DP media state (sub-machine, active when CONNECTED)
 * ============================================================ */
enum {
    APP_AV_MEDIA_STATE_IDLE,
    APP_AV_MEDIA_STATE_STARTING,
    APP_AV_MEDIA_STATE_STARTED,
    APP_AV_MEDIA_STATE_STOPPING,
};

/* ============================================================
 * Module-private state
 * ============================================================ */
static StreamBufferHandle_t         s_stream_buf      = NULL;
static esp_bd_addr_t                s_peer_bda        = {0};
static uint8_t                      s_peer_bdname[ESP_BT_GAP_MAX_BDNAME_LEN + 1];
static int                          s_a2d_state       = APP_AV_STATE_IDLE;
static int                          s_media_state     = APP_AV_MEDIA_STATE_IDLE;
static int                          s_intv_cnt        = 0;
static int                          s_connecting_intv = 0;
static uint32_t                     s_pkt_cnt         = 0;
static esp_avrc_rn_evt_cap_mask_t   s_avrc_peer_rn_cap;
static TimerHandle_t                s_tmr;

/* ---- Headphone button detection ---- */
#define BTN_VOL_STEP          10    /* volume step on 0-127 AVRCP scale        */
#define BTN_QUICKRESUME_MS  1000    /* gap between presses to count as quick   */
static volatile bool        s_paused          = false;
static TickType_t           s_last_press_time  = 0;   /* tick of last button press      */
static int                  s_quick_tap_count  = 0;   /* quick presses in current run   */
static uint8_t              s_avrc_vol         = 40;  /* current absolute volume 0-127  */

/* PLAY_STATUS notification: respond INTERIM when headphone registers, then
 * CHANGED after every toggle.  We deliberately do NOT advertise this via
 * esp_avrc_tg_set_rn_evt_cap (which rejects it in source mode), but we
 * can still respond to inbound REGISTER_NOTIFICATION PDUs directly. */
static volatile bool s_rn_play_registered = false;

/* ============================================================
 * Forward declarations
 * ============================================================ */
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param);
static void bt_av_hdl_avrc_ct_evt(uint16_t event, void *p_param);
static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param);
static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);
static int32_t bt_app_a2d_data_cb(uint8_t *data, int32_t len);
static void bt_app_rc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param);
static void bt_app_rc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param);
static void bt_btn_action_hdlr(uint16_t count, void *param);
static void bt_app_a2d_heart_beat(TimerHandle_t arg);
static void bt_app_av_sm_hdlr(uint16_t event, void *param);
static void bt_app_av_state_unconnected_hdlr(uint16_t event, void *param);
static void bt_app_av_state_connecting_hdlr(uint16_t event, void *param);
static void bt_app_av_state_connected_hdlr(uint16_t event, void *param);
static void bt_app_av_state_disconnecting_hdlr(uint16_t event, void *param);

/* ============================================================
 * Helpers
 * ============================================================ */

/** Format a 6-byte BD address as "xx:xx:xx:xx:xx:xx" into @p str (≥18 B). */
static char *bda2str(esp_bd_addr_t bda, char *str, size_t size)
{
    if (!bda || !str || size < 18) return NULL;
    sprintf(str, "%02x:%02x:%02x:%02x:%02x:%02x",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return str;
}

/** Extract the friendly device name from an EIR data blob. */
static bool get_name_from_eir(uint8_t *eir, uint8_t *bdname, uint8_t *bdname_len)
{
    if (!eir) return false;

    uint8_t *rmt_bdname     = NULL;
    uint8_t  rmt_bdname_len = 0;

    /* Try complete name first, then fall back to shortened name */
    rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_CMPL_LOCAL_NAME,
                                              &rmt_bdname_len);
    if (!rmt_bdname) {
        rmt_bdname = esp_bt_gap_resolve_eir_data(eir, ESP_BT_EIR_TYPE_SHORT_LOCAL_NAME,
                                                  &rmt_bdname_len);
    }
    if (!rmt_bdname) return false;

    if (rmt_bdname_len > ESP_BT_GAP_MAX_BDNAME_LEN)
        rmt_bdname_len = ESP_BT_GAP_MAX_BDNAME_LEN;

    if (bdname) {
        memcpy(bdname, rmt_bdname, rmt_bdname_len);
        bdname[rmt_bdname_len] = '\0';
    }
    if (bdname_len) *bdname_len = rmt_bdname_len;
    return true;
}

/* ============================================================
 * GAP: discovery result filter
 *
 * Examines each discovered device; when the Class-of-Device indicates
 * an audio rendering service and the EIR name matches remote_device_name,
 * cancels inquiry so the state machine can proceed to connect.
 * ============================================================ */
static void filter_inquiry_scan_result(esp_bt_gap_cb_param_t *param)
{
    char     bda_str[18];
    uint32_t cod  = 0;
    int32_t  rssi = -129;
    uint8_t *eir  = NULL;

    ESP_LOGI(TAG, "Scanned: %s", bda2str(param->disc_res.bda, bda_str, 18));

    for (int i = 0; i < param->disc_res.num_prop; i++) {
        esp_bt_gap_dev_prop_t *p = param->disc_res.prop + i;
        switch (p->type) {
        case ESP_BT_GAP_DEV_PROP_COD:
            cod  = *(uint32_t *)(p->val);
            ESP_LOGI(TAG, "  CoD: 0x%"PRIx32, cod);
            break;
        case ESP_BT_GAP_DEV_PROP_RSSI:
            rssi = *(int8_t *)(p->val);
            ESP_LOGI(TAG, "  RSSI: %"PRId32, rssi);
            break;
        case ESP_BT_GAP_DEV_PROP_EIR:
            eir = (uint8_t *)(p->val);
            break;
        default:
            break;
        }
    }

    /* Skip devices that do not advertise an audio rendering service */
    if (!esp_bt_gap_is_valid_cod(cod) ||
        !(esp_bt_gap_get_cod_srvc(cod) & ESP_BT_COD_SRVC_RENDERING)) {
        return;
    }

    if (eir) {
        get_name_from_eir(eir, s_peer_bdname, NULL);
        if (strcmp((char *)s_peer_bdname, remote_device_name) == 0) {
            ESP_LOGI(TAG, "Target found: %s  [%s]", s_peer_bdname, bda_str);
            s_a2d_state = APP_AV_STATE_DISCOVERED;
            memcpy(s_peer_bda, param->disc_res.bda, ESP_BD_ADDR_LEN);
            esp_bt_gap_cancel_discovery();
        }
    }
}

/* ============================================================
 * GAP callback
 * ============================================================ */
static void bt_app_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_DISC_RES_EVT:
        if (s_a2d_state == APP_AV_STATE_DISCOVERING)
            filter_inquiry_scan_result(param);
        break;

    case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
        if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED) {
            if (s_a2d_state == APP_AV_STATE_DISCOVERED) {
                s_a2d_state = APP_AV_STATE_CONNECTING;
                ESP_LOGI(TAG, "Connecting to %s ...", s_peer_bdname);
                esp_a2d_source_connect(s_peer_bda);
            } else {
                /* Device not found during this inquiry round; try again */
                ESP_LOGI(TAG, "Not found – restarting discovery");
                esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);
            }
        } else if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STARTED) {
            ESP_LOGI(TAG, "Discovery started");
        }
        break;

    case ESP_BT_GAP_AUTH_CMPL_EVT:
        if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
            ESP_LOGI(TAG, "Auth OK: %s", param->auth_cmpl.device_name);
        else
            ESP_LOGE(TAG, "Auth failed: %d", param->auth_cmpl.stat);
        break;

    case ESP_BT_GAP_PIN_REQ_EVT:
        /* Respond with a fixed PIN; real products would prompt the user */
        ESP_LOGI(TAG, "PIN request (min16=%d)", param->pin_req.min_16_digit);
        if (param->pin_req.min_16_digit) {
            esp_bt_pin_code_t pin = {0};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 16, pin);
        } else {
            esp_bt_pin_code_t pin = {'1','2','3','4'};
            esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin);
        }
        break;

#if (CONFIG_EXAMPLE_SSP_ENABLED == true)
    case ESP_BT_GAP_CFM_REQ_EVT:
        ESP_LOGI(TAG, "SSP confirm: %06"PRIu32, param->cfm_req.num_val);
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;
    case ESP_BT_GAP_KEY_NOTIF_EVT:
        ESP_LOGI(TAG, "SSP passkey: %06"PRIu32, param->key_notif.passkey);
        break;
    case ESP_BT_GAP_KEY_REQ_EVT:
        ESP_LOGI(TAG, "SSP passkey requested");
        break;
#endif

    case ESP_BT_GAP_MODE_CHG_EVT:
        ESP_LOGI(TAG, "GAP mode: %d", param->mode_chg.mode);
        break;
    case ESP_BT_GAP_GET_DEV_NAME_CMPL_EVT:
        if (param->get_dev_name_cmpl.status == ESP_BT_STATUS_SUCCESS)
            ESP_LOGI(TAG, "Local name: %s", param->get_dev_name_cmpl.name);
        break;
    default:
        ESP_LOGI(TAG, "GAP event: %d", event);
        break;
    }
}

/* ============================================================
 * A2DP data callback – drain PCM StreamBuffer → BT stack (Core 0)
 *
 * Called by the A2DP source at ~44100 Hz rate whenever the BT stack
 * needs the next chunk of audio data.
 *
 * Three possible situations:
 *   1. MP3 is active and buffer has data → copy to @p data and return.
 *   2. MP3 is active but buffer is short (underrun) → fill remainder with
 *      a linear fade from the last real sample to silence.  A smooth ramp
 *      is inaudible; a hard zero-cut causes a click.
 *   3. No MP3 loaded or pre-buffer not yet reached → play a 440 Hz sine
 *      tone so the A2DP stream stays alive.
 * ============================================================ */
static int32_t bt_app_a2d_data_cb(uint8_t *data, int32_t len)
{
    if (!data || len <= 0) return 0;

    if (mp3_decoder_is_active() && s_stream_buf) {
        /* When paused, emit silence without consuming the stream buffer */
        if (s_paused) {
            memset(data, 0, (size_t)len);
            return len;
        }

        /* Align the read length to a stereo frame (4 bytes = 2 × int16_t)
         * to keep left and right channels in phase. */
        size_t aligned_len = (size_t)len & ~(size_t)3;
        size_t got = xStreamBufferReceive(s_stream_buf, data, aligned_len, 0);
        got &= ~(size_t)3;   /* discard any partial stereo frame */

        int32_t provided = (int32_t)got;

        if (provided < len) {
            /* ---- Underrun: linear fade to silence ----
             * Track the last real sample so the ramp starts from there. */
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
                /* Ramp: 1.0 → 0.0 over the gap (~3 ms maximum) */
                float t    = (fill_frames > 1) ? (float)i / (float)(fill_frames - 1) : 1.0f;
                float gain = 1.0f - t;
                fill[2*i]   = (int16_t)((float)s_last_l * gain);
                fill[2*i+1] = (int16_t)((float)s_last_r * gain);
            }

            if (provided == 0) {
                s_last_l = s_last_r = 0;
                ESP_LOGW(TAG, "PCM underrun (buf=%u B)",
                         (unsigned)xStreamBufferBytesAvailable(s_stream_buf));
            }
        }

        s_pkt_cnt++;
        if (s_pkt_cnt % 500 == 0) {
            ESP_LOGI(TAG, "pkts=%"PRIu32"  buf=%u B",
                     s_pkt_cnt,
                     (unsigned)xStreamBufferBytesAvailable(s_stream_buf));
        }
        return len;
    }

    /* ---- Fallback: 440 Hz sine tone ----
     * Keeps the A2DP stream alive when no MP3 is loaded or while the
     * decoder is still pre-buffering. */
    int16_t    *p_buf     = (int16_t *)data;
    int         frames    = len / 4;
    static float phase    = 0.0f;
    const float amplitude = 3000.0f;
    const float delta     = 2.0f * (float)M_PI * 440.0f / 44100.0f;

    for (int i = 0; i < frames; i++) {
        int16_t s       = (int16_t)(amplitude * sinf(phase));
        p_buf[2*i]      = s;
        p_buf[2*i + 1]  = s;
        phase          += delta;
        if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
    }
    return len;
}

/* ============================================================
 * A2DP event callback – dispatches to state machine via work queue
 * ============================================================ */
static void bt_app_a2d_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    bt_app_work_dispatch(bt_app_av_sm_hdlr, event, param,
                         sizeof(esp_a2d_cb_param_t), NULL);
}

/* Heart-beat timer fires every 10 s and pokes the state machine */
static void bt_app_a2d_heart_beat(TimerHandle_t arg)
{
    bt_app_work_dispatch(bt_app_av_sm_hdlr, BT_APP_HEART_BEAT_EVT, NULL, 0, NULL);
}

/* ============================================================
 * A2DP connection/media state machine
 * ============================================================ */
static void bt_app_av_sm_hdlr(uint16_t event, void *param)
{
    ESP_LOGD(TAG, "state=%d  event=0x%x", s_a2d_state, event);
    switch (s_a2d_state) {
    case APP_AV_STATE_DISCOVERING:
    case APP_AV_STATE_DISCOVERED:
        break;   /* handled in GAP callback */
    case APP_AV_STATE_UNCONNECTED:
        bt_app_av_state_unconnected_hdlr(event, param);   break;
    case APP_AV_STATE_CONNECTING:
        bt_app_av_state_connecting_hdlr(event, param);    break;
    case APP_AV_STATE_CONNECTED:
        bt_app_av_state_connected_hdlr(event, param);     break;
    case APP_AV_STATE_DISCONNECTING:
        bt_app_av_state_disconnecting_hdlr(event, param); break;
    default:
        ESP_LOGE(TAG, "Invalid state %d", s_a2d_state);
        break;
    }
}

static void bt_app_av_state_unconnected_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;
    switch (event) {
    case BT_APP_HEART_BEAT_EVT: {
        uint8_t *b = s_peer_bda;
        ESP_LOGI(TAG, "Retry connect to %02x:%02x:%02x:%02x:%02x:%02x",
                 b[0],b[1],b[2],b[3],b[4],b[5]);
        esp_a2d_source_connect(s_peer_bda);
        s_a2d_state      = APP_AV_STATE_CONNECTING;
        s_connecting_intv = 0;
        break;
    }
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        ESP_LOGI(TAG, "Sink delay: %u × 0.1 ms",
                 a2d->a2d_report_delay_value_stat.delay_value);
        break;
    /* Silently ignore audio events while not connected */
    case ESP_A2D_CONNECTION_STATE_EVT:
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        break;
    default:
        ESP_LOGE(TAG, "Unhandled in UNCONNECTED: %d", event);
        break;
    }
}

static void bt_app_av_state_connecting_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            ESP_LOGI(TAG, "A2DP connected");
            s_a2d_state   = APP_AV_STATE_CONNECTED;
            s_media_state = APP_AV_MEDIA_STATE_IDLE;
        } else if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case BT_APP_HEART_BEAT_EVT:
        /* Give up after two heart-beats (~20 s) without a connection */
        if (++s_connecting_intv >= 2) {
            s_a2d_state      = APP_AV_STATE_UNCONNECTED;
            s_connecting_intv = 0;
        }
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        ESP_LOGI(TAG, "Sink delay: %u × 0.1 ms",
                 a2d->a2d_report_delay_value_stat.delay_value);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
        break;
    default:
        ESP_LOGE(TAG, "Unhandled in CONNECTING: %d", event);
        break;
    }
}

/** Media sub-state machine – runs while CONNECTED. */
static void bt_app_av_media_proc(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;
    switch (s_media_state) {
    case APP_AV_MEDIA_STATE_IDLE:
        if (event == BT_APP_HEART_BEAT_EVT) {
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY);
        } else if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT &&
                   a2d->media_ctrl_stat.cmd    == ESP_A2D_MEDIA_CTRL_CHECK_SRC_RDY &&
                   a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
            ESP_LOGI(TAG, "Source ready – starting media");
            esp_a2d_media_ctrl(ESP_A2D_MEDIA_CTRL_START);
            s_media_state = APP_AV_MEDIA_STATE_STARTING;
        }
        break;

    case APP_AV_MEDIA_STATE_STARTING:
        if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
            if (a2d->media_ctrl_stat.cmd    == ESP_A2D_MEDIA_CTRL_START &&
                a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                ESP_LOGI(TAG, "Media started");
                s_intv_cnt    = 0;
                s_media_state = APP_AV_MEDIA_STATE_STARTED;
            } else {
                /* Start was rejected; reset to IDLE and retry on next heart-beat */
                ESP_LOGW(TAG, "Media start rejected – retrying");
                s_media_state = APP_AV_MEDIA_STATE_IDLE;
            }
        }
        break;

    case APP_AV_MEDIA_STATE_STARTED:
        /* Stream is flowing; log progress periodically */
        if (event == BT_APP_HEART_BEAT_EVT)
            ESP_LOGD(TAG, "Streaming – pkts=%"PRIu32, s_pkt_cnt);
        break;

    case APP_AV_MEDIA_STATE_STOPPING:
        if (event == ESP_A2D_MEDIA_CTRL_ACK_EVT) {
            if (a2d->media_ctrl_stat.cmd    == ESP_A2D_MEDIA_CTRL_SUSPEND &&
                a2d->media_ctrl_stat.status == ESP_A2D_MEDIA_CTRL_ACK_SUCCESS) {
                ESP_LOGI(TAG, "Media suspended – disconnecting");
                s_media_state = APP_AV_MEDIA_STATE_IDLE;
                esp_a2d_source_disconnect(s_peer_bda);
                s_a2d_state   = APP_AV_STATE_DISCONNECTING;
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
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            ESP_LOGI(TAG, "A2DP disconnected");
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        if (a2d->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED)
            s_pkt_cnt = 0;   /* reset counter when audio restarts */
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        break;
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
    case BT_APP_HEART_BEAT_EVT:
        bt_app_av_media_proc(event, param);
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        ESP_LOGI(TAG, "Sink delay: %u × 0.1 ms",
                 a2d->a2d_report_delay_value_stat.delay_value);
        break;
    default:
        ESP_LOGE(TAG, "Unhandled in CONNECTED: %d", event);
        break;
    }
}

static void bt_app_av_state_disconnecting_hdlr(uint16_t event, void *param)
{
    esp_a2d_cb_param_t *a2d = (esp_a2d_cb_param_t *)param;
    switch (event) {
    case ESP_A2D_CONNECTION_STATE_EVT:
        if (a2d->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            ESP_LOGI(TAG, "Fully disconnected");
            s_a2d_state = APP_AV_STATE_UNCONNECTED;
        }
        break;
    case ESP_A2D_REPORT_SNK_DELAY_VALUE_EVT:
        ESP_LOGI(TAG, "Sink delay: %u × 0.1 ms",
                 a2d->a2d_report_delay_value_stat.delay_value);
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
    case ESP_A2D_AUDIO_CFG_EVT:
    case ESP_A2D_MEDIA_CTRL_ACK_EVT:
    case BT_APP_HEART_BEAT_EVT:
        break;
    default:
        ESP_LOGE(TAG, "Unhandled in DISCONNECTING: %d", event);
        break;
    }
}

/* ============================================================
 * Button action handler — runs on bt_app_task (safe BT context).
 * count is passed in the 'event' field via bt_app_work_dispatch.
 * count==0 means VOL key was handled inline; just send the RN closure.
 * ============================================================ */
static void bt_btn_action_hdlr(uint16_t count, void *param)
{
    /* Used only by VOL_UP / VOL_DOWN inline handlers to flush the pending
     * PLAY_STATUS CHANGED notification so the headphone can re-register
     * and send further passthrough commands. */
    if (s_rn_play_registered) {
        esp_avrc_rn_param_t rn_param;
        rn_param.playback = s_paused ? ESP_AVRC_PLAYBACK_PAUSED
                                     : ESP_AVRC_PLAYBACK_PLAYING;
        esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_PLAY_STATUS_CHANGE,
                                ESP_AVRC_RN_RSP_CHANGED, &rn_param);
        s_rn_play_registered = false;
    }
}

/* ============================================================
 * AVRCP target callback
 *
 * Receives commands from the headphones (they are AVRCP controller;
 * we are the target).  Button presses arrive here as passthrough
 * commands, which we batch into a BTN_WINDOW_MS count window.
 * ============================================================ */
static void bt_app_rc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_CONNECTION_STATE_EVT:
        ESP_LOGI(TAG_RC, "AVRC TG %s (headphone is AVRCP CT – button presses enabled)",
                 param->conn_stat.connected ? "connected" : "disconnected");
        break;
    case ESP_AVRC_TG_PASSTHROUGH_CMD_EVT: {
        /* key_state: 0 = pressed, 1 = released – count only press edges */
        if (param->psth_cmd.key_state != 0) break;

        uint8_t key = param->psth_cmd.key_code;
        ESP_LOGI(TAG_RC, "TG button key=0x%02x", key);

        /* VOL_UP / VOL_DOWN act immediately – no multi-click needed.
         * These run on the BT callback task so esp_avrc calls are safe. */
        if (key == ESP_AVRC_PT_CMD_VOL_UP) {
            s_avrc_vol = ((int)s_avrc_vol + BTN_VOL_STEP <= 127)
                         ? (uint8_t)(s_avrc_vol + BTN_VOL_STEP) : 127;
            ESP_LOGI(TAG_RC, "VOL_UP key → %d/127", s_avrc_vol);
            esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
            /* Dispatch PLAY_STATUS CHANGED on bt_app_task (safe context). */
            bt_app_work_dispatch(bt_btn_action_hdlr, 0, NULL, 0, NULL);
        } else if (key == ESP_AVRC_PT_CMD_VOL_DOWN) {
            s_avrc_vol = (s_avrc_vol >= BTN_VOL_STEP)
                         ? (uint8_t)(s_avrc_vol - BTN_VOL_STEP) : 0;
            ESP_LOGI(TAG_RC, "VOL_DOWN key → %d/127", s_avrc_vol);
            esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
            bt_app_work_dispatch(bt_btn_action_hdlr, 0, NULL, 0, NULL);
        } else {
            /* All other keys (PLAY, PAUSE, STOP, FORWARD …).
             *
             * Track how many presses arrive within BTN_QUICKRESUME_MS of
             * each other.  The count drives the action:
             *   ×1 – normal pause / resume
             *   ×2 – vol down  (quick pause then resume)
             *   ×3 – vol up + force unpause  (quick pause-resume-pause-resume) */
            TickType_t now     = xTaskGetTickCount();
            TickType_t elapsed = now - s_last_press_time;
            if (elapsed >= pdMS_TO_TICKS(BTN_QUICKRESUME_MS))
                s_quick_tap_count = 0;   /* gap too long – start a new run */
            s_quick_tap_count++;
            s_last_press_time = now;

            /* Toggle pause as normal first. */
            s_paused = !s_paused;

            if (s_quick_tap_count == 2) {
                /* Two quick presses: vol down.  Toggle left us playing. */
                s_avrc_vol = (s_avrc_vol >= BTN_VOL_STEP)
                             ? (uint8_t)(s_avrc_vol - BTN_VOL_STEP) : 0;
                ESP_LOGI(TAG_RC, "Quick ×2 → VOL DOWN %d/127", s_avrc_vol);
                esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
            } else if (s_quick_tap_count >= 3) {
                /* Three quick presses: vol up + force unpause.
                 * Increase amount is doubled to counteract previous vol-down. */
                s_avrc_vol = ((int)s_avrc_vol + BTN_VOL_STEP * 2 <= 127)
                             ? (uint8_t)(s_avrc_vol + BTN_VOL_STEP * 2) : 127;
                s_paused   = false;   /* override the toggle – end up playing */
                s_quick_tap_count = 0;   /* reset so next press is fresh */
                ESP_LOGI(TAG_RC, "Quick ×3 → VOL UP %d/127 + RESUME", s_avrc_vol);
                esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
            } else {
                ESP_LOGI(TAG_RC, "Button → %s", s_paused ? "PAUSED" : "RESUMED");
            }

            if (s_rn_play_registered) {
                esp_avrc_rn_param_t rn_param;
                rn_param.playback = s_paused ? ESP_AVRC_PLAYBACK_PAUSED
                                             : ESP_AVRC_PLAYBACK_PLAYING;
                esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_PLAY_STATUS_CHANGE,
                                        ESP_AVRC_RN_RSP_CHANGED, &rn_param);
                s_rn_play_registered = false;
            }
        }
        break;
    }
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        s_avrc_vol = param->set_abs_vol.volume;
        ESP_LOGI(TAG_RC, "TG: absolute volume set to %d", s_avrc_vol);
        break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT: {
        esp_avrc_rn_param_t rn_param;
        memset(&rn_param, 0, sizeof(rn_param));
        if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
            rn_param.volume = s_avrc_vol;
            esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE,
                                    ESP_AVRC_RN_RSP_INTERIM, &rn_param);
        } else if (param->reg_ntf.event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE) {
            /* The headphone registered for play-status changes.
             * Although we cannot advertise this event via set_rn_evt_cap in
             * source mode, we CAN still send the response PDU directly.
             * Respond INTERIM with the current state so the headphone's
             * pending REGISTER_NOTIFICATION transaction is acknowledged and
             * it becomes free to send further passthrough commands. */
            s_rn_play_registered = true;
            rn_param.playback = s_paused ? ESP_AVRC_PLAYBACK_PAUSED
                                         : ESP_AVRC_PLAYBACK_PLAYING;
            esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_PLAY_STATUS_CHANGE,
                                    ESP_AVRC_RN_RSP_INTERIM, &rn_param);
            ESP_LOGI(TAG_RC, "TG: PLAY_STATUS INTERIM sent (%s)",
                     s_paused ? "PAUSED" : "PLAYING");
        } else {
            /* Unknown notification: respond CHANGED immediately to close the
             * open transaction (INTERIM would keep it pending). */
            esp_avrc_tg_send_rn_rsp((esp_avrc_rn_event_ids_t)param->reg_ntf.event_id,
                                    ESP_AVRC_RN_RSP_CHANGED, &rn_param);
        }
        break;
    }
    default:
        ESP_LOGD(TAG_RC, "TG unhandled event: %d", event);
        break;
    }
}

/* ============================================================
 * AVRCP controller callback
 *
 * Dispatches all AVRCP events through the work queue so they are
 * handled on the bt_app_task thread rather than the BT ISR context.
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
        bt_app_work_dispatch(bt_av_hdl_avrc_ct_evt, event, param,
                             sizeof(esp_avrc_ct_cb_param_t), NULL);
        break;
    default:
        ESP_LOGE(TAG_RC, "Invalid AVRC event: %d", event);
        break;
    }
}

/** Re-register for volume-change notifications after each volume event. */
static void bt_av_volume_changed(void)
{
    if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST,
                                           &s_avrc_peer_rn_cap,
                                           ESP_AVRC_RN_VOLUME_CHANGE)) {
        esp_avrc_ct_send_register_notification_cmd(TL_RN_VOLUME_CHANGE,
                                                   ESP_AVRC_RN_VOLUME_CHANGE, 0);
    }
}

static void bt_av_notify_evt_handler(uint8_t event_id, esp_avrc_rn_param_t *event_parameter)
{
    switch (event_id) {
    case ESP_AVRC_RN_VOLUME_CHANGE: {
        uint8_t reported = event_parameter->volume;
        ESP_LOGI(TAG_RC, "RN_VOLUME_CHANGE: headphone vol %d → %d",
                 s_avrc_vol, reported);
        /* Use the volume-change notification as a button-press signal:
         * if the headphone's reported volume moved away from ours, treat
         * it as a volume-button press and echo the change so the headphone
         * and our state stay in sync. */
        if (reported != s_avrc_vol) {
            s_avrc_vol = reported;
            /* Confirm the new volume back to the headphone */
            esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
        }
        bt_av_volume_changed();
        break;
    }
    default:
        break;
    }
}

static void bt_av_hdl_avrc_ct_evt(uint16_t event, void *p_param)
{
    esp_avrc_ct_cb_param_t *rc = (esp_avrc_ct_cb_param_t *)p_param;
    switch (event) {
    case ESP_AVRC_CT_CONNECTION_STATE_EVT: {
        uint8_t *b = rc->conn_stat.remote_bda;
        ESP_LOGI(TAG_RC, "AVRC %s [%02x:%02x:%02x:%02x:%02x:%02x]",
                 rc->conn_stat.connected ? "connected" : "disconnected",
                 b[0],b[1],b[2],b[3],b[4],b[5]);
        if (rc->conn_stat.connected) {
            esp_avrc_ct_send_get_rn_capabilities_cmd(TL_GET_CAPS);
            /* Push our initial volume to the headphone immediately. */
            esp_avrc_ct_send_set_absolute_volume_cmd(TL_RN_VOLUME_CHANGE, s_avrc_vol);
            ESP_LOGI(TAG_RC, "AVRC connected – set initial volume %d/127", s_avrc_vol);
        } else
            s_avrc_peer_rn_cap.bits = 0;
        break;
    }
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
        ESP_LOGI(TAG_RC, "Passthrough key=0x%x state=%d",
                 rc->psth_rsp.key_code, rc->psth_rsp.key_state);
        break;
    case ESP_AVRC_CT_METADATA_RSP_EVT:
        ESP_LOGI(TAG_RC, "Metadata attr=0x%x: %s",
                 rc->meta_rsp.attr_id, rc->meta_rsp.attr_text);
        free(rc->meta_rsp.attr_text);
        break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        bt_av_notify_evt_handler(rc->change_ntf.event_id,
                                 &rc->change_ntf.event_parameter);
        break;
    case ESP_AVRC_CT_REMOTE_FEATURES_EVT:
        ESP_LOGI(TAG_RC, "Remote features: 0x%"PRIx32, rc->rmt_feats.feat_mask);
        break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        ESP_LOGI(TAG_RC, "RN caps count=%d bits=0x%x",
                 rc->get_rn_caps_rsp.cap_count, rc->get_rn_caps_rsp.evt_set.bits);
        s_avrc_peer_rn_cap.bits = rc->get_rn_caps_rsp.evt_set.bits;
        bt_av_volume_changed();
        break;
    case ESP_AVRC_CT_SET_ABSOLUTE_VOLUME_RSP_EVT:
        ESP_LOGI(TAG_RC, "Set volume rsp: %d", rc->set_volume_rsp.volume);
        break;
    default:
        ESP_LOGE(TAG_RC, "Unhandled AVRC: %d", event);
        break;
    }
}

/* ============================================================
 * Stack-up handler – called exactly once when Bluedroid is ready
 * ============================================================ */
static void bt_av_hdl_stack_evt(uint16_t event, void *p_param)
{
    if (event != BT_APP_STACK_UP_EVT) {
        ESP_LOGE(TAG, "Unexpected stack event: %d", event);
        return;
    }

    esp_bt_gap_set_device_name(LOCAL_DEVICE_NAME);
    esp_bt_gap_register_callback(bt_app_gap_cb);

    /* Initialise AVRCP controller (we send volume commands to headphones) */
    esp_avrc_ct_init();
    esp_avrc_ct_register_callback(bt_app_rc_ct_cb);

    /* Initialise AVRCP target (we receive button press commands from headphones) */
    esp_avrc_tg_init();
    esp_avrc_tg_register_callback(bt_app_rc_tg_cb);
    esp_avrc_rn_evt_cap_mask_t evt_set = {0};
    esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET,
                                       &evt_set, ESP_AVRC_RN_VOLUME_CHANGE);
    /* Only VOLUME_CHANGE is permitted for an A2DP source TG. */
    ESP_ERROR_CHECK(esp_avrc_tg_set_rn_evt_cap(&evt_set));

    /* Register the passthrough commands we accept.
     * Without this the BT stack silently rejects incoming commands
     * and never calls bt_app_rc_tg_cb with PASSTHROUGH_CMD_EVT. */
    esp_avrc_psth_bit_mask_t psth_set;
    memset(&psth_set, 0, sizeof(psth_set));
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_PLAY);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_PAUSE);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_STOP);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_VOL_UP);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_VOL_DOWN);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_FORWARD);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_BACKWARD);
    esp_avrc_psth_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &psth_set, ESP_AVRC_PT_CMD_MUTE);
    ESP_ERROR_CHECK(esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &psth_set));

    /* Initialise A2DP source */
    esp_a2d_source_init();
    esp_a2d_register_callback(&bt_app_a2d_cb);
    esp_a2d_source_register_data_callback(bt_app_a2d_data_cb);

    /* Non-connectable/discoverable during initial inquiry to avoid
     * unsolicited incoming connections from other devices */
    esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    esp_bt_gap_get_device_name();

    ESP_LOGI(TAG, "Discovering \"%s\" ...", remote_device_name);
    s_a2d_state = APP_AV_STATE_DISCOVERING;
    esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, 10, 0);

    /* Heart-beat timer: fires every 10 s to drive retry / media-start logic */
    int tmr_id = 0;
    s_tmr = xTimerCreate("connTmr", pdMS_TO_TICKS(10000),
                         pdTRUE, (void *)&tmr_id, bt_app_a2d_heart_beat);
    xTimerStart(s_tmr, portMAX_DELAY);
}

/* ============================================================
 * Public API
 * ============================================================ */
void bt_audio_init(StreamBufferHandle_t stream_buf)
{
    s_stream_buf = stream_buf;   /* store for use in data callback */
    bt_app_task_start_up();
    bt_app_work_dispatch(bt_av_hdl_stack_evt, BT_APP_STACK_UP_EVT, NULL, 0, NULL);
}
