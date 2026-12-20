#include "wifi.h"

#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

static const char *TAG = "wifi";

#define RETRY_DELAY_MS 3000

static wifi_status_t s_st;
static TimerHandle_t s_retry_timer;

static void retry_cb(TimerHandle_t t)
{
    (void)t;
    esp_wifi_connect();
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "connecting to \"%s\"", s_st.ssid);
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        const wifi_event_sta_connected_t *ev = data;
        ESP_LOGI(TAG, "associated with AP %02x:%02x:%02x:%02x:%02x:%02x, channel %d",
                 ev->bssid[0], ev->bssid[1], ev->bssid[2], ev->bssid[3], ev->bssid[4], ev->bssid[5],
                 ev->channel);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *ev = data;
        if (ev->reason == WIFI_REASON_ROAMING) {
            /* The roaming app is moving us to a better AP and reconnects by
             * itself. Keep the IP and "connected" so the ROS session rides
             * through the brief gap instead of being torn down. */
            s_st.roams++;
            ESP_LOGI(TAG, "roaming to a better AP (RSSI was %d dBm)", ev->rssi);
            return;
        }
        s_st.connected = false;
        s_st.ip[0] = '\0';
        s_st.disconnects++;
        s_st.last_reason = ev->reason;
        ESP_LOGW(TAG, "disconnected (reason %d), retrying in %d s", ev->reason, RETRY_DELAY_MS / 1000);
        xTimerStart(s_retry_timer, 0);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *ev = data;
        snprintf(s_st.ip, sizeof(s_st.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_st.connected = true;
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            s_st.rssi = ap.rssi;
        }
        ESP_LOGI(TAG, "connected: IP %s, RSSI %d dBm", s_st.ip, s_st.rssi);
    }
}

esp_err_t wifi_init(void)
{
    static bool started;
    if (started) {
        return ESP_OK;
    }
    started = true;
    strlcpy(s_st.ssid, CONFIG_ESP_WIFI_SSID, sizeof(s_st.ssid));
    s_st.configured = s_st.ssid[0] != '\0';
    s_st.started = true;
    if (!s_st.configured) {
        ESP_LOGW(TAG, "no SSID configured (see sdkconfig.local.example), Wi-Fi off");
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    esp_netif_create_default_wifi_sta();

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "wifi init");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL), TAG, "wifi evt");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL), TAG, "ip evt");

    s_retry_timer = xTimerCreate("wifi_retry", pdMS_TO_TICKS(RETRY_DELAY_MS), pdFALSE, NULL, retry_cb);
    ESP_RETURN_ON_FALSE(s_retry_timer, ESP_ERR_NO_MEM, TAG, "timer");

    wifi_config_t cfg = { 0 };
    strlcpy((char *)cfg.sta.ssid, CONFIG_ESP_WIFI_SSID, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, CONFIG_ESP_WIFI_PASSWORD, sizeof(cfg.sta.password));
    /* The network has more than one AP (mesh): scan every channel and join
     * the strongest instead of the first one found. */
    cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    cfg.sta.failure_retry_cnt = 2;
    /* Zero-init would leave SAE on slow hunt-and-peck only, whose first
     * handshake timed out (reason 204). Prefer H2E, fall back if needed. */
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    /* UniFi: let the APs steer us (802.11k neighbour reports, 802.11v BSS
     * transition); the roaming app (sdkconfig) also scans when weak. */
    cfg.sta.rm_enabled = 1;
    cfg.sta.btm_enabled = 1;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &cfg), TAG, "config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");
    /* Unit 0.25 dBm. Kept below the 20 dBm default: see sdkconfig.defaults. */
    esp_wifi_set_max_tx_power(CONFIG_ESP_PHY_MAX_WIFI_TX_POWER * 4);
    return ESP_OK;
}

void wifi_reconnect(void)
{
    if (!s_st.started || !s_st.configured) {
        return;
    }
    ESP_LOGW(TAG, "rejoining (link up but unresponsive)");
    /* The disconnect event starts the retry timer, which reconnects. */
    esp_wifi_disconnect();
}

void wifi_stop(void)
{
    if (!s_st.started || !s_st.configured) {
        return;
    }
    xTimerStop(s_retry_timer, 0);
    esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event);
    esp_wifi_disconnect();
    esp_wifi_stop();
    s_st.connected = false;
}

void wifi_get_status(wifi_status_t *st)
{
    if (s_st.connected) {
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            s_st.rssi = ap.rssi;
        }
    }
    *st = s_st;
}
