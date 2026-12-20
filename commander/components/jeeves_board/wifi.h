#pragma once

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    bool started;           /* wifi_init() has been called */
    bool configured;        /* SSID set in sdkconfig */
    bool connected;         /* has an IP address */
    char ssid[33];
    char ip[16];
    int rssi;               /* dBm, valid when connected */
    int disconnects;        /* count since boot */
    int last_reason;        /* last wifi_err_reason_t on disconnect */
    int roams;              /* AP changes by the roaming app since boot */
} wifi_status_t;

/* Start station mode and keep (re)connecting in the background. */
esp_err_t wifi_init(void);

void wifi_get_status(wifi_status_t *st);

/* Drop the association and rejoin (strongest AP again, fresh ARP).
 * For when Wi-Fi looks up but nothing gets through. */
void wifi_reconnect(void);

/* Disconnect and power the radio down (before deep sleep). */
void wifi_stop(void);
