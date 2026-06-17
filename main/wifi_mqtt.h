#pragma once

#include "mqtt_client.h"

#define EXAMPLE_ESP_WIFI_SSID      "Gasnyca"
#define EXAMPLE_ESP_WIFI_PASS      "Honda7000rpm"
//ilosc prób połączenia
#define EXAMPLE_ESP_MAXIMUM_RETRY  5

#ifdef __cplusplus
extern "C" {
#endif

void wifi_init_sta(void);

/**
 * Zwraca uchwyt klienta MQTT (lub NULL, jeśli jeszcze nie gotowy).
 */
esp_mqtt_client_handle_t wifi_mqtt_get_client(void);

#ifdef __cplusplus
}
#endif