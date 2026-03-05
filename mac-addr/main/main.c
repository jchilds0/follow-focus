/*
 * Get the mac address of an ESP32 C3
 */

#include <stdio.h>
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_log.h"

static const char *TAG = "mac_example";

void app_main(void)
{
    uint8_t mac[6];

    // Get base MAC address (factory programmed in eFuse)
    esp_err_t ret = esp_read_mac(mac, ESP_MAC_WIFI_STA);

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "ESP32-C3 MAC Address: %02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2],
                 mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGE(TAG, "Failed to read MAC address");
    }
}
