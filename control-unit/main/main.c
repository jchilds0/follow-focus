/*
 * main.c
 *
 * Follow Focus Control Unit
 */

#include "driver/gpio.h"

#include "esp_attr.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_intr_alloc.h"
#include "esp_now.h"
#include "esp_wifi.h"

#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "nvs_flash.h"
#include "portmacro.h"
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define ESPNOW_WIFI_MODE  WIFI_MODE_STA
#define ESPNOW_WIFI_IF    WIFI_IF_STA
#define ESPNOW_CHANNEL    1

#define TAG "encoder"
#define LOW  0
#define HIGH 1

#define INPUT_A    GPIO_NUM_8
#define INPUT_B    GPIO_NUM_10

#define CONF_IN_PIN_SEL ((1ULL<<INPUT_A) | (1ULL<<INPUT_B))

typedef int8_t rotation_e;
static int8_t step = 0;
static portMUX_TYPE step_mux = portMUX_INITIALIZER_UNLOCKED;

static const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

static volatile uint8_t prev_state = 0;

static void IRAM_ATTR gpio_isr_handler(void* arg) {
    uint8_t a = gpio_get_level(INPUT_A);
    uint8_t b = gpio_get_level(INPUT_B);

    uint32_t current_state = (a << 1) | b;
    uint8_t index = (prev_state << 2) | current_state;
    rotation_e delta = transition_table[index];

    prev_state = current_state;

    if (current_state == 1 || current_state == 2) {
        taskENTER_CRITICAL_ISR(&step_mux);
        step += delta;
        taskEXIT_CRITICAL_ISR(&step_mux);
    }
}

static void control_gpio_setup(void) {
    gpio_config_t in_conf = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = CONF_IN_PIN_SEL,
        .pull_up_en = false,
        .pull_down_en = false,
    };

    ESP_ERROR_CHECK(gpio_config(&in_conf));

    uint8_t a = gpio_get_level(INPUT_A);
    uint8_t b = gpio_get_level(INPUT_B);
    prev_state = (a << 1) | b;

    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_LEVEL1));
    ESP_ERROR_CHECK(gpio_isr_handler_add(INPUT_A, gpio_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(INPUT_B, gpio_isr_handler, NULL));

}

static void control_wifi_setup(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t wifi_conf = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_conf));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(ESPNOW_WIFI_MODE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_protocol(
        ESPNOW_WIFI_IF,
        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR
    ));
}

void app_main(void) {
    /* init nvs */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    control_gpio_setup();
    control_wifi_setup();

    ESP_ERROR_CHECK(esp_now_init());

    static const uint8_t motor_mac[6] = {0x58, 0x8C, 0x81, 0xA3, 0x24, 0x20};

    esp_now_peer_info_t motor_info = {0};
    memcpy(motor_info.peer_addr, motor_mac, 6);
    motor_info.channel = ESPNOW_CHANNEL;
    motor_info.ifidx = ESPNOW_WIFI_IF;
    motor_info.encrypt = false;

    ESP_ERROR_CHECK(esp_now_add_peer(&motor_info));

    uint8_t step_val;
    uint8_t dir_val;
    for (;;) {
        vTaskDelay(20 / portTICK_PERIOD_MS);

        taskENTER_CRITICAL(&step_mux);
        step_val = abs(step);
        dir_val = step > 0 ? 1 : 0;
        step = 0;
        taskEXIT_CRITICAL(&step_mux);

        if (!step_val) {
            continue;
        }

        ESP_LOGI(TAG, "step: %d, dir: %s", step_val, dir_val ? "clockwise" : "counter-clockwise");

        /* send motor cmd */
        uint8_t data[] = {step_val, dir_val}; 
        esp_err_t ret = esp_now_send(motor_info.peer_addr, data, sizeof(data));
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "error sending msg: %s", esp_err_to_name(ret));
        }
    }
}
