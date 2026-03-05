/*
 * main.c
 *
 * Follow Focus Motor Unit
 */

#include "driver/gpio.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"

#include "esp_wifi_types_generic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "hal/gpio_types.h"
#include "rom/ets_sys.h"
#include "nvs_flash.h"
#include "portmacro.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define ESPNOW_WIFI_MODE  WIFI_MODE_STA
#define ESPNOW_WIFI_IF    WIFI_IF_STA
#define ESPNOW_CHANNEL    1

#define TAG "motor"
#define LOW  0
#define HIGH 1

#define OUTPUT_DIR  GPIO_NUM_9
#define OUTPUT_STEP GPIO_NUM_8

#define MOTOR_M0    GPIO_NUM_3
#define MOTOR_M1    GPIO_NUM_2
#define MOTOR_M2    GPIO_NUM_4
#define STEP_FACTOR 2

static int8_t step = 0;
static portMUX_TYPE step_mux = portMUX_INITIALIZER_UNLOCKED;

static void motor_gpio_setup(void) {
    /* gpio modes */
    ESP_ERROR_CHECK(gpio_set_direction(OUTPUT_DIR, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(OUTPUT_STEP, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(MOTOR_M0, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(MOTOR_M1, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(MOTOR_M2, GPIO_MODE_OUTPUT));

    /* gpio initial outputs */
    ESP_ERROR_CHECK(gpio_set_level(OUTPUT_DIR, LOW));
    ESP_ERROR_CHECK(gpio_set_level(OUTPUT_STEP, LOW));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_M0, LOW));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_M1, HIGH));
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_M2, LOW));
}

static void motor_wifi_setup(void) {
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

static void motor_espnow_recv_cb(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
    if (len == 0) {
        return;
    }

    uint8_t step_val = data[0];
    uint8_t dir_val = data[1];

    taskENTER_CRITICAL_ISR(&step_mux);
    step += (dir_val ? 1 : -1) * step_val;
    taskEXIT_CRITICAL_ISR(&step_mux);
}

void app_main(void) {
    motor_gpio_setup();

    /* init nvs */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    motor_wifi_setup();

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(motor_espnow_recv_cb));

    static const uint8_t control_mac[6] = {0x64, 0xE8, 0x33, 0xB5, 0x7F, 0xC8};

    esp_now_peer_info_t control_info = {0};
    memcpy(control_info.peer_addr, control_mac, 6);
    control_info.channel = ESPNOW_CHANNEL;
    control_info.ifidx = ESPNOW_WIFI_IF;
    control_info.encrypt = false;

    ESP_ERROR_CHECK(esp_now_add_peer(&control_info));

    uint8_t step_val;
    uint8_t dir_val;
    for (;;) {
        vTaskDelay(10 / portTICK_PERIOD_MS);

        taskENTER_CRITICAL(&step_mux);
        step_val = abs(step);
        dir_val = step > 0 ? 1 : 0;
        step = 0;
        taskEXIT_CRITICAL(&step_mux);

        if (!step_val) {
            continue;
        }

        ESP_LOGI(TAG, "step: %d, dir: %s", step_val, dir_val ? "clockwise" : "counter-clockwise");

        gpio_set_level(OUTPUT_DIR, dir_val);

        for (size_t i = 0; i < STEP_FACTOR * step_val; i++) {
            gpio_set_level(OUTPUT_STEP, HIGH);
            ets_delay_us(10);
            gpio_set_level(OUTPUT_STEP, LOW);
        }
    }
}
