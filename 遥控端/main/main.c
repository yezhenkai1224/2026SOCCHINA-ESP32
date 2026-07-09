// ========================================
//         无人机目标检测综合控制平台
//            V1.0（ESP32接收端）
//               ESP-IDF v6.0
// ========================================
#include <stdio.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_lcd_panel_io.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c.h"
#include "esp_heap_caps.h"
#include "lvgl.h"
#include "lvgl_interface.h"
#include "st7701s.h"
#include "ui.h"
#include "espnow_sr.h"
#define CONTROL_KEY_GPIO 0
static const char *TAG = "main";
void lvgl_hander(void *arg);

void espnow_recv_task(void *arg)
{
    while (1)
    {
        espnow_ctrl_responder_data(app_responder_ctrl_data_cb);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void)
{
    spi_9bit_init();
    st7701s_init();
    lvgl_disp_init();
    lvgl_indev_init();
    ui_init();
    espnow_storage_init(); // NVS存储初始化
    app_wifi_init();       // 无线网络初始化
    espnow_config_t espnow_config = ESPNOW_INIT_CONFIG_DEFAULT();
    espnow_init(&espnow_config); // espnow初始化
    xTaskCreatePinnedToCore(lvgl_hander, "lvgl_hander", 1024 * 4, NULL, 3, NULL, 1);
    ESP_ERROR_CHECK(espnow_ctrl_responder_bind(30 * 1000, -90, NULL));
    // xTaskCreate(espnow_recv_task, "espnow_recv_task", 4096, NULL, 4, NULL);
    espnow_ctrl_responder_data(app_responder_ctrl_data_cb);
}

void lvgl_hander(void *arg)
{
    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(5));
        lv_timer_handler();
    }
}
