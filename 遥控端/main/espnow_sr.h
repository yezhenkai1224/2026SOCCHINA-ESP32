#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "espnow.h"
#include "espnow_ctrl.h"
#include "espnow_utils.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "ui.h"

void app_wifi_init();
void app_initiator_send_press_cb(uint32_t status);
void app_initiator_bind_press_cb(void);
void app_responder_ctrl_data_cb(espnow_attribute_t initiator_attribute, espnow_attribute_t responder_attribute, uint32_t status);