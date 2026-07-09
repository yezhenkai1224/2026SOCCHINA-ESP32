#include "espnow_sr.h"

const char *TAG = "ESP_NOW";
void app_wifi_init()
{
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_initiator_bind_press_cb(void)
{
    ESP_LOGI(TAG, "initiator bind press");
    espnow_ctrl_initiator_bind(ESPNOW_ATTRIBUTE_KEY_1, true);
}

void app_initiator_send_press_cb(uint32_t status)
{
    ESP_LOGI(TAG, "initiator send");
    espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, ESPNOW_ATTRIBUTE_POWER, status);
}

void app_responder_ctrl_data_cb(espnow_attribute_t initiator_attribute, espnow_attribute_t responder_attribute, uint32_t status)
{
    ESP_LOGI(TAG, "app_responder_ctrl_data_cb, initiator_attribute: %d, responder_attribute: %d, value: %" PRIu32 "", initiator_attribute, responder_attribute, status);
    switch (responder_attribute)
    {
    case 260:
        lv_label_set_text_fmt(ui_Label13, "%d%%", (int)status);
        lv_label_set_text_fmt(ui_Label37, "%d%%", (int)status);
        break;
    case 261:
        lv_label_set_text_fmt(ui_Label36, "%.1fV", (double)status);
        break;
    case 262:
        lv_label_set_text_fmt(ui_Label18, "%.1f", (double)status);
        lv_label_set_text_fmt(ui_Label24, "%.1f", (double)status);
        break;
    case 256:
        lv_label_set_text_fmt(ui_Label38, "%.1f", (double)status);
        break;
    case 257:
        lv_label_set_text_fmt(ui_Label40, "%.1f", (double)status);
        break;
    case 258:
        lv_label_set_text_fmt(ui_Label41, "%.1f", (double)status);
        break;
    case 259:
        lv_label_set_text_fmt(ui_Label21, "%d", (int)status);
        lv_label_set_text_fmt(ui_Label19, "%d", (int)status);
        break;
    default:
        break;
    }

    if (responder_attribute == 1)
    {
        lv_label_set_text_fmt(ui_Label18, "%.0f Hz", (double)status);
    }
    else if (responder_attribute == 2)
    {
        switch (status)
        {
        case 0:
            lv_label_set_text_fmt(ui_Label21, "高度模式");
            break;
        case 1:
            lv_label_set_text_fmt(ui_Label21, "定点模式");
            break;
        case 2:
            lv_label_set_text_fmt(ui_Label21, "手动模式");
            break;
        case 3:
            lv_label_set_text_fmt(ui_Label21, "自动模式");
            break;
        case 4:
            lv_label_set_text_fmt(ui_Label21, "FM调制");
            break;
        case 5:
            lv_label_set_text_fmt(ui_Label21, "ASK调制");
            break;
        case 6:
            lv_label_set_text_fmt(ui_Label21, "FSK调制");
            break;
        case 7:
            lv_label_set_text_fmt(ui_Label21, "PSK调制");
            break;
        default:
            break;
        }
    }
    else if (responder_attribute == 5)
    {
        switch (status)
        {
        case 0:
            lv_label_set_text_fmt(ui_Label19, "高度模式");
            break;
        case 1:
            lv_label_set_text_fmt(ui_Label19, "定点模式");
            break;
        case 2:
            lv_label_set_text_fmt(ui_Label19, "手动模式");
            break;
        case 3:
            lv_label_set_text_fmt(ui_Label19, "自动模式");
            break;
        case 4:
            lv_label_set_text_fmt(ui_Label19, "2FSK调制");
            break;
        case 5:
            lv_label_set_text_fmt(ui_Label19, "2PSK调制");
            break;
        default:
            break;
        }
    }
    else if (responder_attribute == 6)
    {
        lv_label_set_text_fmt(ui_Label24, "%.0f Hz", (double)status);
    }
    else if (responder_attribute == 7)
    {
        lv_label_set_text_fmt(ui_Label25, "%.0f", (double)status);
    };
}
