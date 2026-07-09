// ========================================
//         无人机目标检测综合控制平台
//            V1.0（ESP32接收端）
//               ESP-IDF v6.0
// ========================================
#include "esp_system.h"
#include "espnow_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "c_library_v2/common/mavlink.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "espnow.h"
#include "espnow_ctrl.h"
#include "led_strip.h"
#include "iot_button.h"
#include <inttypes.h>
#include <stddef.h>
#include <stdlib.h>
#define CONTROL_KEY_GPIO GPIO_NUM_9
#define LED_STRIP_GPIO GPIO_NUM_8
static const char *TAG = "app_main";
#define UART_PORT UART_NUM_1
uint8_t cmd;
uint8_t c1 = 0;
typedef struct
{
    button_driver_t base;
    int gpio_num;
    int active_level;
} gpio_driver_t;

static uint8_t gpio_driver_get_key_level(button_driver_t *driver)
{
    gpio_driver_t *self = __containerof(driver, gpio_driver_t, base);
    int level = gpio_get_level(self->gpio_num);
    return (level == self->active_level) ? 1 : 0;
}

static esp_err_t gpio_driver_del(button_driver_t *driver)
{
    gpio_driver_t *self = __containerof(driver, gpio_driver_t, base);
    free(self);
    return ESP_OK;
}

static button_driver_t *create_gpio_driver(int gpio_num, int active_level)
{
    gpio_driver_t *driver = calloc(1, sizeof(gpio_driver_t));
    if (!driver)
        return NULL;
    driver->gpio_num = gpio_num;
    driver->active_level = active_level;
    driver->base.get_key_level = gpio_driver_get_key_level;
    driver->base.del = gpio_driver_del;
    return &driver->base;
}

typedef struct __attribute__((packed))
{
    float voltage;
    float current;
    uint8_t battery;
    float altitude;
    float vx;
    float vy;
    float vz;
    uint8_t flight_mode;
} uav_status_t;

static uav_status_t g_uav_status;

typedef enum
{
    APP_ESPNOW_CTRL_INIT,
    APP_ESPNOW_CTRL_BOUND,
    APP_ESPNOW_CTRL_MAX
} app_espnow_ctrl_status_t;

static app_espnow_ctrl_status_t s_espnow_ctrl_status = APP_ESPNOW_CTRL_INIT;
static led_strip_handle_t g_strip_handle = NULL;

void Task_Mavlink_RX(void *pvParam)
{
    uint8_t data;
    mavlink_message_t msg;
    mavlink_status_t status;

    while (1)
    {
        if (uart_read_bytes(UART_NUM_1, &data, 1, portMAX_DELAY) > 0)
        {
            if (mavlink_parse_char(MAVLINK_COMM_0, data, &msg, &status))
            {
                switch (msg.msgid)
                {
                case MAVLINK_MSG_ID_HEARTBEAT:
                {
                    mavlink_heartbeat_t hb;
                    mavlink_msg_heartbeat_decode(&msg, &hb);
                    g_uav_status.flight_mode = hb.custom_mode;
                    ESP_LOGI(TAG, "Mode: %" PRIu32, hb.custom_mode);
                    break;
                }
                case MAVLINK_MSG_ID_SYS_STATUS:
                {
                    mavlink_sys_status_t sys;
                    mavlink_msg_sys_status_decode(&msg, &sys);
                    g_uav_status.voltage = sys.voltage_battery / 1000.0f;
                    g_uav_status.current = sys.current_battery / 100.0f;
                    g_uav_status.battery = sys.battery_remaining;
                    ESP_LOGI(TAG, "Battery: %.2fV %d%%", g_uav_status.voltage, g_uav_status.battery);
                    break;
                }
                case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
                {
                    mavlink_global_position_int_t pos;
                    mavlink_msg_global_position_int_decode(&msg, &pos);
                    g_uav_status.altitude = pos.relative_alt / 1000.0f;
                    g_uav_status.vx = pos.vx / 100.0f;
                    g_uav_status.vy = pos.vy / 100.0f;
                    g_uav_status.vz = pos.vz / 100.0f;
                    ESP_LOGI(TAG, "Alt: %.2f m, V: %.2f %.2f %.2f", g_uav_status.altitude, g_uav_status.vx, g_uav_status.vy, g_uav_status.vz);
                    break;
                }
                default:
                    break;
                }
            }
        }
    }
    vTaskDelete(NULL);
}

void send_mavlink_command(uint16_t command, float p1, float p2, float p3, float p4, float p5, float p6, float p7)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_command_long_pack(1, MAV_COMP_ID_ONBOARD_COMPUTER, &msg, 1, 1, command, 0, p1, p2, p3, p4, p5, p6, p7);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    uart_write_bytes(UART_NUM_1, (const char *)buf, len);
    ESP_LOGI(TAG, "Send MAV_CMD: %d", command);
}

void send_velocity_command(float vx, float vy, float vz)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    mavlink_msg_set_position_target_local_ned_pack(
        1,
        MAV_COMP_ID_ONBOARD_COMPUTER,
        &msg,
        esp_log_timestamp(),
        1,
        1,
        MAV_FRAME_BODY_NED,
        0b0000111111000111,
        0, 0, 0,            // position
        vx, vy, vz,         // velocity
        0, 0, 0,            // acceleration
        0, 0                // yaw
    );
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    uart_write_bytes(UART_NUM_1, (const char *)buf, len);
    ESP_LOGI(TAG, "Velocity cmd vx=%.2f vy=%.2f vz=%.2f", vx, vy, vz);
}

void UAV_Control(uint8_t cmd)
{
    switch (cmd)
    {
    case 1: // ARM
        send_mavlink_command(MAV_CMD_COMPONENT_ARM_DISARM, 1, 0, 0, 0, 0, 0, 0);
        break;
    case 2: // TAKEOFF
        send_mavlink_command(MAV_CMD_NAV_TAKEOFF, 15, 0, 0, 0, NAN, NAN, 2);
        break;
    case 3: // LAND
        send_mavlink_command(MAV_CMD_NAV_LAND, 0, 0, 0, 0, NAN, NAN, 0);
        break;
    case 4: // 左转
        send_mavlink_command(MAV_CMD_CONDITION_YAW, 90, 30, -1, 1, 0, 0, 0);
        break;
    case 5: // 右转
        send_mavlink_command(MAV_CMD_CONDITION_YAW, 90, 30, 1, 1, 0, 0, 0);
        break;
    case 6: // DISARM
        send_mavlink_command(MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0);
        break;
    case 7: // 向前飞
        send_velocity_command(1.0, 0, 0);
        break;
    case 8: // 向后飞
        send_velocity_command(-1.0, 0, 0);
        break;
    case 9: // 向左飞
        send_velocity_command(0, -1.0, 0);
        break;
    case 10: // 向右飞
        send_velocity_command(0, 1.0, 0);
        break;
    case 11: // 向上飞
        send_velocity_command(0, 0, -0.6);
        break;
    case 12: // 向下降
        send_velocity_command(0, 0, 0.6);
        break;
    }
}

static char *bind_error_to_string(espnow_ctrl_bind_error_t bind_error)
{
    switch (bind_error)
    {
    case ESPNOW_BIND_ERROR_NONE:
    {
        return "No error";
        break;
    }
    case ESPNOW_BIND_ERROR_TIMEOUT:
    {
        return "bind timeout";
        break;
    }
    case ESPNOW_BIND_ERROR_RSSI:
    {
        return "bind packet RSSI below expected threshold";
        break;
    }
    case ESPNOW_BIND_ERROR_LIST_FULL:
    {
        return "bindlist is full";
        break;
    }
    default:
    {
        return "unknown error";
        break;
    }
    }
}

static void app_wifi_init()
{
    esp_event_loop_create_default();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static void app_led_init(void)
{
    /* LED strip initialization with the GPIO and pixels number*/
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_STRIP_GPIO,
        .max_leds = 1, // at least one LED on board
    };
    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000, // 10MHz
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &g_strip_handle));
    /* Set all LED off to clear all pixels */
    led_strip_clear(g_strip_handle);
}

void app_led_set_color(uint8_t red, uint8_t green, uint8_t blue)
{
    led_strip_set_pixel(g_strip_handle, 0, red, green, blue);
    led_strip_refresh(g_strip_handle);
}

static void app_initiator_send_press_cb(void *arg, void *usr_data)
{
    static bool status = 0;
    ESP_ERROR_CHECK(!(BUTTON_SINGLE_CLICK == iot_button_get_event(arg)));
    ESP_LOGI(TAG, "initiator send press");
    espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, ESPNOW_ATTRIBUTE_POWER, status);
    status = !status;
}

static void app_initiator_bind_press_cb(void *arg, void *usr_data)
{
    ESP_ERROR_CHECK(!(BUTTON_DOUBLE_CLICK == iot_button_get_event(arg)));
    if (s_espnow_ctrl_status == APP_ESPNOW_CTRL_INIT)
    {
        ESP_LOGI(TAG, "initiator bind press");
        espnow_ctrl_initiator_bind(ESPNOW_ATTRIBUTE_KEY_1, true);
        s_espnow_ctrl_status = APP_ESPNOW_CTRL_BOUND;
    }
    else
    {
        ESP_LOGI(TAG, "this device is already in bound status");
    }
}

static void app_initiator_unbind_press_cb(void *arg, void *usr_data)
{
    ESP_ERROR_CHECK(!(BUTTON_LONG_PRESS_START == iot_button_get_event(arg)));

    if (s_espnow_ctrl_status == APP_ESPNOW_CTRL_BOUND)
    {
        ESP_LOGI(TAG, "initiator unbind press");
        espnow_ctrl_initiator_bind(ESPNOW_ATTRIBUTE_KEY_1, false);
        s_espnow_ctrl_status = APP_ESPNOW_CTRL_INIT;
    }
    else
    {
        ESP_LOGI(TAG, "this device is not been bound");
    }
}

static void app_driver_init(void)
{
    app_led_init();
    gpio_config_t gpio_conf = {
        .pin_bit_mask = (1ULL << CONTROL_KEY_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = 1,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&gpio_conf));

    button_driver_t *driver = create_gpio_driver(CONTROL_KEY_GPIO, 0);
    if (!driver)
    {
        ESP_LOGE(TAG, "Failed to create button driver");
        return;
    }
    button_config_t btn_cfg = {
        .long_press_time = 1000,
        .short_press_time = 50,
    };

    button_handle_t button_handle;
    esp_err_t ret = iot_button_create(&btn_cfg, driver, &button_handle);
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Button create failed: %s", esp_err_to_name(ret));
        return;
    }

    iot_button_register_cb(button_handle, BUTTON_SINGLE_CLICK, NULL, app_initiator_send_press_cb, NULL);
    iot_button_register_cb(button_handle, BUTTON_DOUBLE_CLICK, NULL, app_initiator_bind_press_cb, NULL);
    iot_button_register_cb(button_handle, BUTTON_LONG_PRESS_START, NULL, app_initiator_unbind_press_cb, NULL);
}

static void app_responder_ctrl_data_cb(espnow_attribute_t initiator_attribute, espnow_attribute_t responder_attribute, uint32_t status)
{
    ESP_LOGI(TAG, "app_responder_ctrl_data_cb, initiator_attribute: %d, responder_attribute: %d, value: %" PRIu32 "", initiator_attribute, responder_attribute, status);
    if (responder_attribute == 3)
    {
        switch (status)
        {
        case 0:
            UAV_Control(1); // ARM
            break;
        case 1:
            UAV_Control(9);
            break;
        case 2:
            UAV_Control(10);
            break;
        case 3:
            UAV_Control(7);
            break;
        case 4:
            UAV_Control(8);
            break;
        case 5:  // 自动任务
            if (c1 == 0)
            {
                cmd = 0x01;
            }
            else if (c1 == 1)
            {
                cmd = 0x02;
            }
            uart_write_bytes(UART_NUM_0, &cmd, 1);
            c1++;
            if (c1 == 1)
            {
                c1 = 0;
            }
            break;
        case 6:
            UAV_Control(1);
            break;
        case 7:
            UAV_Control(2);
            break;
        }
        app_led_set_color(0, 255, 0);
    }
    else if (responder_attribute == 0)
    {
        UAV_Control(6);
        app_led_set_color(255, 0, 0);
    }
    else
    {
        UAV_Control(6);
        app_led_set_color(0, 0, 255);
    };
    vTaskDelay(50 / portTICK_PERIOD_MS);
    app_led_set_color(0, 0, 0);
}

static void app_responder_init(void)
{
    ESP_ERROR_CHECK(espnow_ctrl_responder_bind(30 * 1000, -90, NULL));
    espnow_ctrl_responder_data(app_responder_ctrl_data_cb);
}

static void app_espnow_event_handler(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    if (base != ESP_EVENT_ESPNOW)
    {
        return;
    }
    switch (id)
    {
    case ESP_EVENT_ESPNOW_CTRL_BIND:
    {
        espnow_ctrl_bind_info_t *info = (espnow_ctrl_bind_info_t *)event_data;
        ESP_LOGI(TAG, "bind, uuid: " MACSTR ", initiator_type: %d", MAC2STR(info->mac), info->initiator_attribute);
        app_led_set_color(0, 255, 0);
        break;
    }
    case ESP_EVENT_ESPNOW_CTRL_BIND_ERROR:
    {
        espnow_ctrl_bind_error_t *bind_error = (espnow_ctrl_bind_error_t *)event_data;
        ESP_LOGW(TAG, "bind error: %s", bind_error_to_string(*bind_error));
        break;
    }
    case ESP_EVENT_ESPNOW_CTRL_UNBIND:
    {
        espnow_ctrl_bind_info_t *info = (espnow_ctrl_bind_info_t *)event_data;
        ESP_LOGI(TAG, "unbind, uuid: " MACSTR ", initiator_type: %d", MAC2STR(info->mac), info->initiator_attribute);
        app_led_set_color(255, 0, 0);
        break;
    }
    default:
        break;
    }
}

void uart_init()
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_set_pin(UART_PORT, 4, 5, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_param_config(UART_PORT, &uart_config);
    uart_driver_install(UART_PORT, 2048, 0, 0, NULL, 0);
}

void Task_Heart(void *pvParam)
{
    ESP_LOGI(TAG, "Heart running");
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    while (1)
    {
        mavlink_msg_heartbeat_pack(1, MAV_COMP_ID_ONBOARD_COMPUTER, &msg, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
        uart_write_bytes(UART_NUM_1, (const char *)buf, len);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelete(NULL);
}

void Task_Send_Status(void *pvParam)
{
    while (1)
    {
        ESP_LOGI(TAG, "Status sent");
        espnow_ctrl_initiator_send(513, 260, g_uav_status.battery);
        espnow_ctrl_initiator_send(513, 261, g_uav_status.voltage * 100);
        espnow_ctrl_initiator_send(513, 262, g_uav_status.altitude * 100);
        espnow_ctrl_initiator_send(513, 256, g_uav_status.vx * 100);
        espnow_ctrl_initiator_send(513, 257, g_uav_status.vy * 100);
        espnow_ctrl_initiator_send(513, 258, g_uav_status.vz * 100);
        espnow_ctrl_initiator_send(513, 259, g_uav_status.flight_mode);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    uart_init();
    espnow_storage_init();
    app_wifi_init();
    app_driver_init();
    espnow_config_t espnow_config = ESPNOW_INIT_CONFIG_DEFAULT();
    espnow_init(&espnow_config);
    esp_event_handler_register(ESP_EVENT_ESPNOW, ESP_EVENT_ANY_ID, app_espnow_event_handler, NULL);
    app_responder_init();
    xTaskCreate(Task_Heart, "UAV", 4096, NULL, 1, NULL);
    xTaskCreate(Task_Mavlink_RX, "mav_rx", 4096, NULL, 5, NULL);
    xTaskCreate(Task_Send_Status, "status_tx", 4096, NULL, 4, NULL);
    vTaskDelay(10000 / portTICK_PERIOD_MS);
    send_mavlink_command(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_SYS_STATUS, 200000, 0, 0, 0, 0, 0);
    send_mavlink_command(MAV_CMD_SET_MESSAGE_INTERVAL, MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 200000, 0, 0, 0, 0, 0);
    while (1)
    {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}