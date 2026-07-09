#include "ui.h"
#include "espnow_sr.h"
#include "esp_system.h"
#include "driver/gpio.h"
uint16_t case_menu = 0;

void CHANGE04(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 4);
}

void CHANGE03(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 3);
}

void CHANGE01(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 1);
}

void CHANGE02(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 2);
}

void pairing_espnow(lv_event_t *e)
{
	app_initiator_bind_press_cb();
}

void TYPE_BOXIN(lv_event_t *e)
{
	case_menu = lv_dropdown_get_selected(ui_Dropdown1);
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 2, case_menu);
}

void reset_esp(lv_event_t *e)
{
	vTaskDelay(500 / portTICK_PERIOD_MS);
	esp_restart();
}

void measurement(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 5, 1);
}

void off_screen(lv_event_t *e)
{
	gpio_set_level(38, 0);
}

void On_screen(lv_event_t *e)
{
	gpio_set_level(38, 1);
}

void CHANGEOFF(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 0, 0);
}

void CHANGEAUTO(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 5);
}

void CHANGEARM(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 6);
}

void CHANGEUP(lv_event_t *e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 7);
}

void CHANGEDOWN(lv_event_t * e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 8);
}

void CHANGEUPON(lv_event_t * e)
{
	espnow_ctrl_initiator_send(ESPNOW_ATTRIBUTE_KEY_1, 3, 9);
}
