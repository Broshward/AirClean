#include <stdint.h>
#include <time.h>
#include "esp_err.h"
#include "esp_bt_defs.h"
#include "esp_timer.h"

typedef enum {
    LED_STATE_OFF,          // Нет связи с роутером (выключен)
    LED_STATE_WIFI_ONLY,    // Есть только Wi-Fi: 0.8с горит, 2.2с не горит (период 3с)
    LED_STATE_SERVER_REACH, // Сервер доступен (пинг/TCP OK): 1.0с горит, 1.0с не горит
    LED_STATE_DATA_OK       // Пакет ушел и принят сервером ("ОК"): горит постоянно
} led_state_t;

void sensorsTask(void *pvParameters); 
void tcp_clientTask(void *pvParameters); // prototype of task function from tcp_client_v4.c file
void timeTask(void *pvParameters);
void test(void *pvParameters);
void history_export_task(void *pvParameters);
void check_server_reachability_task(void *pvParameters); 

void configure_led(void);
void save_log_interval_to_nvs(uint32_t interval);
void send_server_errors(void);
void set_led_state(led_state_t new_state);


extern float gl_luminosity;
extern float gl_temp;
extern float gl_chip_temp;
extern uint8_t gl_temperature[2];

extern time_t gl_last_send_time;
extern uint32_t log_interval_sec;

extern esp_timer_handle_t log_timer, send_timer;

extern bool gl_unsent; 



