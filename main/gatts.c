#include <string.h>
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_defs.h" // Все UUID здесь
#include "esp_blufi.h"

#include "gatts.h"
#include "sensor.h"
#include "spi.h"
#include "blufi.h"
#include "times.h"
#include "ota.h"
#include "tasks.h"

// Глобальные переменные для нашего нового канала
uint16_t sensor_handle;
uint16_t command_handle;
esp_gatt_if_t sensor_gatt_if = ESP_GATT_IF_NONE;

uint16_t sensor_conn_id = 0xffff;

uint32_t ble_last_rx_activity = 0;

volatile bool ble_stream_allowed = false;

// Глобальная структура параметров, чтобы помнить адрес устройства
static esp_ble_conn_update_params_t global_conn_params = {0};

void apply_ble_fast_parameters(void *arg) {
    vTaskDelay(pdMS_TO_TICKS(3000)); // Вежливо ждем 3 секунды, пока BluFi настроится
    
    if (sensor_conn_id != 0xffff) {
        ESP_LOGI("GATTS_SPEED", "Applying 2-second Supervision Timeout and High-Speed interval...");
        
        global_conn_params.min_int = 0x0009; // 11.25 мс
        global_conn_params.max_int = 0x000C; // 15 мс
        global_conn_params.latency = 0;
        global_conn_params.timeout = 200;         // Жесткие 2 секунды контроля связи

        esp_ble_gap_update_conn_params(&global_conn_params);
    }
    vTaskDelete(NULL); // Удаляем временную задачу
}
void sensor_gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) 
{
    switch (event) {
        case ESP_GATTS_REG_EVT:
            if (param->reg.app_id == 1) { // Наш ID
                sensor_gatt_if = gatts_if;
                
                // Используем структуру для создания сервиса
                esp_gatt_srvc_id_t service_id = {
                    .is_primary = true,
                    .id.inst_id = 0x00,
                    .id.uuid.len = ESP_UUID_LEN_16,
                    .id.uuid.uuid.uuid16 = 0x00FF, // UUID сервиса
                };
                esp_ble_gatts_create_service(gatts_if, &service_id, 6); 
            }
            break;

        case ESP_GATTS_CREATE_EVT:
            // Сервис создан, запускаем его и добавляем характеристику
            esp_ble_gatts_start_service(param->create.service_handle);
            
            esp_bt_uuid_t char_uuid = {
                .len = ESP_UUID_LEN_16,
                .uuid.uuid16 = 0xFF01, // UUID характеристики
            };
            
			uint8_t dummy_value[256] = {0};
			esp_attr_value_t char_val = {
				.attr_max_len = 256,      // МАКСИМАЛЬНАЯ ДЛИНА СТРОКИ
				.attr_len     = 0,
				.attr_value   = dummy_value,
			};

            // Права: Чтение + Уведомление (Notify)
            esp_ble_gatts_add_char(param->create.service_handle, &char_uuid, 
                                   ESP_GATT_PERM_READ, 
                                   ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY, 
                                   &char_val, NULL);
            break;

		case ESP_GATTS_ADD_CHAR_EVT:
			if (param->add_char.char_uuid.uuid.uuid16 == 0xFF01) {
				sensor_handle = param->add_char.attr_handle;
				// Только ТЕПЕРЬ добавляем ВТОРУЮ характеристику
				esp_bt_uuid_t char2_uuid = {.len = ESP_UUID_LEN_16, .uuid.uuid16 = 0xFF02};
				esp_ble_gatts_add_char(param->add_char.service_handle, &char2_uuid,
									   ESP_GATT_PERM_WRITE,
									   ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR, NULL, NULL);
			} else {
				command_handle = param->add_char.attr_handle;
				ESP_LOGI("GATTS", "Обе трубы готовы! 01: %d, 02: %d", sensor_handle, command_handle);
			}
			break;
		
        case ESP_GATTS_CONNECT_EVT:
			sensor_conn_id = param->connect.conn_id;
			sensor_gatt_if = gatts_if;
			ble_stream_allowed = false; // Ждем стартовой команды от Flutter (наш предохранитель)
			
			ESP_LOGI("GATTS", "BLE physically connected. Scheduling parameter update...");

			// Запоминаем MAC-адрес подключившегося телефона
			memcpy(global_conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));

			// Создаем временную мимолетную задачу для отложенного разгона
			xTaskCreate(apply_ble_fast_parameters, "ble_param_task", 2048, NULL, 5, NULL);
            break;

        case ESP_GATTS_DISCONNECT_EVT:
            sensor_conn_id = 0xffff;
			ble_stream_allowed = false;
			ESP_LOGW("GATTS", "BLE Disconnected. Resetting status and restarting advertising...");
			// Сразу включаем рекламу, чтобы телефон при перезапуске приложения мгновенно нашел прибор
			esp_blufi_disconnect();
			//esp_ble_adv_params_t adv_params;
			//esp_ble_gap_start_advertising(&adv_params); 

            break;

		case ESP_GATTS_WRITE_EVT:
			ble_stream_allowed = true;
		   if (param->write.need_rsp) {
				esp_gatt_rsp_t gatt_rsp;
				memset(&gatt_rsp, 0, sizeof(esp_gatt_rsp_t));
				gatt_rsp.attr_value.handle = param->write.handle;
				gatt_rsp.attr_value.len = param->write.len;
				gatt_rsp.attr_value.offset = param->write.offset;
				memcpy(gatt_rsp.attr_value.value, param->write.value, param->write.len);
				
				esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, &gatt_rsp);
			}
			
			if (!param->write.is_prep) { // Простая запись (не длинная)
				// param->write.value - это массив байт от телефона
				// param->write.len - длина команды
				
				// Маленький лайфхак: завершим строку нулем для безопасности
				//char cmd_str[64];
				int len = param->write.len;
				char *cmd_str = (char *)malloc(len + 1);
				memcpy(cmd_str, param->write.value, len);
				cmd_str[len] = '\0';
				ESP_LOGI("GATTS", "Received command: %s", cmd_str);

				// Обрабатываем команду
				if (strcmp(cmd_str, "GET_SENSORS") == 0)
					send_sensors();
				if (strcmp(cmd_str, "GET_NET") == 0)
					get_net();
				if (strncmp(cmd_str, "SET_STATIC:", 11) == 0)
					set_static(cmd_str);
				if (strcmp(cmd_str, "SET_DHCP") == 0)
					set_dhcp();
				if (strcmp(cmd_str, "GET_SYNC_TIME") == 0) 
					send_last_sync_sntp();
				if (strncmp(cmd_str, "SET_TZ:", 7) == 0) {
					int offset = atoi(cmd_str + 7);
					save_tz_to_nvs(offset);
					set_timezone(offset);
					// После смены пояса нужно обновить время в RTC, 
					// так как системное время изменилось!
					system_time_to_rtc();
				}
				if (strcmp(cmd_str, "START_OTA") == 0) {
					ESP_LOGI("OTA", " Запуск обновления...");
					// Вызываем функцию обновления
					run_ota_update_secure(); 
					//run_ota_update(); 
				}
				if (strcmp(cmd_str, "RESET") == 0) { // Program reset
					esp_restart();
				}
				if (strcmp(cmd_str, "GET_LOGS") == 0) {
					 // Начинаем выгрузку флешки
				}
				if (strncmp(cmd_str, "HIST:", 5) == 0) {
					int target_id;
					int count;
					int step;

					// sscanf — лучший друг для разбора строк с разделителями
					if (sscanf(cmd_str, "HIST:%d:%d:%d", &target_id, &count, &step) == 3) {
						ESP_LOGI("GATTS", "Запрос истории: ID %d, Кол-во %d, Шаг %d", target_id, count, step);
						
						// Вызываем нашу функцию (которую мы написали раньше)
						dump_history_safe(target_id, count, step);
					}
				}
				if (strcmp(cmd_str, "HISTORY_ALL") == 0) {
					ESP_LOGI("GATTS", "Received HISTORY_ALL request, waking up history_task");
					
					if (history_task_handle != NULL) {
						gl_unsent=false; //Вся история
						// Разблокируем нашу задачу отправки истории
						xTaskNotifyGive(history_task_handle); 
					} else {
						ESP_LOGE("GATTS", "history_task_handle is NULL!");
					}
					// Мгновенно выходим из колбэка. Стек BLE свободен и продолжает дышать!
				}
				if (strcmp(cmd_str, "HISTORY_UNSENT") == 0) {
					ESP_LOGI("GATTS", "Received HISTORY_UNSENT request");
					if (history_task_handle != NULL) {
						gl_unsent = true; // Только непереданное
						// Разблокируем нашу задачу отправки истории
						xTaskNotifyGive(history_task_handle); 
					} else {
						ESP_LOGE("GATTS", "history_task_handle is NULL!");
					}
				}
				if (strcmp(cmd_str, "SKIP_QUEUE") == 0) {
					ESP_LOGW("GATTS", "Command SKIP_QUEUE received. Synchronizing Tail with Head...");
					
					// Приравниваем указатели в оперативной памяти
					current_tail_addr = current_head_addr;
					
					// Железно фиксируем новое состояние в EEPROM часов, используя наш "умный" метод
					save_tail_to_eeprom(current_tail_addr);
					
					// Опционально: шлем подтверждение во Flutter, если нужно обновить интерфейс
					send_ble_data("SKIP_OK");
				}
				if (strncmp(cmd_str, "SET_INTERVAL:", 13) == 0) {
					uint32_t new_interval = atoi(cmd_str + 13);
					
					// Защита «от дурака» на стороне Си (интервал от 1 минуты до 24 часов)
					if (new_interval >= 60 && new_interval <= 86400) {
						log_interval_sec = new_interval;
						
						// Перезапускаем наш программный таймер логирования с новым периодом!
						// esp_timer принимает время в микросекундах
						esp_timer_stop(log_timer);
						esp_timer_start_periodic(log_timer, (uint64_t)log_interval_sec * 1000000);
						
						// Железно сохраняем этот интервал в NVS (или EEPROM часов), чтобы не стерся при рестарте
						save_log_interval_to_nvs(log_interval_sec);
						
						ESP_LOGI("GATTS", "Log interval successfully updated to %u sec", log_interval_sec);
					}
				}
				if (strcmp(cmd_str, "GET_INTERVAL") == 0) {
					char rsp_str[32];
					snprintf(rsp_str, sizeof(rsp_str), "LOG_INT:%lu", log_interval_sec);
					send_ble_data(rsp_str); // Отправляем текущее значение во Flutter
				}
				if (strcmp(cmd_str, "GET_ERRORS") == 0) {
					ESP_LOGI("GATTS", "Запрос архивных ошибок из RAM");
					send_server_errors();
				}

				free(cmd_str);
			}
			break;
		
        default:
            break;
    }
}

void send_ble_data(const char* data)
{
    if (sensor_gatt_if == ESP_GATT_IF_NONE || sensor_conn_id == 0xffff || !ble_stream_allowed) return;

    if (xSemaphoreTake(ble_send_mutex, portMAX_DELAY) == pdTRUE) {
		esp_err_t send_err;
		int retry_count = 0;
		do {

			send_err = esp_ble_gatts_send_indicate(sensor_gatt_if, sensor_conn_id, sensor_handle, 
												   strlen(data), (uint8_t *)data, false);
			
			if (send_err == ESP_ERR_NO_MEM) {
				// Очередь забита! Спим 5-10 мс, давая радиомодулю опустошить буфер
				vTaskDelay(pdMS_TO_TICKS(10));
				retry_count++;
			}
		} while (send_err != ESP_OK); 

        xSemaphoreGive(ble_send_mutex);
    }
}


