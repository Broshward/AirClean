#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/socket.h>
#include <errno.h>
#include <netdb.h>            // struct addrinfo
#include <arpa/inet.h>
#include "driver/temperature_sensor.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "tasks.h"
#include "blufi.h"
#include "times.h"
#include "ping.h"
#include "i2c.h"
#include "oneshot_read_adc_main.c"
#include "spi.h"
#include "ota.h"
#include "sensor.h"
#include "gatts.h"


static const char *TCP_TAG = "TCP_IP";
RTC_DATA_ATTR time_t gl_last_send_time=0; // Last time in RTC SRAM part

// Переменная интервала отправки на сервер (по умолчанию 300 сек)
uint32_t log_interval_sec = 300;
esp_timer_handle_t log_timer, send_timer;

bool gl_unsent=false; // Это нужно, для выгрузки истории

#define MAX_SERVER_ERRORS 10
#define ERR_MSG_LEN 40

typedef struct {
    uint32_t timestamp;
    char message[ERR_MSG_LEN];
} server_error_t;

// Статический кольцевой буфер ошибок в RAM
static server_error_t error_log_ram[MAX_SERVER_ERRORS];
static int err_head = 0;
static int err_count = 0;

static led_state_t current_led_state = LED_STATE_OFF;
static esp_timer_handle_t led_timer = NULL;
static bool led_phase_on = false;
#define BLINK_GPIO 8

static void led_timer_callback(void *arg) 
{
    if (current_led_state == LED_STATE_WIFI_ONLY) {
        if (!led_phase_on) {
            gpio_set_level(BLINK_GPIO, 0); // ON
            led_phase_on = true;
            esp_timer_start_once(led_timer, 500000);  // 0.5 сек
        } else {
            gpio_set_level(BLINK_GPIO, 1); // OFF
            led_phase_on = false;
            esp_timer_start_once(led_timer, 2200000); // 2.2 сек (итого 3.0 сек)
        }
    } 
    else if (current_led_state == LED_STATE_SERVER_REACH) {
        if (!led_phase_on) {
            gpio_set_level(BLINK_GPIO, 0); // ON
            led_phase_on = true;
            esp_timer_start_once(led_timer, 1000000); // 1.0 сек
        } else {
            gpio_set_level(BLINK_GPIO, 1); // OFF
            led_phase_on = false;
            esp_timer_start_once(led_timer, 1000000); // 1.0 сек
        }
    }
}

void set_led_state(led_state_t new_state) 
{
    if (current_led_state == new_state) return;
    current_led_state = new_state;

    if (led_timer == NULL) {
        const esp_timer_create_args_t timer_args = {
            .callback = &led_timer_callback,
            .name = "status_led"
        };
        esp_timer_create(&timer_args, &led_timer);
    }

    // Останавливаем текущий отсчет перед сменой режима
    if (esp_timer_is_active(led_timer)) {
        esp_timer_stop(led_timer);
    }

    switch (new_state) {
        case LED_STATE_OFF:
            gpio_set_level(BLINK_GPIO, 1); // Выключен
            break;

        case LED_STATE_DATA_OK:
            gpio_set_level(BLINK_GPIO, 0); // Горит постоянно
            break;

        case LED_STATE_WIFI_ONLY:
        case LED_STATE_SERVER_REACH:
            led_phase_on = false;
            esp_timer_start_once(led_timer, 10000); // Мгновенный старт цикла (через 10 мс)
            break;
    }
}

// Функция записи ошибки в RAM
void log_server_error_to_ram(const char* msg) 
{
    time_t now;
    time(&now);
    
    error_log_ram[err_head].timestamp = (uint32_t)now;
    
    // Копируем текст ошибки, безопасно обрезая до 39 символов + нуль
    strncpy(error_log_ram[err_head].message, msg, ERR_MSG_LEN - 1);
    error_log_ram[err_head].message[ERR_MSG_LEN - 1] = '\0';
    
    // Двигаем голову кольца ошибок вперед
    err_head = (err_head + 1) % MAX_SERVER_ERRORS;
    
    if (err_count < MAX_SERVER_ERRORS) {
        err_count++;
    }
}
//Функция отправки ошибок
void send_server_errors(void) 
{
    if (err_count == 0) {
        send_ble_data("ERR_LOG|EMPTY");
        return;
    }

    // Выгружаем логи от самых старых к самым новым
    // Вычисляем индекс самой старой записи
    int start_idx = (err_head - err_count + MAX_SERVER_ERRORS) % MAX_SERVER_ERRORS;
    
    for (int i = 0; i < err_count; i++) {
        int idx = (start_idx + i) % MAX_SERVER_ERRORS;
        
        char ble_err_packet[128];
        // Префикс LOG_ERR|Время_ошибки|Текст
        snprintf(ble_err_packet, sizeof(ble_err_packet), "LOG_ERR|%lu|%s", 
                 error_log_ram[idx].timestamp, error_log_ram[idx].message);
        
        send_ble_data(ble_err_packet);
        vTaskDelay(pdMS_TO_TICKS(15)); // Микро-пауза для стабильности BLE
    }
}

#define NVS_STORAGE_NAMESPACE "storage"

void save_log_interval_to_nvs(uint32_t interval) 
{
    nvs_handle_t my_handle;
    esp_err_t err;

    // Открываем NVS пространство имен "storage" в режиме чтения/записи
    err = nvs_open(NVS_STORAGE_NAMESPACE, NVS_READWRITE, &my_handle);
    if (err == ESP_OK) {
        // Записываем наше 32-битное число под ключом "log_int"
        err = nvs_set_u32(my_handle, "log_int", interval);
        if (err == ESP_OK) {
            // Фиксируем изменения на флешке
            nvs_commit(my_handle);
            ESP_LOGI("NVS", "Interval %u saved successfully", interval);
        }
        nvs_close(my_handle);
    } else {
        ESP_LOGE("NVS", "Error opening NVS handle!");
    }
}

uint32_t read_log_interval_from_nvs(void) 
{
    nvs_handle_t my_handle;
    esp_err_t err;
    uint32_t interval = 300; // Значение по умолчанию (5 минут), если в NVS пусто

    err = nvs_open(NVS_STORAGE_NAMESPACE, NVS_READONLY, &my_handle);
    if (err == ESP_OK) {
        // Пробуем прочитать значение
        err = nvs_get_u32(my_handle, "log_int", &interval);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW("NVS", "Interval not found, using default 300s");
        } else {
            ESP_LOGI("NVS", "Logging interval set to %lus", interval);
		}
        nvs_close(my_handle);
    }
    return interval;
}

void configure_led(void)
{
    gpio_reset_pin(BLINK_GPIO);
    /* Set the GPIO as a push/pull output */
    gpio_set_direction(BLINK_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(BLINK_GPIO, 1);
}

#define TEMPERATURE_RESOLUTION		0.0625 
float temperature_calc(uint8_t *data)
{
	return ((int8_t)data[0]) + (data[1]>>4)*TEMPERATURE_RESOLUTION;
}

float get_kty81_210_temp(int in_volt)
{
    const float VCC = 3.3;
    const float R_PULLUP = 2000.0;
    
    // 1. Находим текущее сопротивление датчика
    //float voltage = (adc_raw * VCC) / 4080.0;
    float voltage = (float)in_volt/1000;
    // Схема: VCC -> R_PULLUP -> [ADC] -> KTY -> GND
    float r_kty = (voltage * R_PULLUP) / (VCC - voltage);

    // 2. Линейная аппроксимация (R = m*T + c)
    // По даташиту: 25°C = 2000 Ом, 100°C = 3392 Ом.
    // Наклон (m) ≈ 18.56 Ом/°C
    float temp = (r_kty - R_PULLUP) / 18.56 + 25.0;
    //float temp = R_PULLUP * voltage/(VCC*18.56 - voltage*18.56) - 1536/18.56;
    return temp;
}


#define SEND_PERIOD 1000*1	//Период передачи показаний
#define ADC_PERIOD 10			//Период измерения
void sensorsTask(void *pvParameters)
{
	float luminosity=0;
	float temp=0;
	uint8_t temperature[2];

//	sensors_init();
	config_MCP9800(); // Датчик температуры
	
	// CHip temperature sensor init
	temperature_sensor_handle_t temp_handle = NULL;
	temperature_sensor_config_t temp_sensor_config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(0, 50);
	ESP_ERROR_CHECK(temperature_sensor_install(&temp_sensor_config, &temp_handle));

	// Аналоговые датчики
	adc_config();
	// Переменная для хранения предыдущего значения
	static int filtered_value1;
	adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN0, &filtered_value1); //Начальное значение 
	static int filtered_value2;
	adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN0, &filtered_value2); //Начальное значение 
	const int coeff = 64; // Коэффициент фильтрации
	int send_count=0; // Send sensors to flutter period
    while (1) {
        if (do_calibration1_chan0) {

			int raw_value;
			int voltage;
			adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN0, &raw_value);

			// Применяем фильтр: y = (y * (k-1) + x) / k 
			filtered_value1 = (filtered_value1 * (coeff - 1) + raw_value) / coeff;

            ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_chan0_handle, filtered_value1, &voltage));

			luminosity = pow(10,((float)voltage-253.0)/390); // 10**((V-Vdark)/S) V,Vdark[mV], S [V/decade] 
        }
        if (do_calibration1_chan1) {
			int raw_value;
			int voltage;
			adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN1, &raw_value);
			filtered_value2 = (filtered_value2 * (coeff - 1) + raw_value) / coeff;
            adc_cali_raw_to_voltage(adc1_cali_chan1_handle, filtered_value2, &voltage);
			temp = get_kty81_210_temp(voltage);
			//ESP_LOGI("ADC", "ADC%d Channel[%d] Raw Data: %d", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN1, filtered_value2);
            //ESP_LOGI("ADC", "ADC%d Channel[%d] Cali Voltage: %d mV", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN1, voltage);
        }
			
		// Цикл отправки данных(медленный) (TRANSMIT_PERIOD) 
		if (send_count >= SEND_PERIOD/ADC_PERIOD){
			i2c_register_read(MCP9800_handle, MCP9800_TEMPERATURE_REG, temperature, 2);
			sensor_data_t val;
			val.f = temperature_calc(temperature);
			sensor_set_value(1, VAL_TYPE_FLOAT, "t", "MCP9800", val);
		
			// Enable temperature sensor
			ESP_ERROR_CHECK(temperature_sensor_enable(temp_handle));
			// Get converted sensor data
			ESP_ERROR_CHECK(temperature_sensor_get_celsius(temp_handle, &val.f));
			sensor_set_value(2, VAL_TYPE_FLOAT, "t", "ESP32C3_temp", val);
			// Disable the temperature sensor if it is not needed and save the power
			ESP_ERROR_CHECK(temperature_sensor_disable(temp_handle));

			val.f = temp;
			sensor_set_value(3, VAL_TYPE_FLOAT, "t", "KTY81_210", val);
			val.f = luminosity;
			sensor_set_value(4, VAL_TYPE_FLOAT, "l", "APDS-9007", val);
			send_count=0;

			send_sensors_values();
		}
		send_count++;

        //vTaskDelay(pdMS_TO_TICKS(1000));
        vTaskDelay(pdMS_TO_TICKS(ADC_PERIOD));
    }
}

// 1. Таймер логирования (5 минут)
void timer_logging_cb(void* arg) 
{
    time_t now;
    time(&now);
    if (now > 1767225600) { // После 2026 года
        flash_log_all_sensors((uint32_t)now);

		save_last_send_time(now); // Save last write time
		
        ESP_LOGI("TIMER", "Periodic log saved to flash");
    }
}

// 2. Таймер отправки (1 минута)
void timer_sending_cb(void* arg) 
{
    // Просто даем пинок задаче отправки (или вызываем функцию)
    // Но лучше уведомлять задачу, чтобы не делать тяжелый сетевой код в колбэке таймера
    xTaskNotifyGive(tcptask); 
}

#define NARODMON_SEND_PERIOD 60 // Period between narodmon sends(second)
void start_timers() 
{
    timer_logging_cb(NULL); // Сразу пишем на флешку
    timer_sending_cb(NULL); // Сразу пинаем отправку в Народмон

	//Запускаем периодику
    const esp_timer_create_args_t log_timer_args = { .callback = &timer_logging_cb, .name = "log_timer" };
    const esp_timer_create_args_t send_timer_args = { .callback = &timer_sending_cb, .name = "send_timer" };

    esp_timer_create(&log_timer_args, &log_timer);
    esp_timer_create(&send_timer_args, &send_timer);

    esp_timer_start_periodic(log_timer, log_interval_sec  * 1000000); // 5 минут в мкс
    esp_timer_start_periodic(send_timer, NARODMON_SEND_PERIOD * 1000000);  // 1 минута в мкс
}


void after_success()
{
//    ESP_LOGI(TCP_TAG, "Narodmon: Success! Syncing state...");

    // 1. Фиксируем сдвиг хвоста
    // get_narodmon_string уже сдвинула current_tail_addr в ОЗУ в процессе сборки
	save_tail_to_eeprom(current_tail_addr);

    // 2. Обновляем время последней УДАЧНОЙ синхронизации в SRAM часов
    // Это нам пригодится, чтобы понимать, как долго мы без связи
//    time_t now;
//    time(&now);
//    mcp_write_bytes(MCP79410_RTC_RAM_ADDR, 0x20, (uint8_t*)&now, 4);
	set_led_state(LED_STATE_DATA_OK); // Горит постоянно
}

void after_failure()
{
    ESP_LOGE(TCP_TAG, "Failure sending to server.");

    // 1. Откатываем хвост (не подтверждаем отправку из флешки)
    current_tail_addr = read_tail_from_eeprom();

//save_tail_to_eeprom(current_tail_addr);
	// Если Wi-Fi всё ещё подключен, показываем, что связь с роутером есть, а с сервером — нет:
	if (is_wifi_connected) { 
	set_led_state(LED_STATE_WIFI_ONLY);
	} else {
	set_led_state(LED_STATE_OFF);
	}
}

#define HOST_IP_ADDR  "narodmon.ru" //"192.168.43.105" //"narodmon.ru"
#define PORT 8283			// narodmon.com TCP-port address

void tcp_clientTask(void *pvParameters)
{
    configure_led();
	init_flash_logger();
	log_interval_sec = read_log_interval_from_nvs();
	gl_last_send_time = load_last_send_time(); //Load last sending time
	printf("Last sending time from after reset ESP32 is %d\n", (int)gl_last_send_time);

	time_t now;
	time(&now);
	printf("Time NOW: %d\n", (int)now);
	printf("Time of last send: %d\n", (int)gl_last_send_time);
	int time_to_wait=0;
	if (now-gl_last_send_time<0 || gl_last_send_time==0) //Последняя передача в будущем или мы считали 0
		time_to_wait = log_interval_sec;
	else if (now-gl_last_send_time < log_interval_sec)  //Валидные данные(наверное))
		time_to_wait = log_interval_sec - (now - gl_last_send_time); // ms
	if (time_to_wait<0)
		time_to_wait = log_interval_sec;
	printf("Time to wait : %d second\n", time_to_wait);
	vTaskDelay(pdMS_TO_TICKS(time_to_wait*1000)); //
	start_timers();
		
    char rx_buffer[128];
    int addr_family = 0;
    int ip_protocol = 0;

	int sock=-1;
    while (1) {
		ulTaskNotifyTake(true, portMAX_DELAY); // Wait for time syncing
		time(&now);
		printf("Time NOW: %d\n", (int)now);

		// ПРОВЕРКА: А нужно ли нам вообще в сеть?
		if (current_tail_addr == current_head_addr) {
			//ESP_LOGI(TCP_TAG, "No new data on flash. Skipping network session.");
			continue; // Возвращаемся в начало цикла и спим дальше
		}

		struct hostent *hp = gethostbyname(HOST_IP_ADDR);
		if (hp == NULL) {
			ESP_LOGE(TCP_TAG, "DNS lookup failed");
			after_failure();
			continue;
		}
		char *host_ip = inet_ntoa(*(struct in_addr *)hp->h_addr_list[0]);

        struct sockaddr_in dest_addr;
        inet_pton(AF_INET, host_ip, &dest_addr.sin_addr);
        dest_addr.sin_family = AF_INET;
        dest_addr.sin_port = htons(PORT);
        addr_family = AF_INET;
        ip_protocol = IPPROTO_IP;

        if (sock != -1) {
            ESP_LOGE(TCP_TAG, "Shutting down socket and restarting...");
            shutdown(sock, 0);
            close(sock);
        }
		sock =  socket(addr_family, SOCK_STREAM, ip_protocol);
        if (sock < 0) {
            ESP_LOGE(TCP_TAG, "Unable to create socket: errno %d", errno);
			after_failure();
            continue;
        }
        ESP_LOGI(TCP_TAG, "Socket created, connecting to %s:%d", host_ip, PORT);

        int err = connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
        if (err != 0) {
            ESP_LOGE(TCP_TAG, "Socket unable to connect: errno %d", errno);
			after_failure();
            continue;
        }
        ESP_LOGI(TCP_TAG, "Successfully connected");

		char  data[4096]; //Max length tcp buffer of narodmon server
		get_narodmon_string(data, sizeof(data)); 
		printf(data);
		ESP_LOGI(TCP_TAG, "Data length = %d\n",strlen(data));

	// Send to server
			err = send(sock, data, strlen(data), 0);
            if (err < 0) {
                ESP_LOGE(TCP_TAG, "Error occurred during sending: errno %d", errno);
				after_failure();
				continue;
            }

			struct timeval tv;
			tv.tv_sec = 10; // 10 секунд ждать ответа
			tv.tv_usec = 0;
			setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

            int len = recv(sock, rx_buffer, sizeof(rx_buffer) - 1, 0);
            // Error occurred during receiving
            if (len < 0) {
                ESP_LOGE(TCP_TAG, "recv failed: errno %d", errno);
				after_failure();
				continue;
            }
            // Data received
            else {
                rx_buffer[len] = 0; // Null-terminate whatever we received and treat like a string
                ESP_LOGI(TCP_TAG, "Answer: %s", rx_buffer);
				if (strncmp(rx_buffer,"OK",2)==0) {
					after_success();
				} else {
					// СЕРВЕР ОТВЕТИЛ ОШИБКОЙ! 
					// Формируем пакет для BLE-лога: ERR|текст_ошибки
					log_server_error_to_ram(rx_buffer); // Запоминаем ошибку в ОЗУ платы
					// Отправляем ошибку в телефон, чтобы пользователь её увидел
					char ble_err_str[160];
					snprintf(ble_err_str, sizeof(ble_err_str), "ERR|%s", rx_buffer);
					send_ble_data(ble_err_str);

					// Buzzer signal add needed

					save_tail_to_eeprom(current_tail_addr); 
					ESP_LOGW(TCP_TAG, "Tail moved forward to skip problematic packet.");
					if(strstr(rx_buffer, "TIME")!=NULL && strstr(rx_buffer,"> NOW") != NULL) {
					} else if (strstr(rx_buffer, "INTERVAL")!=NULL ) {
					} else {
					}
				}
				
            }
			ESP_LOGI(TCP_TAG, "----------");
    }
}

#define TIME_SYNC_FROM_RTC 1000*60*10 //10 minutes
#define TIME_SEND_TO_APP 1000*1 // 1 second
void timeTask(void *pvParameters)
{
	bool tcp_notify_given=false; //Эта переменная нужна, чтобы задача не надоедала уведомлениями
	int count=TIME_SYNC_FROM_RTC/TIME_SEND_TO_APP;
	while(1){
		if (count >= TIME_SYNC_FROM_RTC/TIME_SEND_TO_APP){
			rtc_to_system_time(); // Синхронизируем с внутренними часами 
			count=0;
		}
		
		time_t now;
		time(&now);
		char payload[35];
		char timestr[20];
		struct tm timeinfo;
		localtime_r(&now, &timeinfo);
		if (timeinfo.tm_year > 2025-1900) {
			if (tcp_notify_given==false){
//				xTaskNotifyGive(tcptask);
				tcp_notify_given=true;
			}
			//Time
			strftime(timestr, sizeof(timestr), "%H:%M:%S", &timeinfo);
			snprintf(payload, sizeof(payload), "Time:%s", timestr);
			send_ble_data(payload);
			//Date
			strftime(timestr, sizeof(timestr), "%d - %m - %Y", &timeinfo);
			snprintf(payload, sizeof(payload), "Date:%s", timestr);
			send_ble_data(payload);
		}
		else {
			snprintf(payload, sizeof(payload), "Time_sync_sntp:Not sync");
			send_ble_data(payload);
			ESP_LOGI("Time", "Resync time");
			resync_time();
		}
		vTaskDelay(pdMS_TO_TICKS(TIME_SEND_TO_APP));
		count++;
	}
}

void test(void *pvParameters)
{
	int i=0;
	while(1){
		vTaskDelay(pdMS_TO_TICKS(1000));
		i+=4;
	}
}

void history_export_task(void *pvParameters) 
{
    while (1) {
        // Задача спит и ждет уведомления (бинарного семафора) от FreeRTOS
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        
        ESP_LOGI("HIST_TASK", "Starting long history dump from dedicated task...");
        
        // Теперь эта тяжелая функция работает в своем собственном потоке!
        dump_history_all(gl_unsent); 
        
        ESP_LOGI("HIST_TASK", "History dump finished, going to sleep.");
    }
}

void check_server_reachability_task(void *pvParameters) 
{
    // 1. Сначала ставим индикацию "Есть только Wi-Fi"
    set_led_state(LED_STATE_WIFI_ONLY);

    // 2. Пробуем резолвить и открыть TCP-сокет до narodmon.ru:8283
    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
    struct addrinfo *res = NULL;

    if (getaddrinfo("narodmon.ru", "8283", &hints, &res) == 0 && res != NULL) {
        int sock = socket(res->ai_family, res->ai_socktype, 0);
        if (sock >= 0) {
            // Ставим таймаут на подключение 3 секунды
            struct timeval timeout = { .tv_sec = 3, .tv_usec = 0 };
            setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

            if (connect(sock, res->ai_addr, res->ai_addrlen) == 0) {
                // Сервер ответил! Если данные еще не ушли (статус не DATA_OK), ставим мигание 1с/1с
                if (current_led_state == LED_STATE_WIFI_ONLY) {
                    set_led_state(LED_STATE_SERVER_REACH);
                }
            }
            close(sock);
        }
        freeaddrinfo(res);
    }

    // Задача выполнила свою работу и сама удаляется, возвращая стек в Heap
    vTaskDelete(NULL);
}


