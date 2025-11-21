// ...existing code...
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "esp_system.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "protocol_examples_common.h"
#include "esp_http_server.h"
#include "driver/ledc.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_timer.h"
#include "driver/gpio.h"

#define PWM_GPIO 12
#define PWM_GPIO2 14
#define PWM_FREQ 50
#define PWM_RESOLUTION 10
#define PWM_MAX_DUTY ((1 << PWM_RESOLUTION) - 1)
#define PWM_PERIOD_MS (1000.0f / (float)PWM_FREQ)

/* 同步信号引脚（连接大华相机同步输出） */
#define SYNC_GPIO 4
#define SYNC_INTR_TYPE GPIO_INTR_POSEDGE

static const char *TAG = "rest_server";
static SemaphoreHandle_t s_status_mutex = NULL;

/* 用于 camera sync 的 binary semaphore */
static SemaphoreHandle_t s_sync_sem = NULL;

typedef struct {
    int angle;               // 通道0: 角度 (0-180)
    int pwm_duty0;           // 通道0 占空比 (用于舵机)
    float pulse_ms0;         // 通道0 脉宽(ms)

    int pwm_duty1;           // 通道1 占空比 (功率，内部为原始占空比 0..PWM_MAX_DUTY)
    float pulse_ms1;         // 通道1 脉宽(ms)
    float pwm1_duration_ms;  // 通道1 剩余/设置的持续时间(ms)，用于状态显示
} device_status_t;

static device_status_t s_device_status = {
    .angle = 90,
    .pwm_duty0 = ((90 * 102) / 180) + 26,
    .pulse_ms0 = (((float)(((90 * 102) / 180) + 26)) / (float)PWM_MAX_DUTY) * PWM_PERIOD_MS,
    .pwm_duty1 = 0,
    .pulse_ms1 = 0.0f,
    .pwm1_duration_ms = 0.0f
};

/* helper: duty <-> percent */
static inline int duty_to_percent(int duty)
{
    return (int)llround(((double)duty) * 100.0 / (double)PWM_MAX_DUTY);
}
static inline int percent_to_duty(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    return (int)llround(((double)percent) * (double)PWM_MAX_DUTY / 100.0);
}

/* 单次定时器用于通道1 停止输出 */
static esp_timer_handle_t s_pwm1_timer = NULL;

/* PWM 初始化 */
static void pwm_init(void)
{
    ledc_timer_config_t timer_conf = {
        .duty_resolution = PWM_RESOLUTION,
        .freq_hz = PWM_FREQ,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_conf));

    ledc_channel_config_t ch0 = {
        .channel = LEDC_CHANNEL_0,
        .gpio_num = PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_0,
        .duty = s_device_status.pwm_duty0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch0));

    ledc_channel_config_t ch1 = {
        .channel = LEDC_CHANNEL_1,
        .gpio_num = PWM_GPIO2,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_0,
        .duty = s_device_status.pwm_duty1
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ch1));

    ESP_LOGI(TAG, "PWM init gpio%d gpio%d freq %dHz period %.2fms", PWM_GPIO, PWM_GPIO2, PWM_FREQ, PWM_PERIOD_MS);
}

/* 清理并删除通道1 的定时器（如果存在） */
static void cleanup_pwm1_timer(void)
{
    if (s_pwm1_timer) {
        esp_timer_stop(s_pwm1_timer);
        esp_timer_delete(s_pwm1_timer);
        s_pwm1_timer = NULL;
    }
}

/* 定时器回调：停止通道1 输出并清除持续时间字段 */
static void pwm1_timer_cb(void *arg)
{
    (void)arg;
    if (s_pwm1_timer) {
        esp_timer_delete(s_pwm1_timer);
        s_pwm1_timer = NULL;
    }

    if (xSemaphoreTake(s_status_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        s_device_status.pwm_duty1 = 0;
        s_device_status.pulse_ms1 = 0.0f;
        s_device_status.pwm1_duration_ms = 0.0f;

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

        ESP_LOGI(TAG, "angle=%d,power=%d%%,time_ms=%.0f",
                 s_device_status.angle, duty_to_percent(s_device_status.pwm_duty1), s_device_status.pwm1_duration_ms);

        xSemaphoreGive(s_status_mutex);
    } else {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        ESP_LOGI(TAG, "angle=_,power=0%%,time_ms=0 (timer_expired,no_mutex)");
    }
}

/* 启动一次性定时器以在 duration_ms 后停止通道1 */
static esp_err_t start_pwm1_timer_once(uint64_t duration_ms)
{
    cleanup_pwm1_timer();
    if (duration_ms == 0) return ESP_OK;

    esp_timer_create_args_t args = {
        .callback = &pwm1_timer_cb,
        .arg = NULL,
        .name = "pwm1_stop_timer"
    };
    esp_err_t err = esp_timer_create(&args, &s_pwm1_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "timer create failed %d", err);
        s_pwm1_timer = NULL;
        return err;
    }
    return esp_timer_start_once(s_pwm1_timer, duration_ms * 1000ULL);
}

/* Camera sync ISR（快速） */
static void IRAM_ATTR sync_isr_handler(void* arg)
{
    (void)arg;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (s_sync_sem) {
        xSemaphoreGiveFromISR(s_sync_sem, &xHigherPriorityTaskWoken);
    }
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

/* sync task：收到同步信号后应用/恢复硬件状态并在需要时重启定时器 */
static void sync_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (xSemaphoreTake(s_sync_sem, portMAX_DELAY) == pdTRUE) {
            // 尝试获取状态 mutex，若失败则仍尽量切硬件
            if (xSemaphoreTake(s_status_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                // 重新应用当前保存的输出状态
                ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, s_device_status.pwm_duty0);
                ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
                ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, s_device_status.pwm_duty1);
                ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

                if (s_device_status.pwm1_duration_ms > 0.0f) {
                    // 重启一次性定时器（以当前设置的持续时间）
                    start_pwm1_timer_once((uint64_t)llround(s_device_status.pwm1_duration_ms));
                }

                ESP_LOGI(TAG, "sync_trig: angle=%d,power=%d%%,time_ms=%.0f",
                         s_device_status.angle, duty_to_percent(s_device_status.pwm_duty1), s_device_status.pwm1_duration_ms);

                xSemaphoreGive(s_status_mutex);
            } else {
                // 没有 mutex 时也尝试应用硬件状态
                ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, s_device_status.pwm_duty0);
                ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
                ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, s_device_status.pwm_duty1);
                ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
                if (s_device_status.pwm1_duration_ms > 0.0f) {
                    start_pwm1_timer_once((uint64_t)llround(s_device_status.pwm1_duration_ms));
                }
                ESP_LOGI(TAG, "sync_trig (no_mutex)");
            }
        }
    }
}

/* 简洁 JSON 错误 */
static esp_err_t send_json_error(httpd_req_t *req, int http_code, const char *msg)
{
    char buf[128];
    snprintf(buf, sizeof(buf), "{\"error\":\"%s\"}", msg);
    char status_line[32];
    snprintf(status_line, sizeof(status_line), "%d %s", http_code,
             (http_code == 400) ? "Bad Request" : (http_code == 404) ? "Not Found" : "Error");
    httpd_resp_set_status(req, status_line);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, strlen(buf));
    return ESP_OK;
}

/* GET /status - 只返回 angle/power/time_ms 三项（精简） */
static esp_err_t get_status_handler(httpd_req_t *req)
{
    char resp[256];
    if (xSemaphoreTake(s_status_mutex, portMAX_DELAY) != pdTRUE) {
        return send_json_error(req, 500, "mutex");
    }
    int power_percent = duty_to_percent(s_device_status.pwm_duty1);
    snprintf(resp, sizeof(resp),
             "{\"angle\":%d,\"power\":%d,\"time_ms\":%.0f}",
             s_device_status.angle, power_percent, s_device_status.pwm1_duration_ms);
    xSemaphoreGive(s_status_mutex);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, strlen(resp));
    return ESP_OK;
}

/* 简单页面：三个输入（角度 / 功率 / 时间），一个 Apply 按钮 */
static const char index_html[] =
    "<!doctype html>\n"
    "<html>\n"
    "<head><meta charset=\"utf-8\"><title>角度/功率/时间 控制</title></head>\n"
    "<body>\n"
    "<h3>控制面板</h3>\n"
    "<div>角度 (0-180): <input id=\"angle\" type=\"number\" min=\"0\" max=\"180\" placeholder=\"请填写数字\"></div>\n"
    "<div>功率 (%) (0-100): <input id=\"power\" type=\"number\" min=\"0\" max=\"100\" placeholder=\"请填写数字\"></div>\n"
    "<div>时间 (ms, 0=永久): <input id=\"time\" type=\"number\" min=\"0\" placeholder=\"请填写数字\"></div>\n"
    "<button onclick=\"applyAll()\">Apply</button>\n"
    "<pre id=\"status\">loading...</pre>\n"
    "<script>\n"
    "async function fetchStatus(){ try{ let r=await fetch('/status'); document.getElementById('status').textContent = await r.text(); }catch(e){document.getElementById('status').textContent='Error:'+e} }\n"
    "async function applyAll(){\n"
    "  const a=document.getElementById('angle').value;\n"
    "  const p=document.getElementById('power').value;\n  const t=document.getElementById('time').value;\n"
    "  const body={};\n"
    "  if(a!=='') body.angle = Number(a);\n"
    "  if(p!=='') body.power = Number(p); // percent 0-100\n"
    "  if(t!=='') body.time_ms = Number(t);\n"
    "  if(Object.keys(body).length===0) { alert('至少填写一个字段'); return; }\n"
    "  const r = await fetch('/control',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});\n"
    "  const txt = await r.text(); document.getElementById('status').textContent = txt;\n"
    "}\n"
    "fetchStatus(); setInterval(fetchStatus,2000);\n"
    "</script>\n"
    "</body>\n"
    "</html>\n";

/* 页面响应 */
static esp_err_t index_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, index_html, strlen(index_html));
    return ESP_OK;
}

/* POST /control - 接受 JSON 或表单，键名：angle, power(百分比), time_ms
   返回 JSON 只含 angle/power/time_ms 三项（未提交的字段为 null） */
static esp_err_t control_handler(httpd_req_t *req)
{
    int content_len = req->content_len;
    if (content_len <= 0) {
        return send_json_error(req, 400, "Empty body");
    }
    if (content_len > 4096) return send_json_error(req, 400, "Payload too large");

    char *buf = malloc(content_len + 1);
    if (!buf) return send_json_error(req, 500, "malloc");
    int received = 0;
    while (received < content_len) {
        int r = httpd_req_recv(req, buf + received, content_len - received);
        if (r <= 0) { free(buf); return send_json_error(req, 400, "recv"); }
        received += r;
    }
    buf[received] = '\0';

    bool has_angle = false, has_power = false, has_time = false;
    int angle_in = 0, power_in = 0; // power_in interpreted as percentage 0-100
    double time_ms = 0.0;

    char content_type[64] = {0};
    httpd_req_get_hdr_value_str(req, "Content-Type", content_type, sizeof(content_type));
    if (buf[0] == '{' || (content_type[0] && strstr(content_type, "application/json") != NULL)) {
        cJSON *root = cJSON_Parse(buf);
        if (!root) { free(buf); return send_json_error(req, 400, "Invalid JSON"); }
        cJSON *ja = cJSON_GetObjectItemCaseSensitive(root, "angle");
        cJSON *jp = cJSON_GetObjectItemCaseSensitive(root, "power");
        cJSON *jt = cJSON_GetObjectItemCaseSensitive(root, "time_ms");
        if (cJSON_IsNumber(ja)) { has_angle = true; angle_in = ja->valueint; }
        if (cJSON_IsNumber(jp)) { has_power = true; power_in = jp->valueint; } // percent
        if (cJSON_IsNumber(jt)) { has_time = true; time_ms = jt->valuedouble; }
        cJSON_Delete(root);
    } else {
        char tmp[64];
        if (httpd_query_key_value(buf, "angle", tmp, sizeof(tmp)) == ESP_OK) { has_angle = true; angle_in = atoi(tmp); }
        if (httpd_query_key_value(buf, "power", tmp, sizeof(tmp)) == ESP_OK) { has_power = true; power_in = atoi(tmp); } // percent
        if (httpd_query_key_value(buf, "time_ms", tmp, sizeof(tmp)) == ESP_OK) { has_time = true; time_ms = atof(tmp); }
    }
    free(buf);

    if (!has_angle && !has_power && !has_time) {
        return send_json_error(req, 400, "Missing parameters");
    }

    if (xSemaphoreTake(s_status_mutex, portMAX_DELAY) != pdTRUE) {
        return send_json_error(req, 500, "mutex");
    }

    // 处理角度 -> 通道0
    if (has_angle) {
        int applied_angle = angle_in;
        if (applied_angle < 0) applied_angle = 0;
        if (applied_angle > 180) applied_angle = 180;
        int servo_duty = (applied_angle * 102) / 180 + 26;
        if (servo_duty < 0) servo_duty = 0;
        if (servo_duty > PWM_MAX_DUTY) servo_duty = PWM_MAX_DUTY;

        s_device_status.angle = applied_angle;
        s_device_status.pwm_duty0 = servo_duty;
        s_device_status.pulse_ms0 = ((float)servo_duty / (float)PWM_MAX_DUTY) * PWM_PERIOD_MS;

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, servo_duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

    // 处理功率 -> 通道1 (输入为百分比 0-100)
    int applied_percent = 0;
    if (has_power) {
        applied_percent = power_in;
        if (applied_percent < 0) applied_percent = 0;
        if (applied_percent > 100) applied_percent = 100;

        int applied_duty = percent_to_duty(applied_percent);

        s_device_status.pwm_duty1 = applied_duty;
        s_device_status.pulse_ms1 = ((float)applied_duty / (float)PWM_MAX_DUTY) * PWM_PERIOD_MS;

        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, applied_duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    }

    // 处理时间 -> 通道1 持续时间（可以单独设置时间以停止已有输出）
    if (has_time) {
        if (time_ms <= 0.0) {
            // 0 表示永久：取消定时器
            s_device_status.pwm1_duration_ms = 0.0f;
            cleanup_pwm1_timer();
        } else {
            s_device_status.pwm1_duration_ms = (float)time_ms;
            // 定时器在 mutex 释放后启动，防止回调与 mutex 死锁
        }
    }

    // 构造响应：只返回 angle/power(time_ms) 三项（未提交则返回 null）
    cJSON *root = cJSON_CreateObject();
    if (has_angle) cJSON_AddNumberToObject(root, "angle", s_device_status.angle);
    else cJSON_AddNullToObject(root, "angle");
    if (has_power) {
        // 返回百分比
        cJSON_AddNumberToObject(root, "power", applied_percent);
    } else cJSON_AddNullToObject(root, "power");
    if (has_time) cJSON_AddNumberToObject(root, "time_ms", s_device_status.pwm1_duration_ms);
    else cJSON_AddNullToObject(root, "time_ms");

    // 精简日志：只输出这三项（若未提供则输出 null/当前值）
    if (has_angle || has_power || has_time) {
        int log_angle = has_angle ? s_device_status.angle : -1;
        int log_power = has_power ? applied_percent : -1; // percent for log
        float log_time = has_time ? s_device_status.pwm1_duration_ms : -1.0f;
        ESP_LOGI(TAG, "angle=%d,power=%d%%,time_ms=%.0f", log_angle, log_power, log_time);
    }

    xSemaphoreGive(s_status_mutex);

    // 启动/重启定时器（在释放 mutex 之后）
    if (has_time && time_ms > 0.0) {
        // 启动一次性定时器（ms）
        start_pwm1_timer_once((uint64_t)llround(time_ms));
    } else if (has_time && time_ms <= 0.0) {
        // 已处理 cleanup above
    }

    char *out = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, out, strlen(out));
    free(out);
    cJSON_Delete(root);

    return ESP_OK;
}

/* URI 注册 */
static const httpd_uri_t get_status = {
    .uri = "/status",
    .method = HTTP_GET,
    .handler = get_status_handler,
    .user_ctx = NULL
};
static const httpd_uri_t control = {
    .uri = "/control",
    .method = HTTP_POST,
    .handler = control_handler,
    .user_ctx = NULL
};
static const httpd_uri_t index_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = index_get_handler,
    .user_ctx = NULL
};

static httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_register_uri_handler(server, &get_status);
        httpd_register_uri_handler(server, &control);
        httpd_register_uri_handler(server, &index_uri);
        ESP_LOGI(TAG, "HTTP server started");
    } else {
        ESP_LOGE(TAG, "Failed to start HTTP server");
    }
    return server;
}

/* 网络事件处理（保持原逻辑） */
static void disconnect_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data)
{
    httpd_handle_t* server = (httpd_handle_t*) arg;
    if (server && *server) {
        httpd_stop(*server);
        *server = NULL;
        ESP_LOGI(TAG, "HTTP server stopped due to network down");
    }
}

static void connect_handler(void* arg, esp_event_base_t event_base,
                            int32_t event_id, void* event_data)
{
    httpd_handle_t* server = (httpd_handle_t*) arg;
    if (*server == NULL) {
        *server = start_webserver();
    }
}

/* app_main */
void app_main(void)
{
    static httpd_handle_t server = NULL;
    esp_err_t ret;

    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_status_mutex = xSemaphoreCreateMutex();
    if (!s_status_mutex) {
        ESP_LOGE(TAG, "create mutex failed");
        return;
    }

    /* 创建 camera sync semaphore 与任务 */
    s_sync_sem = xSemaphoreCreateBinary();
    if (!s_sync_sem) {
        ESP_LOGE(TAG, "create sync semaphore failed");
        // 继续，但没有 sync 功能
    } else {
        // 创建 sync 监听任务
        xTaskCreate(sync_task, "sync_task", 2048, NULL, 5, NULL);

        // 配置 SYNC_GPIO 为输入并使能中断
        gpio_config_t io_conf = {
            .intr_type = SYNC_INTR_TYPE,
            .mode = GPIO_MODE_INPUT,
            .pin_bit_mask = (1ULL << SYNC_GPIO),
            .pull_down_en = GPIO_PULLDOWN_ENABLE, // 若需要改为上拉，请调整此处
            .pull_up_en = GPIO_PULLUP_DISABLE
        };
        gpio_config(&io_conf);
        gpio_install_isr_service(0);
        gpio_isr_handler_add(SYNC_GPIO, sync_isr_handler, NULL);

        ESP_LOGI(TAG, "Camera sync on GPIO%d configured", SYNC_GPIO);
    }

    esp_log_level_set("*", ESP_LOG_INFO);
    esp_log_level_set(TAG, ESP_LOG_INFO);

    pwm_init();

    // 写入初始硬件状态
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, s_device_status.pwm_duty0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, s_device_status.pwm_duty1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

#ifdef IP_EVENT
  #ifdef IP_EVENT_GOT_IP
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_GOT_IP, &connect_handler, &server));
  #endif
  #ifdef IP_EVENT_ETH_GOT_IP
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &connect_handler, &server));
  #endif
  #ifdef IP_EVENT_STA_GOT_IP
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &connect_handler, &server));
  #endif
#endif

#ifdef ETH_EVENT
  #ifdef ETHERNET_EVENT_DISCONNECTED
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ETHERNET_EVENT_DISCONNECTED, &disconnect_handler, &server));
  #endif
  #ifdef ETHERNET_EVENT_CONNECTED
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ETHERNET_EVENT_CONNECTED, NULL, NULL));
  #endif
#endif

    ESP_ERROR_CHECK(example_connect());

    if (server == NULL) {
        server = start_webserver();
    }
}
// ...existing code...