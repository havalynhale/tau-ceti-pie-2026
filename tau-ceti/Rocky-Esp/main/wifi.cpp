// phone remote, join wifi "Rocky" and open http://192.168.4.1
// each button js sends the same key u would type in serial
// if the phone stops pinging it sends s so rocky stops walking
#include "wifi.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_http_server.h"

static const char *TAG = "wifi";
static const char *WIFI_SSID = "Rocky";
static const char *WIFI_PASS = "rockyrocky"; // has to be 8+ characters
static const int64_t REMOTE_TIMEOUT_MS = 3000;

static QueueHandle_t keys = nullptr;
static volatile int64_t lastPingMs = 0;
static volatile bool armed = false; // true once a phone is connected

static int64_t nowMs() { return esp_timer_get_time() / 1000; }

static void push(uint8_t c)
{
    if (keys)
        xQueueSend(keys, &c, 0);
}

bool remote_read(uint8_t *c)
{
    return keys && xQueueReceive(keys, c, 0) == pdTRUE;
}

static const char PAGE[] = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Rocky</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;padding:12px;background:#111;color:#eee;text-align:center;user-select:none}
h1{margin:4px 0 2px;font-size:22px}#st{font-size:14px;margin-bottom:10px;color:#8c8}
.g{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:420px;margin:0 auto 12px}
button{font-size:18px;padding:18px 4px;border:0;border-radius:10px;background:#333;color:#eee;touch-action:manipulation}
button:active{background:#666}.go{background:#245}.stop{background:#a60}.x{background:#c22;font-size:24px;padding:26px;width:100%;max-width:420px}
.e{visibility:hidden}
</style></head><body>
<h1>Rocky</h1><div id="st">connecting...</div>
<div class="g">
<button data-k="p">Rest pose<br><small>(from limp)</small></button><button data-k="g">Stand</button><button data-k="r">Crouch</button>
<button data-k="k">Set level<br><small>(is level now)</small></button><button data-k="l">Auto-level</button><button data-k="i">IMU check</button>
</div>
<div class="g">
<button class="go" data-k="q">&#8630; Turn L</button><button class="go" data-k="w">&#9650; Forward</button><button class="go" data-k="e">Turn R &#8631;</button>
<button class="go" data-k="a">&#9664; Left</button><button class="stop" data-k="s">STOP</button><button class="go" data-k="d">Right &#9654;</button>
<button data-k="-">Slower</button><button class="go" data-k="b">&#9660; Back</button><button data-k="+">Faster</button>
<button data-k="[">Shorter<br><small>steps</small></button><div></div><button data-k="]">Longer<br><small>steps</small></button>
</div>
<div class="g">
<button data-k="1">Wiggle</button><button data-k="4">Circle</button><button class="go" data-k="5">Dance</button>
</div>
<button class="x" data-k="x">RELAX (limp)</button>
<script>
const st=document.getElementById('st');
function send(k){fetch('/cmd?k='+k.charCodeAt(0)).catch(()=>{st.textContent='NO CONNECTION';st.style.color='#f66';});}
document.querySelectorAll('button[data-k]').forEach(b=>b.addEventListener('click',()=>send(b.dataset.k)));
setInterval(()=>fetch('/ping').then(()=>{st.textContent='connected';st.style.color='#8c8';})
 .catch(()=>{st.textContent='NO CONNECTION';st.style.color='#f66';}),1000);
</script></body></html>)HTML";

static esp_err_t pageGet(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, PAGE, sizeof(PAGE) - 1);
}

static esp_err_t pingGet(httpd_req_t *req)
{
    lastPingMs = nowMs();
    armed = true;
    return httpd_resp_sendstr(req, "ok");
}

static esp_err_t cmdGet(httpd_req_t *req)
{
    char q[32], v[8];
    int k = -1;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK && httpd_query_key_value(q, "k", v, sizeof(v)) == ESP_OK)
        k = atoi(v);
    lastPingMs = nowMs();
    armed = true;
    if (k > ' ' && k <= '~')
    {
        push((uint8_t)k);
        if (k != 'x') // x doesnt need enter
            push('\n');
    }
    return httpd_resp_sendstr(req, "ok");
}

// lost the phone so stop
static void watchdogTask(void *)
{
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (armed && nowMs() - lastPingMs > REMOTE_TIMEOUT_MS)
        {
            armed = false;
            ESP_LOGW(TAG, "Lost the phone: stopping.");
            push('s');
            push('\n');
        }
    }
}

static void addUri(httpd_handle_t s, const char *uri, esp_err_t (*h)(httpd_req_t *))
{
    httpd_uri_t u = {};
    u.uri = uri;
    u.method = HTTP_GET;
    u.handler = h;
    httpd_register_uri_handler(s, &u);
}

void wifi_start()
{
    keys = xQueueCreate(64, 1);

    esp_err_t r = nvs_flash_init(); // wifi needs this
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        r = nvs_flash_init();
    }
    // no ESP_ERROR_CHECK here so bad wifi doesnt keep rebooting it
    if (r != ESP_OK || esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK)
    {
        ESP_LOGE(TAG, "WiFi setup failed: serial only.");
        return;
    }
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "WiFi init failed: serial only.");
        return;
    }
    wifi_config_t wc = {};
    strncpy((char *)wc.ap.ssid, WIFI_SSID, sizeof(wc.ap.ssid));
    wc.ap.ssid_len = strlen(WIFI_SSID);
    strncpy((char *)wc.ap.password, WIFI_PASS, sizeof(wc.ap.password));
    wc.ap.channel = 1;
    wc.ap.max_connection = 2;
    wc.ap.authmode = WIFI_AUTH_WPA2_PSK;
    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK || esp_wifi_set_config(WIFI_IF_AP, &wc) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "WiFi start failed: serial only.");
        return;
    }

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = nullptr;
    if (httpd_start(&server, &hc) != ESP_OK)
    {
        ESP_LOGE(TAG, "Web server failed: serial only.");
        return;
    }
    addUri(server, "/", pageGet);
    addUri(server, "/cmd", cmdGet);
    addUri(server, "/ping", pingGet);
    xTaskCreate(watchdogTask, "remote_wd", 2048, nullptr, 5, nullptr);

    printf("WiFi: join \"%s\" (password %s), open http://192.168.4.1\n", WIFI_SSID, WIFI_PASS);
}
