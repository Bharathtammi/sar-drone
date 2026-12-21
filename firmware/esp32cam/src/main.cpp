// SAR drone camera: ESP32-CAM (AI-Thinker, OV2640) -> MJPEG stream over Wi-Fi.
//
// No detection runs on the ESP32: frames go straight from the sensor's JPEG encoder
// to the network, which is what makes the frame rate usable. Detection runs on the Pi.
//
//   http://<ip>:81/stream   MJPEG stream (read by the Pi with OpenCV)
//   http://<ip>/capture     single JPEG
//   http://<ip>/status      JSON: fps, frame size, rssi, uptime

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "secrets.h"

// ---- AI-Thinker ESP32-CAM pin map ----
#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_LED_PIN 4

static const framesize_t FRAME_SIZE = FRAMESIZE_SVGA;  // 800x600; try VGA if fps is low
static const int JPEG_QUALITY = 12;                     // 10 = better/bigger, 20 = worse/smaller

static volatile float g_fps = 0;
static httpd_handle_t g_stream_httpd = nullptr;
static httpd_handle_t g_ctrl_httpd = nullptr;

#define PART_BOUNDARY "123456789000000000000987654321"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;  c.pin_d1 = Y3_GPIO_NUM;  c.pin_d2 = Y4_GPIO_NUM;  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;  c.pin_d5 = Y7_GPIO_NUM;  c.pin_d6 = Y8_GPIO_NUM;  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAME_SIZE;
  c.jpeg_quality = JPEG_QUALITY;
  c.fb_count = 2;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // always send the newest frame, never a stale one

  if (!psramFound()) {
    Serial.println("WARNING: no PSRAM, falling back to VGA single buffer");
    c.frame_size = FRAMESIZE_VGA;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
  }
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("camera init failed: 0x%x\n", err);
    return false;
  }
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, 1);      // flip to match how the camera is mounted (adjust after first test)
  s->set_hmirror(s, 1);
  s->set_gain_ctrl(s, 1);
  s->set_exposure_ctrl(s, 1);
  s->set_whitebal(s, 1);
  s->set_lenc(s, 1);       // lens correction
  return true;
}

static esp_err_t streamHandler(httpd_req_t *req) {
  char part[64];
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  int64_t last = esp_timer_get_time();

  while (res == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("frame capture failed");
      res = ESP_FAIL;
      break;
    }
    size_t hlen = snprintf(part, sizeof(part), STREAM_PART, fb->len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);

    int64_t now = esp_timer_get_time();
    float inst = 1e6f / (float)(now - last);
    g_fps = g_fps == 0 ? inst : 0.9f * g_fps + 0.1f * inst;
    last = now;
  }
  return res;
}

static esp_err_t captureHandler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) return httpd_resp_send_500(req);
  httpd_resp_set_type(req, "image/jpeg");
  esp_err_t res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

static esp_err_t statusHandler(httpd_req_t *req) {
  char json[160];
  sensor_t *s = esp_camera_sensor_get();
  snprintf(json, sizeof(json),
           "{\"fps\":%.1f,\"framesize\":%d,\"quality\":%d,\"rssi\":%d,\"uptime_s\":%lu}",
           g_fps, s->status.framesize, s->status.quality, WiFi.RSSI(), millis() / 1000);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, strlen(json));
}

static void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  httpd_uri_t capture = {"/capture", HTTP_GET, captureHandler, nullptr};
  httpd_uri_t status = {"/status", HTTP_GET, statusHandler, nullptr};
  if (httpd_start(&g_ctrl_httpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(g_ctrl_httpd, &capture);
    httpd_register_uri_handler(g_ctrl_httpd, &status);
  }
  // Stream on its own server/port so a long-running stream never blocks /status.
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  httpd_uri_t stream = {"/stream", HTTP_GET, streamHandler, nullptr};
  if (httpd_start(&g_stream_httpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(g_stream_httpd, &stream);
  }
}

static void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);  // power save adds big latency spikes to the stream
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("connecting to %s", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\nconnected, IP %s, RSSI %d dBm\n", WiFi.localIP().toString().c_str(), WiFi.RSSI());
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);  // the flash LED is useless at altitude and draws power

  if (!initCamera()) {
    delay(3000);
    ESP.restart();
  }
  connectWiFi();
  startServers();
  Serial.printf("stream:  http://%s:81/stream\n", WiFi.localIP().toString().c_str());
  Serial.printf("         http://%s.local:81/stream\n", HOSTNAME);
}

void loop() {
  static uint32_t lastLog = 0;
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Wi-Fi lost, reconnecting...");
    WiFi.reconnect();
    delay(2000);
  }
  if (millis() - lastLog > 5000) {
    lastLog = millis();
    Serial.printf("fps %.1f  rssi %d dBm\n", g_fps, WiFi.RSSI());
  }
  delay(100);
}
