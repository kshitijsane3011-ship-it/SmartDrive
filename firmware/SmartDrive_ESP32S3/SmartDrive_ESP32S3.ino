
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// ===========================================
// WIFI SETTINGS
// ===========================================
#include "secrets.h"  // Copy secrets.example.h locally before compiling.

// ===========================================
// CAMERA PIN CONFIGURATION
// ESP32-S3-EYE mapping
// Previously tested with your S3-CAM board
// ===========================================

#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5

#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11

#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

httpd_handle_t camera_httpd = NULL;

// ===========================================
// MJPEG STREAM HANDLER
// ===========================================

static esp_err_t stream_handler(httpd_req_t *req) {

  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;

  char header[128];

  static const char* BOUNDARY =
      "\r\n--frame\r\n";

  static const char* PART_HEADER =
      "Content-Type: image/jpeg\r\n"
      "Content-Length: %u\r\n\r\n";

  res = httpd_resp_set_type(
      req,
      "multipart/x-mixed-replace;boundary=frame"
  );

  if (res != ESP_OK) {
    return res;
  }

  httpd_resp_set_hdr(
      req,
      "Access-Control-Allow-Origin",
      "*"
  );

  while (true) {

    fb = esp_camera_fb_get();

    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
      break;
    }

    if (fb->format != PIXFORMAT_JPEG) {
      esp_camera_fb_return(fb);
      res = ESP_FAIL;
      break;
    }

    res = httpd_resp_send_chunk(
        req,
        BOUNDARY,
        strlen(BOUNDARY)
    );

    if (res == ESP_OK) {

      int len = snprintf(
          header,
          sizeof(header),
          PART_HEADER,
          (unsigned int)fb->len
      );

      res = httpd_resp_send_chunk(
          req,
          header,
          len
      );
    }

    if (res == ESP_OK) {

      res = httpd_resp_send_chunk(
          req,
          (const char*)fb->buf,
          fb->len
      );
    }

    esp_camera_fb_return(fb);
    fb = NULL;

    if (res != ESP_OK) {
      break;
    }

    vTaskDelay(1);
  }

  return res;
}

// ===========================================
// CAMERA WEB PAGE
// ===========================================

static esp_err_t index_handler(httpd_req_t *req) {

  const char* html =
    "<!DOCTYPE html>"
    "<html>"
    "<head>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>SmartDrive Camera</title>"
    "<style>"
    "body{background:#0b1018;color:white;"
    "font-family:Arial;text-align:center;padding:20px;}"
    "h2{color:#00e5ff;}"
    "img{width:100%;max-width:800px;"
    "border:2px solid #00e5ff;border-radius:12px;}"
    "</style>"
    "</head>"
    "<body>"
    "<h2>SMARTDRIVE S3 CAMERA</h2>"
    "<p>Live MJPEG Stream</p>"
    "<img id='cam'>"
    "<script>"
    "document.getElementById('cam').src="
    "location.protocol+'//'+location.hostname+':81/stream';"
    "</script>"
    "</body>"
    "</html>";

  httpd_resp_set_type(req, "text/html");

  return httpd_resp_send(
      req,
      html,
      HTTPD_RESP_USE_STRLEN
  );
}

// ===========================================
// START CAMERA SERVER
// ===========================================

void startCameraServer() {

  httpd_config_t config =
      HTTPD_DEFAULT_CONFIG();

  config.server_port = 80;

  httpd_uri_t index_uri = {};

  index_uri.uri = "/";
  index_uri.method = HTTP_GET;
  index_uri.handler = index_handler;

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {

    httpd_register_uri_handler(
        camera_httpd,
        &index_uri
    );
  }

  // =========================================
  // STREAM SERVER ON PORT 81
  // =========================================

  httpd_config_t stream_config =
      HTTPD_DEFAULT_CONFIG();

  stream_config.server_port = 81;
  stream_config.ctrl_port = 32769;
  stream_config.stack_size = 8192;

  httpd_uri_t stream_uri = {};

  stream_uri.uri = "/stream";
  stream_uri.method = HTTP_GET;
  stream_uri.handler = stream_handler;

  httpd_handle_t stream_httpd = NULL;

  if (httpd_start(
      &stream_httpd,
      &stream_config
  ) == ESP_OK) {

    httpd_register_uri_handler(
        stream_httpd,
        &stream_uri
    );
  }
}

// ===========================================
// SETUP
// ===========================================

void setup() {

  Serial.begin(115200);
  delay(1500);

  Serial.println();
  Serial.println("==========================");
  Serial.println("SMARTDRIVE S3 CAMERA");
  Serial.println("==========================");

  // =========================================
  // CAMERA CONFIGURATION
  // =========================================

  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  // Reduced clock to improve stability
  config.xclk_freq_hz = 10000000;

  config.pixel_format = PIXFORMAT_JPEG;

  // 320 x 240 resolution
  config.frame_size = FRAMESIZE_QVGA;

  config.jpeg_quality = 14;

  // =========================================
  // FRAME BUFFER SETTINGS
  // =========================================

  // Single buffer to reduce FB-OVF issues
  config.fb_count = 1;

  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  if (psramFound()) {

    config.fb_location = CAMERA_FB_IN_PSRAM;

    Serial.println("PSRAM detected");

  } else {

    config.fb_location = CAMERA_FB_IN_DRAM;

    Serial.println("PSRAM not detected");
  }

  // =========================================
  // INITIALIZE CAMERA
  // =========================================

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK) {

    Serial.printf(
        "Camera init failed: 0x%x\n",
        err
    );

    Serial.println(
        "Check camera GPIO mapping and PSRAM."
    );

    return;
  }

  Serial.println("Camera initialized!");

  sensor_t *s = esp_camera_sensor_get();

  if (s != NULL) {
    s->set_framesize(s, FRAMESIZE_QVGA);
  }

  // =========================================
  // WIFI CONNECTION
  // =========================================

  WiFi.mode(WIFI_STA);

  WiFi.setSleep(false);

  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("Connecting to WiFi");

  while (WiFi.status() != WL_CONNECTED) {

    delay(500);

    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected!");

  Serial.print("Camera IP: ");
  Serial.println(WiFi.localIP());

  // =========================================
  // START WEB SERVER
  // =========================================

  startCameraServer();

  Serial.println();
  Serial.println("==========================");
  Serial.println("SMARTDRIVE CAMERA READY");
  Serial.println("==========================");

  Serial.print("Browser: http://");
  Serial.println(WiFi.localIP());

  Serial.print("YOLO stream: http://");
  Serial.print(WiFi.localIP());
  Serial.println(":81/stream");

  Serial.println("==========================");
}

// ===========================================
// MAIN LOOP
// ===========================================

void loop() {
  delay(1000);
}
