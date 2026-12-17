#include <Arduino.h>
#include <M5Unified.h>
#include <V7RCCar-esp32.h>
#include <esp_mac.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <img_converters.h>

// ===== 連線設定：修改後重新燒錄；分享此檔前請移除真實密碼 =====
// 此檔包含連線密碼，分享程式時請先移除個人設定。
constexpr const char* WIFI_SSID = "";
constexpr const char* WIFI_PASSWORD = "";

// ===== BLE 遙控與相機 =====
constexpr uint16_t CAMERA_PORT = 81;
// 沿用既有 BLE 車程式的接腳、反相設定、名稱及通道。
V7RCCarRobot robot;
V7RC_DCMotorConfig motors[] = {
  {9, 8, false},
  {17, 18, false},
};
V7RCCarRobotOptions robotOptions = {
  .bleBaseName = "V7RC-TANK",
  .motors = motors,
  .numMotors = sizeof(motors) / sizeof(motors[0]),
  .differentialThrottleChannel = 0,
  .differentialSteerChannel = 1,
};
httpd_handle_t cameraServer = nullptr;
bool cameraReady = false;
bool wasConnected = false;

uint32_t robotIdFromBleMac() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  return ((uint32_t)mac[4] << 8) | mac[5];
}

bool beginCamera() {
  // 接腳、RGB565 與 I2C 釋放方式沿用 M5CoreS3 的 GC0308 範例。
  M5.In_I2C.release();
  camera_config_t config = {};
  config.pin_pwdn = -1;
  config.pin_reset = -1;
  config.pin_xclk = -1;
  config.pin_sccb_sda = 12;
  config.pin_sccb_scl = 11;
  config.pin_d0 = 39;
  config.pin_d1 = 40;
  config.pin_d2 = 41;
  config.pin_d3 = 42;
  config.pin_d4 = 15;
  config.pin_d5 = 16;
  config.pin_d6 = 48;
  config.pin_d7 = 47;
  config.pin_vsync = 46;
  config.pin_href = 38;
  config.pin_pclk = 45;
  config.xclk_freq_hz = 20000000;
  config.ledc_timer = LEDC_TIMER_0;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.pixel_format = PIXFORMAT_RGB565;
  config.frame_size = FRAMESIZE_QVGA;
  config.fb_count = 2;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.sccb_i2c_port = -1;
  const esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) Serial.printf("相機初始化失敗：0x%x\n", err);
  return err == ESP_OK;
}

esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=cores3frame");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  while (WiFi.status() == WL_CONNECTED) {
    camera_fb_t* frame = esp_camera_fb_get();
    if (!frame) return ESP_FAIL;
    uint8_t* jpeg = nullptr;
    size_t length = 0;
    const bool converted = frame2jpg(frame, 70, &jpeg, &length);
    esp_camera_fb_return(frame);
    if (!converted) { free(jpeg); return ESP_FAIL; }
    char header[128];
    const int headerLength = snprintf(header, sizeof(header),
      "\r\n--cores3frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
      static_cast<unsigned>(length));
    esp_err_t result = httpd_resp_send_chunk(req, header, headerLength);
    if (result == ESP_OK) result = httpd_resp_send_chunk(req, reinterpret_cast<char*>(jpeg), length);
    free(jpeg);
    if (result != ESP_OK) return result;
    // 串流在 HTTP 工作執行緒執行，讓出 CPU 給控制迴圈。
    vTaskDelay(pdMS_TO_TICKS(25));
  }
  return ESP_FAIL;
}

bool beginCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = CAMERA_PORT;
  config.stack_size = 8192;
  config.send_wait_timeout = 2;
  config.recv_wait_timeout = 2;
  httpd_uri_t stream = {};
  stream.uri = "/stream";
  stream.method = HTTP_GET;
  stream.handler = streamHandler;
  esp_err_t err = httpd_start(&cameraServer, &config);
  if (err == ESP_OK) err = httpd_register_uri_handler(cameraServer, &stream);
  if (err != ESP_OK) {
    Serial.printf("影像伺服器啟動失敗：0x%x\n", err);
    if (cameraServer) httpd_stop(cameraServer);
    cameraServer = nullptr;
  }
  return err == ESP_OK;
}

void showAddress(bool connected) {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setCursor(8, 12);
  M5.Display.println("V7RC: BLE control");
  M5.Display.println("CH1 throttle");
  M5.Display.println("CH2 steering");
  if (!cameraReady) {
    M5.Display.println("Camera unavailable");
  } else if (!connected) {
    M5.Display.println("WiFi connecting...");
  } else {
    const String ip = WiFi.localIP().toString();
    Serial.printf("相機：http://%s:%u/stream\n", ip.c_str(), CAMERA_PORT);
    M5.Display.printf("\nhttp://%s:%u\n/stream", ip.c_str(), CAMERA_PORT);
  }
}

void setup() {
  Serial.begin(115200);
  // 相機及畫面初始化期間，馬達輸入保持低電位。
  for (const auto& motor : motors) {
    pinMode(motor.pinDir, OUTPUT);
    pinMode(motor.pinPwm, OUTPUT);
    digitalWrite(motor.pinDir, LOW);
    digitalWrite(motor.pinPwm, LOW);
  }
  auto cfg = M5.config();
  cfg.internal_spk = false;
  cfg.internal_mic = false;
  cfg.internal_imu = false;
  cfg.internal_rtc = false;
  M5.begin(cfg);
  // M5.Display.setRotation(1);
  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  cameraReady = psramFound() && beginCamera();
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setSleep(false);
  if (cameraReady) {
    // 在 BLE 啟用前建立伺服器，不在行車迴圈等待網路或啟動 HTTP。
    cameraReady = beginCameraServer();
  }
  if (!cameraReady) Serial.println("相機不可用，仍啟用原有 BLE 遙控。");
  showAddress(false);
  Serial.println("BLE 控制馬達；Wi-Fi 提供相機串流。");
  robot.beginDifferential(robotIdFromBleMac(), robotOptions, 0, 1);
}

void loop() {
  // 無論 Wi-Fi 或相機狀態，持續執行原有 BLE 控制與失聯保護。
  robot.loop();
  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != wasConnected) {
    wasConnected = connected;
    showAddress(connected);
    if (!connected) Serial.println("Wi-Fi 中斷，相機暫停；BLE 遙控維持運作。");
  }
  // 不呼叫 M5.update()，避免與相機已接管的內部 I2C 匯流排競爭。
  delay(5);
}
