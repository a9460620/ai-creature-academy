/*
 * CoreS3：V7RC BLE 雙輪遙控 ＋ 公開 MQTT 感測器控制 ＋ 記憶卡圖片與音檔
 *
 * 閱讀順序：
 *   1. 先看檔案開頭的「Wi-Fi 與 MQTT 設定」與「硬體常數」。
 *   2. 再看最下方的 setup()（開機準備）與 loop()（重複執行的主流程）。
 *   3. 最後再往上對照每個功能的小函式：MQTT、指令處理、三組感測器、記憶卡圖片與音檔。
 *
 * 重要功能：
 *   - 保留原有 V7RC 藍牙（BLE）雙輪馬達遙控與 1 秒逾時自動停車；
 *     Wi-Fi、MQTT 或記憶卡異常都不會影響藍牙遙控。
 *   - 透過公開 MQTT 雙頻道（一進一出）控制 CoreS3 內建三個感測器：
 *     麥克風（MIC）、接近感測器（PROX）、六軸慣性感測器（IMU）。
 *   - 開機預設所有感測器待機停止；收到啟動指令後，每 100 毫秒自動推送最新數值。
 *   - 支援透過指令指定記憶卡路徑切換 240×240 PNG 圖片與播放 PCM WAV 音檔。
 *   - CoreS3 的麥克風與喇叭共用硬體音訊通道（I2S），不能同時運作：
 *     麥克風開啟中會拒絕播音；播音進行中會拒絕開啟麥克風，並回傳 ERROR 訊息。
 */

#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <M5Unified.h>
#include <V7RCCar-esp32.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <math.h>
#include <mqtt_client.h>
#include <atomic>
#include "MqttCommandProtocol.h"

// =====================================================================
// 一、Wi-Fi 與 MQTT 連線設定（修改後須重新燒錄；分享前請移除真實密碼）
// =====================================================================
const char* WIFI_SSID = "";
const char* WIFI_PASSWORD = "";

// 公開 MQTT 伺服器位址（不加 mqtt://）；留空時會停用 MQTT，藍牙遙控仍可使用。
const char* MQTT_HOST = "broker.emqx.io";
const uint16_t MQTT_PORT = 1883;
// 伺服器沒有要求帳密時，帳號與密碼都留空字串即可。
const char* MQTT_USERNAME = "";
const char* MQTT_PASSWORD = "";

// 公開伺服器建議改成你自己的專屬前綴，避免和其他使用者撞名。
const char* MQTT_TOPIC_FROM_APP = "v7rc/cores3-sensors/to-esp32";
const char* MQTT_TOPIC_TO_APP = "v7rc/cores3-sensors/to-app";

// =====================================================================
// 二、感測器、記憶卡、音量與定時回報設定
// =====================================================================
// 已啟動的感測器，每隔 100 毫秒自動發送一次最新數值到輸出頻道。
const unsigned long SENSOR_PUBLISH_INTERVAL_MS = 100;
// 螢幕純文字狀態頁的刷新間隔（毫秒），避免每次迴圈重畫造成閃爍。
const unsigned long STATUS_SCREEN_REFRESH_INTERVAL_MS = 500;
// 接近感測器每次讀取的間隔（毫秒），避免過度頻繁存取內部匯流排。
const unsigned long PROXIMITY_READ_INTERVAL_MS = 50;

// 麥克風錄音設定：每秒取樣 16000 次，每次錄 256 個點，大約是 16 毫秒的聲音。
const int SOUND_SAMPLE_RATE = 16000;
const int SOUND_SAMPLE_COUNT = 256;

// 喇叭主音量（範圍 0～255），沿用既有範例設定。
const int SPEAKER_VOLUME = 180;
// 記憶卡 WAV 音檔最大大小（192KB，約可放 6 秒 16000Hz 16-bit 單聲道 WAV）。
const size_t MAXIMUM_AUDIO_FILE_SIZE = 192 * 1024;

// CoreS3 內建記憶卡槽的 SPI 接腳。
const int SD_PIN_SCK = 36;
const int SD_PIN_MISO = 35;
const int SD_PIN_MOSI = 37;
const int SD_PIN_CS = 4;

// 接近感測器（LTR-553）的內部 I2C 位址與暫存器編號。
const uint8_t PROXIMITY_SENSOR_ADDRESS = 0x23;
const uint8_t PROXIMITY_CONTROL_REGISTER = 0x81;
const uint8_t PROXIMITY_ENABLE_VALUE = 0x03;
const uint8_t PROXIMITY_DATA_REGISTER = 0x8D;
const uint32_t INTERNAL_I2C_FREQUENCY_HZ = 100000;

// 六軸慣性感測器（IMU）計算水平傾角的固定重力方向基準 (0, 1, 0)。
// 對應 CoreS3 直立固定於小車並平放桌面時的重力方向；若有變更裝法可調整這三個數字。
const float LEVEL_ACCELERATION_X = 0.0f;
const float LEVEL_ACCELERATION_Y = 1.0f;
const float LEVEL_ACCELERATION_Z = 0.0f;
const float MINIMUM_ACCELERATION_LENGTH = 0.05f;
const float CIRCLE_PI = 3.14159265f;

// 螢幕上顯示記憶卡 PNG 圖片的畫布尺寸（240×240 像素）。
const int DISPLAY_IMAGE_SIZE = 240;

// =====================================================================
// 三、藍牙雙輪小車馬達設定（沿用既有 V7RC 接線與通道）
// =====================================================================
V7RCCarRobot robot;
V7RC_DCMotorConfig motors[] = {
  {9, 8, false},    // 左輪馬達接腳：GPIO 9、GPIO 8
  {17, 18, false},  // 右輪馬達接腳：GPIO 17、GPIO 18
};
V7RCCarRobotOptions robotOptions = {
  .bleBaseName = "V7RC-TANK",
  .motors = motors,
  .numMotors = sizeof(motors) / sizeof(motors[0]),
  .differentialThrottleChannel = 0,  // 第 1 通道控制前後
  .differentialSteerChannel = 1,     // 第 2 通道控制左右轉向
};

// =====================================================================
// 四、MQTT 背景連線與執行緒安全佇列
// =====================================================================
// 背景收到 MQTT 訊息後，先放進這個結構再丟進佇列，由主迴圈安全執行。
struct IncomingMqttMessage {
  char text[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  size_t length;
};

const UBaseType_t COMMAND_QUEUE_CAPACITY = 12;
QueueHandle_t incomingCommandQueue = nullptr;
esp_mqtt_client_handle_t mqttClient = nullptr;
std::atomic<bool> mqttConnected(false);

// =====================================================================
// 五、感測器、記憶卡、音訊與螢幕的目前狀態變數
// =====================================================================
bool wifiWasConnected = false;
bool mqttWasConnected = false;
bool sdCardReady = false;
bool imageCanvasReady = false;
bool displayShowingImage = false;
bool statusScreenNeedsRedraw = true;

// 麥克風狀態（開機預設停止）。
bool microphoneEnabled = false;
bool microphoneRecordingInProgress = false;
bool hasValidMicrophoneValue = false;
bool hasPeakSoundSinceLastReport = false;
int latestSoundLevel = 0;
int peakSoundLevelSinceLastReport = 0;
int16_t soundSamples[SOUND_SAMPLE_COUNT];

// 接近感測器狀態（開機預設停止）。
bool proximityEnabled = false;
bool hasValidProximityValue = false;
int latestProximityValue = 0;
unsigned long lastProximityReadTime = 0;

// 六軸慣性感測器狀態（開機預設停止）。
bool imuEnabled = false;
bool hasValidImuValue = false;
float levelVectorLength = 0.0f;
float latestTiltAngleDegrees = 0.0f;
float latestAccelerationX = 0.0f;
float latestAccelerationY = 0.0f;
float latestAccelerationZ = 0.0f;

// 記憶卡圖片畫布與 WAV 音檔緩衝區（使用 PSRAM 外部記憶體，不佔一般主記憶體）。
M5Canvas imageCanvas(&M5.Display);
uint8_t* audioFileBuffer = nullptr;
bool audioPlaybackActive = false;

// 定時推播與螢幕刷新的時間紀錄（單位：毫秒）。
unsigned long lastSensorPublishTime = 0;
unsigned long lastStatusScreenRefreshTime = 0;

// 函式前置宣告，方便下方函式依邏輯順序排列。
bool sendMqttToApp(const char* messageText);
void drawStatusScreen();

// =====================================================================
// 六、MQTT 連線與收發函式
// =====================================================================
// 這個事件函式在 ESP-MQTT 的背景執行緒運作，不可以直寫螢幕、記憶卡或感測器。
void handleMqttEvent(void* handlerArguments,
                     esp_event_base_t eventBase,
                     int32_t eventId,
                     void* eventData) {
  (void)handlerArguments;
  (void)eventBase;
  esp_mqtt_event_handle_t event = static_cast<esp_mqtt_event_handle_t>(eventData);

  if (eventId == MQTT_EVENT_CONNECTED) {
    mqttConnected.store(true);
    Serial.println("MQTT 已連線。");
    int subscribeResult = esp_mqtt_client_subscribe(mqttClient, MQTT_TOPIC_FROM_APP, 0);
    if (subscribeResult < 0) {
      Serial.println("MQTT 訂閱指令頻道失敗，請檢查伺服器設定。");
    }
    return;
  }

  if (eventId == MQTT_EVENT_SUBSCRIBED) {
    Serial.print("MQTT 已訂閱接收頻道：");
    Serial.println(MQTT_TOPIC_FROM_APP);
    return;
  }

  if (eventId == MQTT_EVENT_DISCONNECTED) {
    mqttConnected.store(false);
    Serial.println("MQTT 已斷線，背景會自動重試；藍牙遙控不受影響。");
    return;
  }

  if (eventId == MQTT_EVENT_ERROR) {
    Serial.println("MQTT 連線發生錯誤，請檢查網路、伺服器位址與埠號。");
    return;
  }

  if (eventId == MQTT_EVENT_DATA) {
    // 只接受單一完整且不超過 127 位元組的訊息，忽略過長或分片封包。
    if (event->current_data_offset != 0 ||
        event->data_len != event->total_data_len ||
        event->data_len <= 0 ||
        event->data_len > static_cast<int>(MAXIMUM_MQTT_MESSAGE_LENGTH)) {
      Serial.println("MQTT 收到空白、過長或分片訊息，已拒絕。");
      sendMqttToApp(REPLY_ERROR_INVALID_COMMAND);
      return;
    }

    // 確認這筆訊息確實來自指定的指令接收頻道。
    size_t expectedTopicLength = strlen(MQTT_TOPIC_FROM_APP);
    if (event->topic == nullptr ||
        static_cast<size_t>(event->topic_len) != expectedTopicLength ||
        memcmp(event->topic, MQTT_TOPIC_FROM_APP, expectedTopicLength) != 0) {
      return;
    }

    IncomingMqttMessage queuedMessage;
    queuedMessage.length = static_cast<size_t>(event->data_len);
    memcpy(queuedMessage.text, event->data, queuedMessage.length);
    queuedMessage.text[queuedMessage.length] = '\0';

    Serial.print("App -> CoreS3: ");
    Serial.println(queuedMessage.text);

    // 放進執行緒安全佇列，讓主迴圈 loop() 依序處理硬體動作。
    if (incomingCommandQueue != nullptr) {
      BaseType_t enqueueResult = xQueueSend(incomingCommandQueue, &queuedMessage, 0);
      if (enqueueResult != pdTRUE) {
        Serial.println("指令佇列已滿，略過這筆訊息。");
      }
    }
  }
}

void beginMqttClient() {
  if (MQTT_HOST == nullptr || MQTT_HOST[0] == '\0') {
    Serial.println("尚未設定 MQTT_HOST，停用 MQTT；藍牙遙控仍可使用。");
    return;
  }

  esp_mqtt_client_config_t mqttConfig = {};
  mqttConfig.broker.address.hostname = MQTT_HOST;
  mqttConfig.broker.address.port = MQTT_PORT;
  mqttConfig.broker.address.transport = MQTT_TRANSPORT_OVER_TCP;

  if (MQTT_USERNAME != nullptr && MQTT_USERNAME[0] != '\0') {
    mqttConfig.credentials.username = MQTT_USERNAME;
  } else {
    mqttConfig.credentials.username = nullptr;
  }
  if (MQTT_PASSWORD != nullptr && MQTT_PASSWORD[0] != '\0') {
    mqttConfig.credentials.authentication.password = MQTT_PASSWORD;
  } else {
    mqttConfig.credentials.authentication.password = nullptr;
  }

  // 使用 ESP-MQTT 依晶片位址自動產生的預設裝置編號，避免多台撞名。
  mqttConfig.session.protocol_ver = MQTT_PROTOCOL_V_3_1_1;
  mqttConfig.network.reconnect_timeout_ms = 5000;
  mqttConfig.network.timeout_ms = 2000;
  mqttConfig.buffer.size = 512;
  mqttConfig.outbox.limit = 4096;

  mqttClient = esp_mqtt_client_init(&mqttConfig);
  if (mqttClient == nullptr) {
    Serial.println("MQTT 初始化失敗；藍牙遙控維持運作。");
    return;
  }

  esp_err_t registerResult = esp_mqtt_client_register_event(
    mqttClient, MQTT_EVENT_ANY, handleMqttEvent, nullptr);
  if (registerResult != ESP_OK) {
    Serial.println("MQTT 註冊事件失敗；藍牙遙控維持運作。");
    esp_mqtt_client_destroy(mqttClient);
    mqttClient = nullptr;
    return;
  }

  esp_err_t startResult = esp_mqtt_client_start(mqttClient);
  if (startResult != ESP_OK) {
    Serial.println("MQTT 啟動背景連線失敗；藍牙遙控維持運作。");
    esp_mqtt_client_destroy(mqttClient);
    mqttClient = nullptr;
    return;
  }

  Serial.print("MQTT 開始背景連線：");
  Serial.print(MQTT_HOST);
  Serial.print(":");
  Serial.println(MQTT_PORT);
}

// 將文字排入背景傳送佇列，送到輸出頻道給 V7RC 接收；不在主迴圈等待網路。
bool sendMqttToApp(const char* messageText) {
  if (messageText == nullptr || messageText[0] == '\0') {
    return false;
  }
  size_t messageLength = strlen(messageText);
  if (messageLength > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    Serial.println("MQTT 回傳文字超過 127 位元組，取消傳送。");
    return false;
  }
  if (mqttClient == nullptr || mqttConnected.load() == false) {
    return false;
  }

  // QoS 0、retain 設為 false、store 設為 true（放進背景佇列非阻塞送出）。
  int enqueueId = esp_mqtt_client_enqueue(
    mqttClient, MQTT_TOPIC_TO_APP, messageText, static_cast<int>(messageLength), 0, false, true);
  if (enqueueId < 0) {
    Serial.println("MQTT 傳送佇列暫時無法排入，請稍後重試。");
    return false;
  }

  Serial.print("CoreS3 -> App: ");
  Serial.println(messageText);
  return true;
}

// =====================================================================
// 七、音訊播放狀態與記憶卡圖片／音檔功能
// =====================================================================
// 檢查背景播放的 WAV 音檔是否已經播完；播完後立刻關閉喇叭，釋放音訊硬體。
void updateAudioPlaybackStatus() {
  if (audioPlaybackActive == false) {
    return;
  }
  if (M5.Speaker.isPlaying() == false) {
    M5.Speaker.end();
    audioPlaybackActive = false;
    statusScreenNeedsRedraw = true;
    Serial.println("音檔播放完畢，已關閉喇叭並釋放音訊硬體。");
  }
}

void stopAudioPlayback() {
  if (audioPlaybackActive == true) {
    M5.Speaker.stop();
    M5.Speaker.end();
    audioPlaybackActive = false;
    statusScreenNeedsRedraw = true;
    Serial.println("已停止播放音檔並關閉喇叭。");
  }
  sendMqttToApp(REPLY_OK_STOP_AUDIO);
}

// 顯示指定記憶卡路徑的 240×240 PNG 圖片；切圖前不先清黑螢幕，避免畫面閃爍。
void showSdCardImage(const char* filePath) {
  if (sdCardReady == false) {
    sendMqttToApp(REPLY_ERROR_SD_NOT_READY);
    return;
  }
  if (imageCanvasReady == false) {
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }
  if (SD.exists(filePath) == false) {
    sendMqttToApp(REPLY_ERROR_FILE_NOT_FOUND);
    return;
  }

  File checkFile = SD.open(filePath, FILE_READ);
  if (!checkFile || checkFile.isDirectory() == true) {
    if (checkFile) {
      checkFile.close();
    }
    sendMqttToApp(REPLY_ERROR_FILE_NOT_FOUND);
    return;
  }
  checkFile.close();

  // 先在記憶體畫布畫完 PNG，再一次推送到螢幕。
  imageCanvas.fillSprite(TFT_BLACK);
  bool imageLoaded = imageCanvas.drawPngFile(SD, filePath, 0, 0);
  if (imageLoaded == false) {
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  // 若先前在純文字狀態頁，先清掉左右留白處的舊文字，再切換成乾淨圖片模式。
  if (displayShowingImage == false) {
    M5.Display.fillScreen(TFT_BLACK);
    displayShowingImage = true;
  }

  int offsetX = (M5.Display.width() - DISPLAY_IMAGE_SIZE) / 2;
  int offsetY = (M5.Display.height() - DISPLAY_IMAGE_SIZE) / 2;
  imageCanvas.pushSprite(offsetX, offsetY);

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatQuotedPathOkReply("IMAGE", filePath, replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void switchToStatusScreen() {
  displayShowingImage = false;
  M5.Display.fillScreen(TFT_BLACK);
  statusScreenNeedsRedraw = true;
  drawStatusScreen();
  sendMqttToApp(REPLY_OK_IMAGE_STATUS);
}

// 讀取記憶卡內的 PCM WAV 音檔並以非阻塞方式播放；若麥克風開啟中則直接拒絕。
void playSdCardAudio(const char* filePath) {
  // 規則 1：麥克風開啟中時，停用播音並回傳錯誤。
  if (canPlayAudio(microphoneEnabled) == false) {
    sendMqttToApp(REPLY_ERROR_MIC_ACTIVE_PLAY_DISABLED);
    return;
  }
  if (sdCardReady == false) {
    sendMqttToApp(REPLY_ERROR_SD_NOT_READY);
    return;
  }
  if (audioFileBuffer == nullptr) {
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  File soundFile = SD.open(filePath, FILE_READ);
  if (!soundFile || soundFile.isDirectory() == true) {
    if (soundFile) {
      soundFile.close();
    }
    sendMqttToApp(REPLY_ERROR_FILE_NOT_FOUND);
    return;
  }

  size_t audioFileSize = soundFile.size();
  // 標準 WAV 標頭至少 44 位元組，且不能超過預先配置好的 PSRAM 緩衝區大小。
  if (audioFileSize < 44 || audioFileSize > MAXIMUM_AUDIO_FILE_SIZE) {
    soundFile.close();
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  // 先讀開頭 12 位元組確認是標準 RIFF / WAVE 格式，確認有效才停止正在播放的舊音檔。
  uint8_t waveHeader[12];
  size_t headerBytesRead = soundFile.read(waveHeader, sizeof(waveHeader));
  if (headerBytesRead != sizeof(waveHeader) ||
      memcmp(waveHeader, "RIFF", 4) != 0 ||
      memcmp(waveHeader + 8, "WAVE", 4) != 0) {
    soundFile.close();
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  // 若前一段音效還在播放，必須先停掉播放，才可覆寫共用的 audioFileBuffer。
  if (audioPlaybackActive == true) {
    M5.Speaker.stop();
  }

  // 將已讀過的 12 位元組複製到緩衝區開頭，再接著讀入剩餘音檔資料。
  memcpy(audioFileBuffer, waveHeader, sizeof(waveHeader));
  size_t remainingBytes = audioFileSize - sizeof(waveHeader);
  size_t remainingBytesRead = soundFile.read(audioFileBuffer + sizeof(waveHeader), remainingBytes);
  soundFile.close();
  if (remainingBytesRead != remainingBytes) {
    if (audioPlaybackActive == true) {
      M5.Speaker.end();
      audioPlaybackActive = false;
      statusScreenNeedsRedraw = true;
    }
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  // 若喇叭尚未開啟，就啟動喇叭。
  if (audioPlaybackActive == false) {
    if (M5.Speaker.begin() == false) {
      sendMqttToApp(REPLY_ERROR_SPEAKER_START_FAILED);
      return;
    }
  }

  M5.Speaker.setVolume(SPEAKER_VOLUME);
  M5.Speaker.setChannelVolume(0, 255);

  bool playStarted = M5.Speaker.playWav(audioFileBuffer, audioFileSize, 1, 0, true);
  if (playStarted == false) {
    M5.Speaker.end();
    audioPlaybackActive = false;
    sendMqttToApp(REPLY_ERROR_INVALID_FILE);
    return;
  }

  audioPlaybackActive = true;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatQuotedPathOkReply("PLAY", filePath, replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

// =====================================================================
// 八、三個內建感測器的啟停、讀取與換算函式
// =====================================================================

// --- 1. 麥克風（MIC） ---
bool startMicrophoneSensor() {
  // 先確認上一首音檔是不是剛好播完，若已播完就立刻釋放喇叭。
  updateAudioPlaybackStatus();

  // 規則 2：音檔播放進行中時，拒絕啟動麥克風並回傳錯誤。
  if (canStartMicrophone(audioPlaybackActive) == false) {
    sendMqttToApp(REPLY_ERROR_AUDIO_PLAYING_MIC_REJECTED);
    return false;
  }

  if (microphoneEnabled == true) {
    char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
    if (formatSensorOkReply("START", "MIC", replyBuffer, sizeof(replyBuffer)) == true) {
      sendMqttToApp(replyBuffer);
    }
    return true;
  }

  if (M5.Mic.begin() == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_MICROPHONE);
    return false;
  }

  microphoneEnabled = true;
  microphoneRecordingInProgress = false;
  hasValidMicrophoneValue = false;
  hasPeakSoundSinceLastReport = false;
  latestSoundLevel = 0;
  peakSoundLevelSinceLastReport = 0;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("START", "MIC", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
  return true;
}

void stopMicrophoneSensor() {
  if (microphoneEnabled == true) {
    M5.Mic.end();
  }
  microphoneEnabled = false;
  microphoneRecordingInProgress = false;
  hasValidMicrophoneValue = false;
  hasPeakSoundSinceLastReport = false;
  latestSoundLevel = 0;
  peakSoundLevelSinceLastReport = 0;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("STOP", "MIC", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

// 從已錄好的 256 個聲音數值中，找出最大絕對值當作本次音量大小。
int computeSoundPeakFromSamples() {
  int largestSoundValue = 0;
  for (int sampleIndex = 0; sampleIndex < SOUND_SAMPLE_COUNT; sampleIndex = sampleIndex + 1) {
    int sampleValue = soundSamples[sampleIndex];
    if (sampleValue < 0) {
      sampleValue = 0 - sampleValue;
    }
    if (sampleValue > largestSoundValue) {
      largestSoundValue = sampleValue;
    }
  }
  return largestSoundValue;
}

// 非阻塞更新麥克風：每次只檢查是否錄完，不在此停等，避免影響藍牙馬達控制。
void updateMicrophoneSensor() {
  if (microphoneEnabled == false) {
    return;
  }

  if (microphoneRecordingInProgress == false) {
    bool recordingStarted = M5.Mic.record(soundSamples, SOUND_SAMPLE_COUNT, SOUND_SAMPLE_RATE);
    if (recordingStarted == false) {
      M5.Mic.end();
      microphoneEnabled = false;
      microphoneRecordingInProgress = false;
      hasValidMicrophoneValue = false;
      statusScreenNeedsRedraw = true;
      sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_MICROPHONE);
      return;
    }
    microphoneRecordingInProgress = true;
    return;
  }

  // 還在背景錄音中，先返回讓主迴圈繼續跑藍牙遙控與其他感測器。
  if (M5.Mic.isRecording() > 0) {
    return;
  }

  int currentSoundLevel = computeSoundPeakFromSamples();
  latestSoundLevel = currentSoundLevel;
  hasValidMicrophoneValue = true;

  // 記錄這段 100 毫秒視窗內的最高音量，這樣短促拍手聲不會被下一次靜音蓋掉。
  if (hasPeakSoundSinceLastReport == false || currentSoundLevel > peakSoundLevelSinceLastReport) {
    peakSoundLevelSinceLastReport = currentSoundLevel;
    hasPeakSoundSinceLastReport = true;
  }
  microphoneRecordingInProgress = false;
}

void publishMicrophoneValue(bool resetWindowPeak) {
  int valueToSend = latestSoundLevel;
  if (hasPeakSoundSinceLastReport == true) {
    valueToSend = peakSoundLevelSinceLastReport;
    if (resetWindowPeak == true) {
      hasPeakSoundSinceLastReport = false;
      peakSoundLevelSinceLastReport = 0;
    }
  }
  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatMicrophoneDataReply(valueToSend, replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void handleGetMicrophone() {
  if (microphoneEnabled == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_STOPPED_MICROPHONE);
    return;
  }

  // 如果剛啟動完還沒有第一筆資料，最多等 25 毫秒讓第一段 16 毫秒錄音完成。
  if (hasValidMicrophoneValue == false) {
    updateMicrophoneSensor();
    unsigned long waitStartTime = millis();
    while (microphoneEnabled == true &&
           microphoneRecordingInProgress == true &&
           M5.Mic.isRecording() > 0 &&
           millis() - waitStartTime < 25) {
      delay(1);
    }
    updateMicrophoneSensor();
  }

  if (hasValidMicrophoneValue == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_MICROPHONE);
    return;
  }
  publishMicrophoneValue(false);
}

// --- 2. 接近感測器（PROX，LTR-553） ---
int readProximityHardwareValue() {
  uint8_t sensorData[2] = {0, 0};
  bool readSucceeded = M5.In_I2C.readRegister(
    PROXIMITY_SENSOR_ADDRESS,
    PROXIMITY_DATA_REGISTER,
    sensorData,
    sizeof(sensorData),
    INTERNAL_I2C_FREQUENCY_HZ);
  if (readSucceeded == false) {
    return -1;
  }

  // 沿用原範例換算方式：用餘數與乘法組合高位與低位，避免難懂的位元運算簡寫。
  int highValue = sensorData[1] % 8;
  int proximityValue = highValue * 256 + sensorData[0];
  return proximityValue;
}

bool startProximitySensor() {
  bool enableSucceeded = M5.In_I2C.writeRegister8(
    PROXIMITY_SENSOR_ADDRESS,
    PROXIMITY_CONTROL_REGISTER,
    PROXIMITY_ENABLE_VALUE,
    INTERNAL_I2C_FREQUENCY_HZ);
  if (enableSucceeded == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_PROXIMITY);
    return false;
  }

  proximityEnabled = true;
  hasValidProximityValue = false;
  lastProximityReadTime = 0;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("START", "PROX", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
  return true;
}

void stopProximitySensor() {
  proximityEnabled = false;
  hasValidProximityValue = false;
  latestProximityValue = 0;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("STOP", "PROX", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void updateProximitySensor() {
  if (proximityEnabled == false) {
    return;
  }
  if (lastProximityReadTime != 0 && millis() - lastProximityReadTime < PROXIMITY_READ_INTERVAL_MS) {
    return;
  }

  int proximityValue = readProximityHardwareValue();
  lastProximityReadTime = millis();
  if (proximityValue < 0) {
    proximityEnabled = false;
    hasValidProximityValue = false;
    statusScreenNeedsRedraw = true;
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_PROXIMITY);
    return;
  }

  latestProximityValue = proximityValue;
  hasValidProximityValue = true;
}

void publishProximityValue() {
  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatProximityDataReply(latestProximityValue, replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void handleGetProximity() {
  if (proximityEnabled == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_STOPPED_PROXIMITY);
    return;
  }
  if (hasValidProximityValue == false) {
    lastProximityReadTime = 0;
    updateProximitySensor();
  }
  if (hasValidProximityValue == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_PROXIMITY);
    return;
  }
  publishProximityValue();
}

// --- 3. 六軸慣性感測器（IMU，BMI270） ---
// M5.Imu.update() 回傳奇數代表包含新的三軸加速度資料。
bool hasNewAccelerationData(int updateResult) {
  if (updateResult <= 0) {
    return false;
  }
  if (updateResult % 2 == 1) {
    return true;
  }
  return false;
}

bool isValidAccelerationVector(float accelerationX,
                               float accelerationY,
                               float accelerationZ,
                               float* outputLength) {
  if (isfinite(accelerationX) == false ||
      isfinite(accelerationY) == false ||
      isfinite(accelerationZ) == false) {
    return false;
  }

  float squaredLength = accelerationX * accelerationX
                      + accelerationY * accelerationY
                      + accelerationZ * accelerationZ;
  if (isfinite(squaredLength) == false || squaredLength <= 0.0f) {
    return false;
  }

  float vectorLength = sqrtf(squaredLength);
  if (isfinite(vectorLength) == false || vectorLength < MINIMUM_ACCELERATION_LENGTH) {
    return false;
  }

  *outputLength = vectorLength;
  return true;
}

bool calculateTiltAngleDegrees(float accelerationX,
                               float accelerationY,
                               float accelerationZ,
                               float* outputAngleDegrees) {
  if (levelVectorLength < MINIMUM_ACCELERATION_LENGTH) {
    return false;
  }

  float currentVectorLength = 0.0f;
  if (isValidAccelerationVector(accelerationX, accelerationY, accelerationZ, &currentVectorLength) == false) {
    return false;
  }

  float dotProduct = LEVEL_ACCELERATION_X * accelerationX
                   + LEVEL_ACCELERATION_Y * accelerationY
                   + LEVEL_ACCELERATION_Z * accelerationZ;
  float lengthProduct = levelVectorLength * currentVectorLength;
  if (isfinite(lengthProduct) == false || lengthProduct <= 0.0f) {
    return false;
  }

  float cosineValue = dotProduct / lengthProduct;
  if (isfinite(cosineValue) == false) {
    return false;
  }
  if (cosineValue > 1.0f) {
    cosineValue = 1.0f;
  } else if (cosineValue < -1.0f) {
    cosineValue = -1.0f;
  }

  float angleRadians = acosf(cosineValue);
  float angleDegrees = angleRadians * 180.0f / CIRCLE_PI;
  if (isfinite(angleDegrees) == false) {
    return false;
  }

  *outputAngleDegrees = angleDegrees;
  return true;
}

bool startImuSensor() {
  if (M5.Imu.isEnabled() == false || levelVectorLength < MINIMUM_ACCELERATION_LENGTH) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_IMU);
    return false;
  }

  imuEnabled = true;
  hasValidImuValue = false;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("START", "IMU", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
  return true;
}

void stopImuSensor() {
  imuEnabled = false;
  hasValidImuValue = false;
  latestTiltAngleDegrees = 0.0f;
  latestAccelerationX = 0.0f;
  latestAccelerationY = 0.0f;
  latestAccelerationZ = 0.0f;
  statusScreenNeedsRedraw = true;

  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatSensorOkReply("STOP", "IMU", replyBuffer, sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void updateImuSensor() {
  if (imuEnabled == false) {
    return;
  }
  if (M5.Imu.isEnabled() == false) {
    imuEnabled = false;
    hasValidImuValue = false;
    statusScreenNeedsRedraw = true;
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_IMU);
    return;
  }

  int updateResult = M5.Imu.update();
  if (hasNewAccelerationData(updateResult) == false) {
    return;
  }

  const m5::imu_data_t imuData = M5.Imu.getImuData();
  float tiltAngleDegrees = 0.0f;
  bool angleValid = calculateTiltAngleDegrees(
    imuData.accel.x, imuData.accel.y, imuData.accel.z, &tiltAngleDegrees);
  if (angleValid == false) {
    imuEnabled = false;
    hasValidImuValue = false;
    statusScreenNeedsRedraw = true;
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_IMU);
    return;
  }

  latestTiltAngleDegrees = tiltAngleDegrees;
  latestAccelerationX = imuData.accel.x;
  latestAccelerationY = imuData.accel.y;
  latestAccelerationZ = imuData.accel.z;
  hasValidImuValue = true;
}

void publishImuValue() {
  char replyBuffer[MAXIMUM_MQTT_MESSAGE_LENGTH + 1];
  if (formatImuDataReply(latestTiltAngleDegrees,
                         latestAccelerationX,
                         latestAccelerationY,
                         latestAccelerationZ,
                         replyBuffer,
                         sizeof(replyBuffer)) == true) {
    sendMqttToApp(replyBuffer);
  }
}

void handleGetImu() {
  if (imuEnabled == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_STOPPED_IMU);
    return;
  }
  if (hasValidImuValue == false) {
    updateImuSensor();
  }
  if (hasValidImuValue == false) {
    sendMqttToApp(REPLY_ERROR_SENSOR_FAILED_IMU);
    return;
  }
  publishImuValue();
}

// =====================================================================
// 九、主迴圈執行解析後的 MQTT 指令與定時推播
// =====================================================================
void executeParsedCommand(const ParsedMqttCommand& command) {
  if (command.action == COMMAND_ACTION_INVALID) {
    if (command.parseError == PARSE_ERROR_INVALID_PATH) {
      sendMqttToApp(REPLY_ERROR_INVALID_PATH);
    } else {
      sendMqttToApp(REPLY_ERROR_INVALID_COMMAND);
    }
    return;
  }

  if (command.action == COMMAND_ACTION_PING) {
    sendMqttToApp(REPLY_PONG);
    return;
  }

  if (command.action == COMMAND_ACTION_START_SENSOR) {
    if (command.sensorTarget == SENSOR_TARGET_MICROPHONE) {
      startMicrophoneSensor();
    } else if (command.sensorTarget == SENSOR_TARGET_PROXIMITY) {
      startProximitySensor();
    } else if (command.sensorTarget == SENSOR_TARGET_IMU) {
      startImuSensor();
    } else if (command.sensorTarget == SENSOR_TARGET_ALL) {
      // 啟動全部時，先啟動沒有硬體衝突的接近感測器與 IMU，最後再檢查麥克風。
      startProximitySensor();
      startImuSensor();
      startMicrophoneSensor();
    }
    return;
  }

  if (command.action == COMMAND_ACTION_STOP_SENSOR) {
    if (command.sensorTarget == SENSOR_TARGET_MICROPHONE) {
      stopMicrophoneSensor();
    } else if (command.sensorTarget == SENSOR_TARGET_PROXIMITY) {
      stopProximitySensor();
    } else if (command.sensorTarget == SENSOR_TARGET_IMU) {
      stopImuSensor();
    } else if (command.sensorTarget == SENSOR_TARGET_ALL) {
      stopMicrophoneSensor();
      stopProximitySensor();
      stopImuSensor();
    }
    return;
  }

  if (command.action == COMMAND_ACTION_GET_SENSOR) {
    if (command.sensorTarget == SENSOR_TARGET_MICROPHONE) {
      handleGetMicrophone();
    } else if (command.sensorTarget == SENSOR_TARGET_PROXIMITY) {
      handleGetProximity();
    } else if (command.sensorTarget == SENSOR_TARGET_IMU) {
      handleGetImu();
    } else if (command.sensorTarget == SENSOR_TARGET_ALL) {
      handleGetMicrophone();
      handleGetProximity();
      handleGetImu();
    }
    return;
  }

  if (command.action == COMMAND_ACTION_SHOW_IMAGE) {
    showSdCardImage(command.filePath);
    return;
  }

  if (command.action == COMMAND_ACTION_SHOW_STATUS_SCREEN) {
    switchToStatusScreen();
    return;
  }

  if (command.action == COMMAND_ACTION_PLAY_AUDIO) {
    playSdCardAudio(command.filePath);
    return;
  }

  if (command.action == COMMAND_ACTION_STOP_AUDIO) {
    stopAudioPlayback();
    return;
  }
}

void processOneQueuedMqttCommand() {
  if (incomingCommandQueue == nullptr) {
    return;
  }

  IncomingMqttMessage queuedMessage;
  BaseType_t receiveResult = xQueueReceive(incomingCommandQueue, &queuedMessage, 0);
  if (receiveResult != pdTRUE) {
    return;
  }

  ParsedMqttCommand parsedCommand = parseMqttCommand(queuedMessage.text, queuedMessage.length);
  executeParsedCommand(parsedCommand);
}

// 每 100 毫秒自動推送所有「已啟動」感測器的最新數值，V7RC 訂閱輸出頻道就能持續收到刷新。
void publishStartedSensorsIfDue() {
  unsigned long currentTime = millis();
  if (currentTime - lastSensorPublishTime < SENSOR_PUBLISH_INTERVAL_MS) {
    return;
  }
  lastSensorPublishTime = currentTime;

  if (mqttConnected.load() == false) {
    return;
  }

  if (microphoneEnabled == true && hasValidMicrophoneValue == true) {
    publishMicrophoneValue(true);
  }
  if (proximityEnabled == true && hasValidProximityValue == true) {
    publishProximityValue();
  }
  if (imuEnabled == true && hasValidImuValue == true) {
    publishImuValue();
  }
}

// =====================================================================
// 十、螢幕純文字狀態頁與藍牙小車編號
// =====================================================================
uint32_t computeRobotIdFromBluetoothMac() {
  uint8_t bluetoothMac[6];
  esp_read_mac(bluetoothMac, ESP_MAC_BT);
  uint32_t robotId = static_cast<uint32_t>(bluetoothMac[4]) * 256
                   + static_cast<uint32_t>(bluetoothMac[5]);
  return robotId;
}

void drawStatusScreen() {
  if (displayShowingImage == true) {
    return;
  }

  M5.Display.setTextSize(2);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(8, 8);
  M5.Display.println("V7RC BLE + MQTT      ");

  if (WiFi.status() == WL_CONNECTED) {
    M5.Display.println("WiFi: OK             ");
  } else {
    M5.Display.println("WiFi: Connecting...  ");
  }

  if (mqttConnected.load() == true) {
    M5.Display.println("MQTT: OK             ");
  } else {
    M5.Display.println("MQTT: Waiting...     ");
  }

  if (sdCardReady == true) {
    M5.Display.println("SD  : OK             ");
  } else {
    M5.Display.println("SD  : NOT READY      ");
  }

  M5.Display.println("---------------------");

  if (microphoneEnabled == true) {
    if (hasValidMicrophoneValue == true) {
      M5.Display.printf("MIC : ON  %-6d     \n", latestSoundLevel);
    } else {
      M5.Display.println("MIC : ON  ...        ");
    }
  } else {
    M5.Display.println("MIC : OFF            ");
  }

  if (proximityEnabled == true) {
    if (hasValidProximityValue == true) {
      M5.Display.printf("PROX: ON  %-6d     \n", latestProximityValue);
    } else {
      M5.Display.println("PROX: ON  ...        ");
    }
  } else {
    M5.Display.println("PROX: OFF            ");
  }

  if (imuEnabled == true) {
    if (hasValidImuValue == true) {
      M5.Display.printf("IMU : ON  %5.1f deg  \n", latestTiltAngleDegrees);
    } else {
      M5.Display.println("IMU : ON  ...        ");
    }
  } else {
    M5.Display.println("IMU : OFF            ");
  }

  if (audioPlaybackActive == true) {
    M5.Display.println("AUDIO: PLAYING       ");
  } else {
    M5.Display.println("AUDIO: IDLE          ");
  }

  statusScreenNeedsRedraw = false;
  lastStatusScreenRefreshTime = millis();
}

void updateStatusScreenIfNeeded() {
  bool wifiNowConnected = (WiFi.status() == WL_CONNECTED);
  if (wifiNowConnected != wifiWasConnected) {
    wifiWasConnected = wifiNowConnected;
    statusScreenNeedsRedraw = true;
    if (wifiNowConnected == true) {
      Serial.print("Wi-Fi 已連線，IP 位址：");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("Wi-Fi 已中斷，MQTT 暫停；藍牙遙控維持運作。");
    }
  }

  bool mqttNowConnected = mqttConnected.load();
  if (mqttNowConnected != mqttWasConnected) {
    mqttWasConnected = mqttNowConnected;
    statusScreenNeedsRedraw = true;
  }

  if (displayShowingImage == true) {
    return;
  }

  unsigned long currentTime = millis();
  if (statusScreenNeedsRedraw == true ||
      currentTime - lastStatusScreenRefreshTime >= STATUS_SCREEN_REFRESH_INTERVAL_MS) {
    drawStatusScreen();
  }
}

// =====================================================================
// 十一、開機準備 setup() 與主迴圈 loop()
// =====================================================================
void setup() {
  Serial.begin(115200);

  // 在各種周邊初始化完成之前，先讓馬達腳位保持低電位，防止開機暴衝。
  for (size_t motorIndex = 0; motorIndex < sizeof(motors) / sizeof(motors[0]); motorIndex = motorIndex + 1) {
    pinMode(motors[motorIndex].pinDir, OUTPUT);
    pinMode(motors[motorIndex].pinPwm, OUTPUT);
    digitalWrite(motors[motorIndex].pinDir, LOW);
    digitalWrite(motors[motorIndex].pinPwm, LOW);
  }

  // 必須先讓 internal_mic 與 internal_spk 為 true，M5Unified 才會登記 CoreS3 的音訊腳位。
  auto boardConfig = M5.config();
  boardConfig.internal_mic = true;
  boardConfig.internal_spk = true;
  boardConfig.internal_imu = true;
  boardConfig.internal_rtc = false;
  M5.begin(boardConfig);

  // 登記完硬體後，立刻關閉喇叭與麥克風，確保開機處於全部待機狀態。
  M5.Speaker.end();
  M5.Mic.end();

  M5.Display.setRotation(0);
  M5.Display.fillScreen(TFT_BLACK);

  // 預先計算水平基準向量的長度，供 IMU 傾斜角度換算使用。
  isValidAccelerationVector(
    LEVEL_ACCELERATION_X, LEVEL_ACCELERATION_Y, LEVEL_ACCELERATION_Z, &levelVectorLength);

  // 等待接近感測器供電穩定（只在開機執行一次）。
  delay(100);

  // 在 PSRAM 建立圖片畫布與音檔緩衝區，避免換圖或播音時反覆配置記憶體。
  imageCanvas.setPsram(true);
  imageCanvas.setColorDepth(16);
  if (imageCanvas.createSprite(DISPLAY_IMAGE_SIZE, DISPLAY_IMAGE_SIZE) != nullptr) {
    imageCanvasReady = true;
  } else {
    Serial.println("警告：PSRAM 圖片畫布建立失敗，切圖功能將無法使用。");
  }

  audioFileBuffer = static_cast<uint8_t*>(ps_malloc(MAXIMUM_AUDIO_FILE_SIZE));
  if (audioFileBuffer == nullptr) {
    Serial.println("警告：PSRAM 音檔緩衝區建立失敗，播音功能將無法使用。");
  }

  // 掛載記憶卡；即使沒有插入記憶卡也不會停機，藍牙與感測器仍可運作。
  SPI.begin(SD_PIN_SCK, SD_PIN_MISO, SD_PIN_MOSI, SD_PIN_CS);
  if (SD.begin(SD_PIN_CS, SPI, 25000000) == true) {
    sdCardReady = true;
    Serial.println("記憶卡掛載成功。");
  } else {
    sdCardReady = false;
    Serial.println("警告：未偵測到記憶卡或掛載失敗，切圖與播音將回傳錯誤。");
  }

  // 建立 MQTT 指令佇列（必須在啟動 MQTT 連線之前建立）。
  incomingCommandQueue = xQueueCreate(COMMAND_QUEUE_CAPACITY, sizeof(IncomingMqttMessage));

  // 啟動 Wi-Fi（背景連線，不阻塞藍牙遙控）。
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setSleep(false);

  // 啟動 V7RC 藍牙雙輪馬達遙控。
  robot.beginDifferential(computeRobotIdFromBluetoothMac(), robotOptions, 0, 1);

  // 啟動背景 MQTT 連線。
  beginMqttClient();

  drawStatusScreen();
  Serial.println("CoreS3 準備完成：藍牙遙控已就緒，三組感測器預設待機，等待 MQTT 指令。");
}

void loop() {
  // 1. 優先執行藍牙馬達控制與 1 秒逾時自動停車。
  robot.loop();

  // 2. 更新 CoreS3 內部狀態（已移除相機，內部匯流排不會衝突）。
  M5.update();

  // 3. 若音檔已經播完，立刻關閉喇叭釋放音訊硬體。
  updateAudioPlaybackStatus();

  // 4. 每次迴圈最多處理一筆來自 MQTT 的指令，避免大量指令卡住藍牙遙控。
  processOneQueuedMqttCommand();

  // 5. 更新已啟動的感測器數值（待機中的感測器會直接略過）。
  updateMicrophoneSensor();
  updateProximitySensor();
  updateImuSensor();

  // 6. 每 100 毫秒自動推送已啟動感測器的最新數值到輸出頻道。
  publishStartedSensorsIfDue();

  // 7. 若目前在文字狀態頁，定時更新螢幕顯示。
  updateStatusScreenIfNeeded();
}
