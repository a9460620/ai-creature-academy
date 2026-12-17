/*
 * 大聲音驚醒電子寵物
 * 閱讀順序：先看 setup() 和 loop()，再看它們呼叫的函式。
 * 開機睡覺 → 大聲音驚醒 → 前進 300ms、後退 500ms、前進 800ms → 停車、想睡。
 * 馬達控制沿用 ESP32_Tank_V7RC_String_Control，使用 sendCommand() 執行字串。
 */
#include <Arduino.h>
#include <SPI.h>
#include <SD.h>
#include <M5Unified.h>
#include <esp_mac.h>
#include "V7RCStringRobot.h"

// 可以調整聲音門檻、喇叭音量及移動指令。
// 聲音門檻不是分貝，而是錄音數值的大小；門檻越高，越需要大聲才會觸發。
const int LOUD_SOUND_LEVEL = 4000;
const int SPEAKER_VOLUME = 180;
const char* FORWARD_COMMAND = "SRT1500165015001500#";
// 沿用目前實車的第二通道：1650 前進、1350 後退、1500 停止。
const char* BACKWARD_COMMAND = "SRT1500135015001500#";
const char* STOP_COMMAND = "SRT1500150015001500#";

// 每秒取樣 16000 次，每次錄 256 個數值，約是 16 毫秒的聲音。
const int SOUND_SAMPLE_RATE = 16000;
const int SOUND_SAMPLE_COUNT = 256;
int16_t soundSamples[SOUND_SAMPLE_COUNT];

// SD 卡接腳沿用現有 CoreS3 範例。
const int SD_SCK = 36;
const int SD_MISO = 35;
const int SD_MOSI = 37;
const int SD_CS = 4;

// 開頭的 / 表示從 SD 卡根目錄開始找，不是電腦上的檔案路徑。
const char* SLEEP_IMAGE_1 = "/Pet1/Image/sleep_1.png";
const char* SLEEP_IMAGE_2 = "/Pet1/Image/sleep_2.png";
const char* ANGRY_IMAGE = "/Pet1/Image/anger.png";
const char* SLEEPY_IMAGE = "/Pet1/Image/sleepy.png";
const char* ANGRY_SOUND = "/Pet1/SE/anger_pet.wav";

// 音效只在開機時讀取。依檔案大小使用 PSRAM，避免長音效占滿一般記憶體。
// 最多可放約六秒的 16000Hz、16-bit、單聲道 WAV。
const size_t MAXIMUM_SOUND_SIZE = 192 * 1024;
uint8_t* angrySoundData = nullptr;
size_t angrySoundSize = 0;

// 只用一張 240×240 的畫布準備下一張表情，不需要把四張圖全部預載。
M5Canvas faceImage(&M5.Display);

V7RCStringRobot robot;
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

bool readyToRun = false;
bool canReactToSound = true;
bool secondSleepImageIsShowing = false;
unsigned long lastSleepImageTime = 0;
unsigned long lastSoundMessageTime = 0;

// 出錯時先停車，再關閉錄音與播放，將原因顯示在螢幕和序列監控。
void showError(const char* message) {
  robot.sendCommand(STOP_COMMAND);
  robot.stop();
  readyToRun = false;
  M5.Mic.end();
  M5.Speaker.end();
  Serial.println(message);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_RED);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(8, 12);
  M5.Display.println(message);
}

// 先在畫布上讀完圖片，再送到螢幕；螢幕不會先變黑再慢慢畫圖。
// 這個函式只在車子停止時呼叫。
bool showImage(const char* path) {
  const int imageSize = 240;
  int x = (M5.Display.width() - imageSize) / 2;
  int y = (M5.Display.height() - imageSize) / 2;
  faceImage.fillSprite(TFT_BLACK);
  bool loaded = faceImage.drawPngFile(SD, path, 0, 0);
  if (loaded == false) {
    Serial.println(path);
    showError("PNG load failed");
    return false;
  }
  faceImage.pushSprite(x, y);
  return true;
}

// 將既有的憤怒 WAV 音效讀入陣列，檢查大小及基本格式。
bool loadAngrySound() {
  File soundFile = SD.open(ANGRY_SOUND, FILE_READ);
  if (!soundFile) {
    showError("WAV file missing");
    return false;
  }
  angrySoundSize = soundFile.size();
  if (angrySoundSize < 44 || angrySoundSize > MAXIMUM_SOUND_SIZE) {
    soundFile.close();
    showError("WAV size incorrect");
    return false;
  }
  // ps_malloc() 依檔案大小取得 PSRAM 空間，取得失敗就停車顯示錯誤。
  angrySoundData = static_cast<uint8_t*>(ps_malloc(angrySoundSize));
  if (angrySoundData == nullptr) {
    soundFile.close();
    showError("Sound buffer failed");
    return false;
  }
  size_t bytesRead = soundFile.read(angrySoundData, angrySoundSize);
  soundFile.close();
  if (bytesRead != angrySoundSize) {
    showError("WAV read failed");
    return false;
  }
  if (memcmp(angrySoundData, "RIFF", 4) != 0 ||
      memcmp(angrySoundData + 8, "WAVE", 4) != 0) {
    showError("Invalid WAV file");
    return false;
  }
  return true;
}

// 使用 M5 官方麥克風 API：錄一段聲音，等待完成後，再讀取聲音數值。
// 官方說明：https://docs.m5stack.com/en/arduino/m5cores3/mic
int readSoundLevel() {
  bool recordingStarted = M5.Mic.record(soundSamples, SOUND_SAMPLE_COUNT, SOUND_SAMPLE_RATE);
  if (recordingStarted == false) {
    showError("Microphone record failed");
    return -1;
  }
  while (M5.Mic.isRecording() > 0) {
    delay(1);
  }

  int largestSoundValue = 0;
  for (int sampleIndex = 0; sampleIndex < SOUND_SAMPLE_COUNT; sampleIndex = sampleIndex + 1) {
    // 先用 int 保存錄音值，範圍比 int16_t 大，才能處理 -32768 的絕對值。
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

// 這裡照動作發生的順序寫，不在移動期間讀卡或印出訊息。
void wakeUpAndMove() {
  // 先停麥克風，再開喇叭，避免錄到自己的憤怒音效。
  M5.Mic.end();
  if (showImage(ANGRY_IMAGE) == false) {
    return;
  }
  if (M5.Speaker.begin() == false) {
    showError("Speaker start failed");
    return;
  }
  // 每次重新開啟喇叭後，都明確設定主音量及播放通道的音量。
  M5.Speaker.setVolume(SPEAKER_VOLUME);
  M5.Speaker.setChannelVolume(0, 255);
  bool soundStarted = M5.Speaker.playWav(angrySoundData, angrySoundSize, 1, 0, true);
  if (soundStarted == false) {
    showError("Sound playback failed");
    return;
  }

  // 第一段：沿用第二通道 1650 的指令，前進 300 毫秒。
  if (robot.sendCommand(FORWARD_COMMAND) == false) {
    showError("Forward command failed");
    return;
  }
  delay(300);

  // 第二段：第二通道改為 1350，後退 500 毫秒。
  if (robot.sendCommand(BACKWARD_COMMAND) == false) {
    showError("Backward command failed");
    return;
  }
  delay(500);

  // 第三段：再次前進 800 毫秒，結束後立即停止。
  if (robot.sendCommand(FORWARD_COMMAND) == false) {
    showError("Forward command failed");
    return;
  }
  delay(800);
  if (robot.sendCommand(STOP_COMMAND) == false) {
    showError("Stop command failed");
    return;
  }
  Serial.print("音效已排入播放：");
  Serial.print(ANGRY_SOUND);
  Serial.print("，音量：");
  Serial.println(M5.Speaker.getVolume());

  // 停止指令已經執行，現在才讀取想睡表情並等待一秒。
  if (showImage(SLEEPY_IMAGE) == false) {
    return;
  }
  delay(1000);

  // 音效仍在播放時，等它播完再開麥克風，避免截斷尾音。
  while (M5.Speaker.isPlaying()) {
    delay(1);
  }

  // 先關喇叭，再重新開始錄音。
  M5.Speaker.end();
  if (M5.Mic.begin() == false) {
    showError("Microphone start failed");
    return;
  }
  if (showImage(SLEEP_IMAGE_1) == false) {
    return;
  }
  secondSleepImageIsShowing = false;
  lastSleepImageTime = millis();
}

void setup() {
  Serial.begin(115200);
  M5.begin();
  M5.Speaker.end();
  M5.Display.setRotation(0);
  M5.Display.fillScreen(TFT_BLACK);

  // 用原本的位址算法取得小車編號；讀取位址不會啟動 BLE。
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  uint32_t robotId = mac[4] * 256 + mac[5];
  robot.beginDifferential(robotId, robotOptions, 0, 1);
  if (robot.sendCommand(STOP_COMMAND) == false) {
    showError("Stop command failed");
    return;
  }

  // 開機時建立一次畫布。之後換表情，只把畫好的結果送到螢幕。
  faceImage.setPsram(true);
  faceImage.setColorDepth(16);
  if (faceImage.createSprite(240, 240) == nullptr) {
    showError("Image buffer failed");
    return;
  }

  SPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  if (SD.begin(SD_CS, SPI, 25000000) == false) {
    showError("SD card mount failed");
    return;
  }

  // 開機先確認四張圖片都放在指定位置。
  const char* imagePaths[] = {SLEEP_IMAGE_1, SLEEP_IMAGE_2, ANGRY_IMAGE, SLEEPY_IMAGE};
  for (int imageIndex = 0; imageIndex < 4; imageIndex = imageIndex + 1) {
    if (SD.exists(imagePaths[imageIndex]) == false) {
      Serial.println(imagePaths[imageIndex]);
      showError("PNG file missing");
      return;
    }
  }
  if (loadAngrySound() == false) {
    return;
  }
  if (showImage(SLEEP_IMAGE_1) == false) {
    return;
  }
  M5.Speaker.setVolume(SPEAKER_VOLUME);
  if (M5.Mic.begin() == false) {
    showError("Microphone start failed");
    return;
  }
  lastSleepImageTime = millis();
  readyToRun = true;
  Serial.println("電子寵物已開始睡覺，偵測到大聲音才會移動");
}

void loop() {
  if (readyToRun == false) {
    delay(10);
    return;
  }
  M5.update();
  robot.loop();

  int soundLevel = readSoundLevel();
  if (soundLevel < 0) {
    return;
  }

  // 每隔 250 毫秒顯示一次音量及門檻，方便從序列監控觀察。
  if (millis() - lastSoundMessageTime >= 250) {
    Serial.print("最大音量：");
    Serial.print(soundLevel);
    Serial.print("，觸發門檻：");
    Serial.println(LOUD_SOUND_LEVEL);
    lastSoundMessageTime = millis();
  }

  // 音量低於門檻，才允許下一次大聲音再次觸發。
  if (soundLevel < LOUD_SOUND_LEVEL) {
    canReactToSound = true;
  }
  if (soundLevel >= LOUD_SOUND_LEVEL && canReactToSound == true) {
    canReactToSound = false;
    wakeUpAndMove();
    return;
  }

  // 睡眠圖片每半秒交替一次，用完整的 if / else 清楚寫出兩種情況。
  if (millis() - lastSleepImageTime >= 500) {
    if (secondSleepImageIsShowing == true) {
      if (showImage(SLEEP_IMAGE_1) == false) {
        return;
      }
      secondSleepImageIsShowing = false;
    } else {
      if (showImage(SLEEP_IMAGE_2) == false) {
        return;
      }
      secondSleepImageIsShowing = true;
    }
    lastSleepImageTime = millis();
  }
}
