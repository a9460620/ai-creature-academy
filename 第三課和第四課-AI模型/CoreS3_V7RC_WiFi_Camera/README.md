# BLE 遙控小車與 Wi-Fi 即時相機

用手機上的 V7RC App 遙控雙輪小車，並同步觀看 CoreS3 內建相機拍到的即時畫面。

這是**第三、四課共用的 Arduino 程式**。完成相機連線後，匯入本課的 [AI 辨識積木](../blockly/README.md)，由手機上的 V7RC App 辨識影像中的人物。第三課觀察模型的判斷，第四課改變拍攝條件並比較結果；課程步驟見 [第三、四課操作說明](../README.md)。

這份相機程式取代第二課的 MQTT 感測器程式。第三、四課透過區網直接傳送影像，沿用同一份 Arduino 程式。

這份程式把遙控和相機分成兩條連線，讓小車操作更直接：

| 功能 | 使用的連線 | 說明 |
| --- | --- | --- |
| 小車前進、後退與轉向 | BLE 藍牙 | 手機直接傳送控制指令給 CoreS3 |
| 即時相機畫面 | Wi-Fi（HTTP MJPEG 串流） | CoreS3 連續送出 JPEG 圖片，手機播放成即時影像 |

BLE 藍牙與 Wi-Fi 各自獨立運作。Wi-Fi 中斷時，相機畫面暫停，BLE 遙控維持運作。

## 接線方式

左右兩顆馬達接在 DRV8833 馬達驅動板的輸出端，CoreS3、DRV8833 與馬達電源共地（三者的 GND 接在一起）。

| 項目 | 接腳／通道設定 |
| --- | --- |
| 左輪馬達 | GPIO 9、8 |
| 右輪馬達 | GPIO 17、18 |
| 前後（油門） | 第 1 通道，程式索引 `0` |
| 左右轉向 | 第 2 通道，程式索引 `1` |

## Arduino IDE 設定

### 1. 開發板與工具選單

在 Arduino IDE 的「開發板管理員」安裝 **esp32 by Espressif Systems 3.3.6**，接著到「工具 → 開發板 → esp32」選擇 **M5CoreS3**，再照下表設定工具選單：

| 項目 | 設定值 |
| --- | --- |
| 開發板 | **M5CoreS3** |
| PSRAM | **OPI PSRAM** |
| Flash Size | **16MB (128Mb)** |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)** |
| 序列監控速率 | **115200 baud** |

**PSRAM** 是 CoreS3 內建的額外記憶體，這份程式把相機拍到的畫面暫存在 PSRAM，所以在工具選單選擇 **OPI PSRAM**。

### 2. 所需函式庫

在 Arduino IDE 的「管理程式庫」安裝下列版本：

| 函式庫 | 版本 | 用途 |
| --- | --- | --- |
| M5Unified | 0.3.1 | 操作 CoreS3 螢幕與內建硬體設定 |
| M5GFX | 0.3.1 | `M5Unified` 的顯示依賴 |
| V7RCRobot-ESP32 | 0.0.5 | 接收 V7RC BLE 指令並驅動左右馬達 |
| NimBLE-Arduino | 2.5.1 | `V7RCRobot-ESP32` 的藍牙依賴 |
| ESP32Servo | 3.2.1 | `V7RCRobot-ESP32` 的依賴 |
| Adafruit NeoPixel | 1.15.5 | `V7RCRobot-ESP32` 的依賴 |

`WiFi.h`、`esp_camera.h`、`esp_http_server.h`、`img_converters.h` 和 `esp_mac.h` 由 `esp32` 開發板套件提供，不需另外安裝。

## 上傳程式

1. 用 Arduino IDE 開啟本資料夾的 `CoreS3_V7RC_WiFi_Camera.ino`。
2. 找到程式最前面的 `WIFI_SSID` 和 `WIFI_PASSWORD`，在雙引號內填入 **2.4 GHz Wi-Fi** 的名稱與密碼：

```cpp
constexpr const char* WIFI_SSID = "你的Wi-Fi名稱";
constexpr const char* WIFI_PASSWORD = "你的Wi-Fi密碼";
```

3. 依上表選好開發板和工具選單，按下「上傳」。
4. 開機後，CoreS3 螢幕先顯示 `WiFi connecting...`；連上 Wi-Fi 後，螢幕和序列埠監控窗（**115200 baud**）會顯示相機網址：

```text
http://開發板IP:81/stream
```

分享程式碼前，先把 `WIFI_SSID` 與 `WIFI_PASSWORD` 改回空字串 `""`。

## 用手機控制小車與看相機

以下先練習手動遙控與觀看影像。執行第三、四課的 AI 積木時，讓小車停在原地，專心觀察辨識結果。

1. 手機與 CoreS3 連到同一個區域網路。
2. 開啟 V7RC App，連線方式選擇 **BLE／Bluetooth**，連接名稱以 `V7RC-TANK` 開頭的裝置。
3. 在 V7RC App 的**控制中心**將影像來源設為 **IP Camera／HTTP MJPEG**，網址填入 CoreS3 螢幕顯示的 `http://開發板IP:81/stream`。
4. 一次只開一個影像觀看畫面。用手機瀏覽器打開串流網址看完後，先關閉瀏覽器分頁，再回到 V7RC App 觀看。
5. 操作前後與轉向，觀察小車移動時相機畫面的變化。

## 閱讀程式的順序

照著下面五個部分看程式碼，就能掌握整個運作流程：

- `setup()`：先把馬達接腳設為低電位，讓小車在開機初始化期間保持靜止；接著啟動螢幕與相機、連上 Wi-Fi、啟動 `81` 埠影像伺服器，最後開啟 BLE 遙控。
- `loop()`：持續呼叫 `robot.loop()` 處理 BLE 遙控與失聯保護；Wi-Fi 連線狀態改變時，同步更新螢幕顯示。
- `beginCamera()`：設定 CoreS3 內建 GC0308 相機接腳，以 `QVGA（320 × 240）` 解析度取像，把畫面存放在 PSRAM。
- `beginCameraServer()` 與 `streamHandler()`：開啟 HTTP 伺服器並建立 `/stream` 網址，不斷拍照、轉成 JPEG 圖片（品質 `70`）傳給手機，每張之間休息 `25ms`，把運算時間留給小車遙控。
- `showAddress()`：在 CoreS3 螢幕顯示遙控模式、Wi-Fi 連線狀態與相機串流網址。

## 動手試試看

1. 用 V7RC App 遙控小車前進、後退和轉彎，同步觀察相機即時畫面。
2. 在 `streamHandler()` 中找到 `frame2jpg(frame, 70, &jpeg, &length)`，把品質數值 `70` 改成 `40` 或 `90`，重新上傳並比較畫面清晰度與流暢度。
3. 關閉 Wi-Fi 熱點，觀察相機畫面暫停後，BLE 遙控依然維持小車操作。

## 參考來源

- [M5Stack CoreS3 官方相機範例](https://github.com/m5stack/M5CoreS3/blob/main/examples/Basic/camera/camera.ino)
- [M5Stack GC0308 初始化](https://github.com/m5stack/M5CoreS3/blob/main/src/utility/GC0308.cpp)
- [Espressif CameraWebServer](https://github.com/espressif/arduino-esp32/tree/master/libraries/ESP32/examples/Camera/CameraWebServer)
- [BLE 雙輪遙控範例](../../第一課基礎感測篇/ESP32_Tank_V7RC_BLE_Control/ESP32_Tank_V7RC_BLE_Control.ino)
