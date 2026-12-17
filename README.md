# AI 生物訓練學院：第一課至第四課

這份教材帶你做出會感受環境、改變表情和移動的電子寵物。第一課認識感測器，第二課用 Blockly 積木設計規則，第三課觀察 AI 辨識，第四課改變拍攝條件、比較辨識結果。

使用 **M5Stack CoreS3＋DRV8833＋兩顆 N20 馬達**，搭配 **V7RC App** 操作小車、讀取感測器、控制表情，並從相機影像觀察 AI 的判斷。

## 程式來源與實測說明

教材中的程式碼以作者提供的基本框架為基礎，再使用 **Codex 或 Antigravity** 協助補齊功能與實作細節。

所有課程範例均已由作者在實際設備上測試，確認可正常運作。

## 從哪裡開始

| 課程 | 教材 | 學習重點 |
| --- | --- | --- |
| 第一課：認識感測 | [拍手驚醒電子寵物](第一課基礎感測篇/CoreS3_Clap_Sleep_Pet/README.md) | 聲音輸入、條件判斷、表情、音效與移動。 |
| 第一課：控制小車 | [BLE 遙控](第一課基礎感測篇/ESP32_Tank_V7RC_BLE_Control/ESP32_Tank_V7RC_BLE_Control.ino)、[字串指令控制](第一課基礎感測篇/ESP32_Tank_V7RC_String_Control/ESP32_Tank_V7RC_String_Control.ino) | 認識前進、後退和停止指令。 |
| 第二課：Blockly 規則 | [第二課操作說明](第二課Blockly%20/README.md) | 順序、重複、變數、IF／ELSE，以及感測器與手機互動。 |
| 第三課：觀察 AI 判斷 | [第三課操作說明](第三課和第四課-AI模型/README.md#第三課觀察-ai-如何找出人物) | 人物辨識、模型選擇、綠框與信心度門檻。 |
| 第四課：改變條件觀察 AI | [第四課操作說明](第三課和第四課-AI模型/README.md#第四課改變條件比較辨識結果) | 改變角度、遮擋與背景，一次改一件事並記錄結果。 |

第二課的所有 Blockly 範例共用課程內的 `CoreS3_V7RC_MQTT_Sensors.ino`。先上傳這份 Arduino 程式，再匯入不同的積木檔案。

第三、四課共用 [CoreS3 相機程式](第三課和第四課-AI模型/CoreS3_V7RC_WiFi_Camera/README.md) 與 [AI 辨識積木](第三課和第四課-AI模型/blockly/README.md)。CoreS3 透過 Wi-Fi 傳送影像，手機上的 V7RC App 執行 AI 辨識並顯示結果。

從第二課進入第三課時，將 CoreS3 改為上傳相機程式；第三課進入第四課時，沿用相同的程式和積木。

## 設備清單

### 主控板與小車設備

| 設備 | 數量 | 規格與用途 |
| --- | --- | --- |
| M5Stack CoreS3 | 1 台 | 主控板，採用 ESP32-S3，16MB Flash、8MB PSRAM，自帶電池；負責馬達控制、BLE 通訊與內建周邊操作。 |
| DRV8833 馬達驅動模組 | 1 組 | 雙路 H 橋，分別控制左右兩顆直流馬達的正反轉與速度。 |
| N20 直流減速馬達 | 2 顆 | 左右輪各一顆；額定 6V、100 RPM（6V）。 |
| 9V 電池與電池盒 | 1 組 | 提供馬達驅動板電源。 |
| USB Type-C 資料線 | 1 條 | 連接電腦與 CoreS3，進行燒錄與序列監控。 |
| microSD 記憶卡 | 1 張 | 儲存文字、PNG 圖片與 WAV 音效。 |
| 接線／杜邦線 | 依需求 | 連接 CoreS3、DRV8833 與馬達，並讓控制板、驅動板及馬達電源共地。 |
| 雙輪車體、輪組與固定零件 | 1 組 | 安裝主控板、馬達與電源。 |

本教材使用 **CoreS3／ESP32-S3**，Arduino IDE 的開發板選擇 **M5CoreS3**。

### CoreS3 內建元件

下列元件已整合在 CoreS3，不需要另外購買同類模組。

| 元件 | 型號／規格 | 教學用途 |
| --- | --- | --- |
| LCD 與觸控螢幕 | 2.0 吋、320 × 240、電容式觸控 | 顯示文字與表情圖片，可透過觸控或程式切換內容。 |
| 相機 | GC0308，30 萬畫素 | 拍照、顯示影像與 Wi-Fi 相機串流。 |
| 接近／環境光感測器 | LTR-553ALS-WA | 觀察手部靠近與環境光變化，觸發互動。 |
| 六軸 IMU | BMI270，加速度計與陀螺儀 | 讀取三軸加速度及角速度，判斷傾斜與轉動。 |
| 三軸磁力計 | BMM150 | 讀取磁場資料，延伸方向感測練習。 |
| 麥克風 | 雙麥克風，搭配 ES7210 音訊晶片 | 讀取音訊，觀察安靜、說話與拍手時的音量變化。 |
| 喇叭 | 1W，搭配 AW88298 擴大器 | 播放提示音、WAV 音效與音樂。 |
| microSD 卡槽 | 需另外插入記憶卡 | 讀寫檔案、載入圖片及音效。 |

規格來源：[M5Stack CoreS3 官方文件](https://docs.m5stack.com/en/core/CoreS3)。本清單以具備相機與感測器的 CoreS3 為準。

### 開發與連線設備

| 設備 | 用途 |
| --- | --- |
| 電腦 | 本專案使用 macOS，搭配 Arduino IDE 撰寫、編譯與燒錄 C++ 程式。 |
| iOS 或 Android 手機 | 安裝 V7RC App，進行 BLE 遙控與相關教學操作。 |
| 支援 2.4 GHz 的 Wi-Fi 路由器或熱點 | 第二課使用 MQTT；第三、四課傳送相機影像。CoreS3 連接 2.4 GHz Wi-Fi，觀看相機的手機與 CoreS3 位於同一個區網。 |

## V7RC App 下載

| 平台 | 商店連結 |
| --- | --- |
| iOS | [V7RC — App Store（台灣）](https://apps.apple.com/tw/app/v7rc/id1390983964) |
| Android | [V7RC — Google Play](https://play.google.com/store/apps/details?id=com.v7idea.v7rcliteandroidsdkversion) |

官方網站：[V7RC](https://www.v7rc.io/)。

BLE 雙輪遙控範例使用 **BLE／Bluetooth** 控制馬達，裝置名稱以 `V7RC-TANK` 開頭。第一課的拍手寵物會自行發出移動指令；第二課的感測器與圖片控制透過 MQTT 傳送指令；第三、四課的 AI 積木讓小車停在原地，觀察影像中的人物辨識結果。

## 使用程式庫

| 程式庫 | 使用範圍 | 用途與來源 |
| --- | --- | --- |
| V7RCRobot-ESP32 | 小車控制教材 | 小車控制與 V7RC BLE 通訊：[GitHub 原始碼與說明](https://github.com/v7rc/V7RCRobot-ESP32)。 |
| M5Unified | 第一課至第四課 | 操作 CoreS3 螢幕與內建周邊：[官方 GitHub](https://github.com/m5stack/M5Unified)。 |
| M5GFX | M5Unified 的必要依賴 | 提供顯示與繪圖功能：[官方 GitHub](https://github.com/m5stack/M5GFX)。 |
| M5CoreS3 | 官方範例參考 | 參考 CoreS3 專用周邊及相機的初始化方式：[官方相機範例](https://github.com/m5stack/M5CoreS3/blob/main/examples/Basic/camera/camera.ino)。 |

V7RCRobot-ESP32 搭配 `NimBLE-Arduino`、`ESP32Servo` 與 `Adafruit NeoPixel` 使用；安裝 M5Unified 時也一併安裝 M5GFX。各範例的 README 列出教材使用的版本。`WiFi.h`、`SPI.h`、`SD.h` 由 Arduino-ESP32 開發板套件提供。

## 開發過程中參考的官方文件

### M5Stack／CoreS3

| 主題 | 來源 |
| --- | --- |
| 硬體規格、接腳與內建元件 | [CoreS3 官方產品文件](https://docs.m5stack.com/en/core/CoreS3) |
| Arduino 開發環境與入門 | [CoreS3 Arduino Quick Start](https://docs.m5stack.com/en/arduino/m5cores3/program) |
| SD 卡與圖片讀取 | [CoreS3 SDcard 範例](https://docs.m5stack.com/en/arduino/m5cores3/sdcard) |
| 觸控操作 | [CoreS3 Touch 範例](https://docs.m5stack.com/en/arduino/m5cores3/touch) |
| 喇叭與提示音 | [CoreS3 Speaker 範例](https://docs.m5stack.com/en/arduino/m5cores3/speaker) |
| 接近與環境光感測 | [CoreS3 LTR553 範例](https://docs.m5stack.com/en/arduino/m5cores3/ltr553) |
| IMU 加速度與陀螺儀 | [CoreS3 IMU 範例](https://docs.m5stack.com/en/arduino/m5cores3/imu) |
| 麥克風 | [CoreS3 Mic 範例](https://docs.m5stack.com/en/arduino/m5cores3/mic) |
| 相機初始化與取像 | [M5CoreS3 官方相機範例](https://github.com/m5stack/M5CoreS3/blob/main/examples/Basic/camera/camera.ino) |

### ESP32／Espressif

| 主題 | 來源 |
| --- | --- |
| Arduino-ESP32 入門與支援晶片 | [Getting Started](https://docs.espressif.com/projects/arduino-esp32/en/latest/getting_started.html) |
| Arduino IDE 安裝 ESP32 開發板套件 | [Installing Arduino-ESP32](https://docs.espressif.com/projects/arduino-esp32/en/latest/installing.html) |
| Wi-Fi 相機網頁服務 | [官方 CameraWebServer 範例](https://github.com/espressif/arduino-esp32/blob/master/libraries/ESP32/examples/Camera/CameraWebServer/CameraWebServer.ino) |

相機範例需依 CoreS3 的 GC0308 與實際接腳設定使用；ESP32 CameraWebServer 作為網路相機實作參考。

