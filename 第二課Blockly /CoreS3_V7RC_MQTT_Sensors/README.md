# 第二課共用 Arduino：感測器、表情與音效

第二課所有 Blockly 範例都使用本資料夾的 `CoreS3_V7RC_MQTT_Sensors.ino`。Arduino 程式負責讀取感測器、控制馬達、顯示圖片與播放音效；手機的 Blockly 積木負責安排操作規則。

## 先準備 CoreS3

1. 用 Arduino IDE 開啟 `CoreS3_V7RC_MQTT_Sensors.ino`，保留同資料夾的 `MqttCommandProtocol.h`。
2. 在程式開頭的 `WIFI_SSID`、`WIFI_PASSWORD` 填入自己的 Wi-Fi 名稱與密碼，使用 2.4 GHz Wi-Fi。
3. 依下表選擇開發板及工具設定，按「上傳」。
4. 開啟序列埠監控窗，速率選擇 **115200 baud**，查看 Wi-Fi 與 MQTT 連線狀態。

| 項目 | 設定值 |
| --- | --- |
| 開發板套件 | esp32 by Espressif Systems **3.3.6** |
| 開發板 | **M5CoreS3** |
| PSRAM | **OPI PSRAM** |
| Flash Size | **16MB (128Mb)** |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)** |
| 序列監控速率 | **115200 baud** |

程式庫使用 `M5Unified 0.3.1`、`M5GFX 0.3.1`、`V7RCRobot-ESP32 0.0.5`、`NimBLE-Arduino 2.5.1`、`ESP32Servo 3.2.1`、`Adafruit NeoPixel 1.15.5`。MQTT 使用 ESP32 套件提供的 `mqtt_client.h`。

## 手機與 CoreS3 怎麼溝通

- **BLE 藍牙**：傳送前進、後退和轉向指令。
- **Wi-Fi＋MQTT**：傳送感測器指令、感測數值、圖片與音效的檔案路徑。
- **SD 卡**：存放 CoreS3 顯示的圖片和播放的音效。

MQTT 的 Broker 是轉送訊息的伺服器，Topic 是訊息的頻道名稱。

| 項目 | 範例設定 |
| --- | --- |
| 左輪馬達 | GPIO 9、8 |
| 右輪馬達 | GPIO 17、18 |
| BLE 通道 | 第 1 通道前後（程式索引 0）、第 2 通道轉向（程式索引 1） |
| 公共 MQTT 伺服器 | `broker.emqx.io`，TCP 埠號 `1883` |
| 手機 → CoreS3 | `v7rc/cores3-sensors/to-esp32` |
| CoreS3 → 手機 | `v7rc/cores3-sensors/to-app` |

Arduino 與 Blockly 使用同一組伺服器、埠號和 Topic。分組上課時，每組使用自己的 Topic 名稱。

## 公共 MQTT 與手機更新延遲

**本範例使用公共 MQTT 時，已遇到更新速度限制，手機顯示感測數值會嚴重延遲。** CoreS3 設定每 **100 毫秒**傳送啟動中的感測器資料；手機畫面還要經過 MQTT 訊息轉送與接收，畫面更新速度與程式發送間隔是兩件事。

課堂建議使用**私人或自行架設的 MQTT 伺服器**。由老師提供伺服器位址、TCP 埠號與帳密，再同步填入 Arduino 的 `MQTT_HOST`、`MQTT_PORT`、登入設定，以及 Blockly 的 MQTT 設定；兩端使用相同的 Topic。

公共服務的連線資訊可查閱 [EMQX 公共 MQTT 伺服器說明](https://www.emqx.com/en/mqtt/public-mqtt5-broker)。

## 用指令操作感測器

指令以 `CMD:` 開頭、`#` 結尾，中間用逗號分隔。例如 `CMD:START,PROX#` 就是「啟動接近感測器」。

| 要做的事 | 指令範例 |
| --- | --- |
| 啟動麥克風 | `CMD:START,MIC#` |
| 啟動接近感測器 | `CMD:START,PROX#` |
| 啟動 IMU | `CMD:START,IMU#` |
| 啟動全部感測器 | `CMD:START,ALL#` |
| 停止全部感測器 | `CMD:STOP,ALL#` |
| 讀取一次接近數值 | `CMD:GET,PROX#` |
| 測試連線 | `CMD:PING#`，收到 `PONG` |

`MIC` 代表麥克風、`PROX` 代表接近感測器、`IMU` 代表慣性感測器。`STOP` 和 `GET` 也能搭配 `MIC`、`PROX`、`IMU` 或 `ALL`。

| 收到的文字 | 代表什麼 |
| --- | --- |
| `DATA:MIC,1250` | 麥克風音量值為 1250；數字用來比較聲音大小，單位不是分貝。 |
| `DATA:PROX,42` | 接近感測器讀值為 42；這是感測器數值，單位不是公分。 |
| `DATA:IMU,1.2,0.02,0.99,-0.01` | 依序為傾角 1.2 度，以及加速度 X、Y、Z。 |
| `OK:START,PROX` | 接近感測器已啟動。 |

## 切換圖片與播放音效

1. 將第一課拍手寵物範例的 [data/Pet1](../../第一課基礎感測篇/CoreS3_Clap_Sleep_Pet/data/Pet1) 複製到 SD 卡根目錄。
2. 將靠近換圖片練習使用的 [data/Pet2](../blockly/cores3-lesson/data/Pet2) 也複製到 SD 卡根目錄。
3. 圖片使用 **240×240 PNG**；音效使用 **16000Hz、16-bit、單聲道 PCM WAV**，檔案大小在 **192KB 以內**。

| 要做的事 | 指令範例 |
| --- | --- |
| 顯示憤怒表情 | `CMD:IMAGE,"/Pet1/Image/anger.png"#` |
| 顯示 QAQ 表情 | `CMD:IMAGE,"/Pet2/Image/qaq.png"#` |
| 回到文字狀態頁 | `CMD:IMAGE,STATUS#` |
| 播放憤怒音效 | `CMD:PLAY,"/Pet1/SE/anger_pet.wav"#` |
| 停止音效 | `CMD:STOP,AUDIO#` |

路徑開頭的 `/` 表示 SD 卡最外層，雙引號包住完整的檔案路徑。

### 麥克風與喇叭輪流使用

播放音效前先送出 `CMD:STOP,MIC#`；音效播放結束後，再送出 `CMD:START,MIC#` 繼續收音。也能先送出 `CMD:STOP,AUDIO#` 停止音效，再啟動麥克風。

## 看懂操作提示

| 手機收到的提示 | 下一步 |
| --- | --- |
| `ERROR:MIC_ACTIVE_PLAY_DISABLED` | 先停止麥克風，再播放音效。 |
| `ERROR:AUDIO_PLAYING_MIC_REJECTED` | 先停止音效，再啟動麥克風。 |
| `ERROR:SENSOR_STOPPED,PROX` | 先送出 `CMD:START,PROX#`，再查詢數值。 |
| `ERROR:FILE_NOT_FOUND` | 對照 SD 卡資料夾與指令中的檔名。 |
| `ERROR:SD_NOT_READY` | 插入準備好的 SD 卡，重新啟動 CoreS3。 |

回到 [第二課操作說明](../README.md)。
