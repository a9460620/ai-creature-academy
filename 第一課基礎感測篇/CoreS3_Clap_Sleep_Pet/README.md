# 第一課：拍手驚醒電子寵物

拍一下手，讓睡覺中的電子寵物驚醒、發出生氣音效，再前進、後退、前進。這一課觀察「聲音輸入 → 判斷音量 → 表情、聲音與移動」的關係。

## Arduino IDE 設定

### 1. 開啟程式並選擇開發板

1. 開啟本資料夾中的 `CoreS3_Clap_Sleep_Pet.ino`，並保留同資料夾的 `V7RCStringRobot.h`。
2. 在 Arduino IDE 的「開發板管理員」確認已安裝 **esp32 by Espressif Systems**。本範例使用的版本為 **3.3.6**。
3. 在「工具 → 開發板 → esp32」選擇 **M5CoreS3**。

先選擇 `M5CoreS3`，再依下表設定工具選單。

### 2. 工具選單

| 項目 | 設定值 |
| --- | --- |
| 開發板 | **M5CoreS3** |
| 連接埠 | 選擇電腦實際連接 CoreS3 的連接埠 |
| USB CDC On Boot | Enabled |
| CPU Frequency | 240MHz (WiFi) |
| Core Debug Level | None |
| USB DFU On Boot | Disabled |
| Erase All Flash Before Sketch Upload | Disabled |
| Events Run On | Core 1 |
| Flash Mode | QIO 80MHz |
| Flash Size | 16MB (128Mb) |
| JTAG Adapter | Disabled |
| Arduino Runs On | Core 1 |
| USB Firmware MSC On Boot | Disabled |
| Partition Scheme | **16M Flash (3MB APP/9.9MB FATFS)** |
| PSRAM | **OPI PSRAM** |
| Upload Mode | UART0 / Hardware CDC |
| Upload Speed | 921600 |
| USB Mode | Hardware CDC and JTAG |

PSRAM 是 CoreS3 儲存圖片和音效時使用的額外記憶體，在工具選單選擇 **OPI PSRAM**。

### 3. 所需函式庫

在 Arduino IDE 的「管理程式庫」安裝下列教材使用的版本。

| 函式庫 | 教材使用版本 | 用途 |
| --- | --- | --- |
| M5Unified | 0.3.1 | 操作 CoreS3 的螢幕、麥克風及喇叭 |
| M5GFX | 0.3.1 | 顯示圖片 |
| V7RCRobot-ESP32 | 0.0.5 | 控制左右馬達 |
| NimBLE-Arduino | 2.5.1 | V7RCRobot-ESP32 的依賴 |
| ESP32Servo | 3.2.1 | V7RCRobot-ESP32 的依賴 |
| Adafruit NeoPixel | 1.15.5 | V7RCRobot-ESP32 的依賴 |

`SPI.h`、`SD.h` 和 `Arduino.h` 由 esp32 開發板套件提供，不需要另外安裝。

### 4. 序列監控

開啟「工具 → 序列埠監控窗」，速率選擇 **115200 baud**，就能查看程式狀態、錄音的最高音量及拍手門檻。

先依下方「放入 SD 卡」準備圖片與音效，再按 Arduino IDE 的「上傳」，將程式寫入 CoreS3。

## 互動流程

1. 開機預設睡覺，`ZzZz` → `zZzZ` → `ZzZz` 循環，每 500ms 切換一次。
2. 偵測到大聲音後驚醒，切換憤怒表情、播放憤怒音效，並讓小車依序前進 300ms、後退 500ms、再前進 800ms。
3. 小車停下，顯示想睡覺的表情 1 秒，再回到睡眠動畫。

## 圖片

範例提供四張 240×240 的表情圖片：

- 睡眠第一幀：`ZzZz`。
- 睡眠第二幀：`zZzZ`。
- 憤怒表情。
- 想睡覺的表情。

## 小車控制

程式跑在車上同一塊 CoreS3，由大聲音觸發 SRT 指令；左輪使用 GPIO9/8，右輪使用 GPIO17/18。

SRT 是小車使用的文字指令格式。把動作寫成一串文字，程式就能讀取並控制左右輪。

### SRT 指令怎麼讀

每筆指令由 `SRT`、四組四位數及結尾的 `#` 組成，共 20 個字元。例如：

```text
SRT 1500 1650 1500 1500 #
   通道1 通道2 通道3 通道4
```

上面加空格是方便閱讀，程式內的指令不能加空格：

| 動作 | 實際使用的 SRT 指令 |
| --- | --- |
| 前進（第二通道 1650） | `SRT1500165015001500#` |
| 後退（第二通道 1350） | `SRT1500135015001500#` |
| 停止 | `SRT1500150015001500#` |

第二組四位數控制前後：`1650` 前進、`1350` 後退、`1500` 停止。第一、第三、第四組都維持 `1500`。

指令放在 `.ino` 開頭的 `FORWARD_COMMAND`、`BACKWARD_COMMAND` 和 `STOP_COMMAND`，執行順序如下：

```cpp
robot.sendCommand(FORWARD_COMMAND);
delay(300);
robot.sendCommand(BACKWARD_COMMAND);
delay(500);
robot.sendCommand(FORWARD_COMMAND);
delay(800);
robot.sendCommand(STOP_COMMAND);
```

三段移動共 **1600ms（1.6 秒）**。停車後讓音效播完，再重新啟用麥克風，等待下一次聲音。

### 字串控制基底

`V7RCStringRobot.h` 負責把 SRT 字串指令轉成左右輪的動作。

```text
偵測到大聲音 → robot.sendCommand() → 原 V7RC 指令解析與通道換算 → 左右輪控制
```

在這個練習中，由麥克風聽到的聲音觸發整段移動。

## 麥克風與聲音門檻

麥克風操作參考 [M5 官方 CoreS3 麥克風 API](https://docs.m5stack.com/en/arduino/m5cores3/mic)，依序錄音、讀取數值並比較門檻。

1. 使用 `M5.Mic.begin()` 開始使用麥克風。
2. 使用 `M5.Mic.record()` 錄入 256 個聲音數值，取樣率為每秒 16000 次，約是 16ms 的聲音。
3. 等到 `M5.Mic.isRecording()` 變成 0，才開始讀取錄音陣列。
4. 用 `for` 迴圈取每個數值的絕對值，再找出最大值。
5. 最大值達到 `LOUD_SOUND_LEVEL` 才執行驚醒動作，預設門檻為 **4000**。

這是用來比較聲音大小的數值，單位不是分貝。從 115200 baud 的序列監控觀察「最大音量」：先記下安靜和拍手時的數字，再把 `LOUD_SOUND_LEVEL` 設在兩者之間。

同一次持續大聲音觸發一次；音量降回門檻以下，再拍手就能觸發下一輪。程式根據聲音大小決定何時驚醒。

麥克風和喇叭輪流工作：先停止收音、播放憤怒音效，停車顯示想睡表情至少 1 秒，等音效播完後再恢復收音。

## 電子寵物的生氣音效

程式的 `ANGRY_SOUND` 使用 `/Pet1/SE/anger_pet.wav`，是三段短促的遊戲電子提示音，中間各留 100ms 停頓，總長約 **1.87 秒**。格式已整理為 **PCM WAV、16000Hz、16-bit、單聲道**，可直接複製到 SD 卡使用。

音效取自 [Kenney Interface Sounds](https://kenney.nl/assets/interface-sounds) 的 `error_003`，經轉檔、音量調整及重複編排。來源以 CC0 授權公開。

將範例內的 `data/Pet1/SE/anger_pet.wav` 複製到 SD 卡的 `Pet1/SE/`，檔名保持 `anger_pet.wav`。更新 Arduino 程式不會自動更新 SD 卡內的音檔。

主音量設定為 **180**，範圍是 0～255；數字越大聲音越大。第 0 通道音量為 **255**。

## 閱讀程式的順序

- `setup()`：準備馬達、SD 卡、表情圖與音效，再開始錄音。
- `loop()`：檢查音量，達到門檻才呼叫 `wakeUpAndMove()`；其餘時間讓兩張睡眠圖交替。
- `readSoundLevel()`：錄一小段聲音，找出最大音量。
- `wakeUpAndMove()`：停止錄音、憤怒與前進／後退／前進三段動作、停車與想睡一秒，再回到睡眠。

## 動手改改看

1. 調整 `LOUD_SOUND_LEVEL`，比較安靜和拍手時的反應。
2. 改變前進、後退的時間，觀察寵物的動作。
3. 替換同路徑的圖片或音效，做出自己的寵物個性。

## 放入 SD 卡

1. 在這個 Arduino 範例的資料夾中，打開 `data`。
2. 將裡面的 **Pet1 整個資料夾**複製到 SD 卡最外層，也就是「根目錄」。
3. 打開 SD 卡，最外層放置 `Pet1`，裡面有 `Image` 和 `SE`。

```text
SD 卡根目錄/
└── Pet1/
    ├── Image/
    │   ├── sleep_1.png
    │   ├── sleep_2.png
    │   ├── anger.png
    │   └── sleepy.png
    └── SE/
        └── anger_pet.wav
```

### 資料夾位置與程式路徑

以下路徑都是相對於 SD 卡根目錄。程式裡開頭的 `/` 代表從 SD 卡最外層開始找。

| 用途 | SD 卡內相對位置 | 程式使用的路徑 |
| --- | --- | --- |
| 睡眠第一幀 | `Pet1/Image/sleep_1.png` | `/Pet1/Image/sleep_1.png` |
| 睡眠第二幀 | `Pet1/Image/sleep_2.png` | `/Pet1/Image/sleep_2.png` |
| 憤怒表情 | `Pet1/Image/anger.png` | `/Pet1/Image/anger.png` |
| 想睡表情 | `Pet1/Image/sleepy.png` | `/Pet1/Image/sleepy.png` |
| 憤怒音效 | `Pet1/SE/anger_pet.wav` | `/Pet1/SE/anger_pet.wav` |

例如：程式讀取 `/Pet1/Image/anger.png` 時，就是先找 SD 卡內的 `Pet1`，再進入 `Image`，最後開啟 `anger.png`。

回到 [教材總目錄](../../README.md)。
