# 第二課：用 Blockly 設計電子寵物的規則

第一課讓電子寵物聽見聲音並產生反應。這一課改用積木決定「什麼時候做、做幾次、符合什麼條件才做」。

## 先上傳共用的 Arduino 程式

**本課所有 Blockly 範例都搭配本資料夾的 [CoreS3_V7RC_MQTT_Sensors.ino](CoreS3_V7RC_MQTT_Sensors/CoreS3_V7RC_MQTT_Sensors.ino)。** 切換積木範例時，CoreS3 繼續使用同一份 Arduino 程式。

1. 用 Arduino IDE 開啟這份 `.ino`，並保留同資料夾的 `MqttCommandProtocol.h`。
2. 在程式開頭的 `WIFI_SSID`、`WIFI_PASSWORD` 填入課堂的 Wi-Fi 名稱與密碼，使用 2.4 GHz Wi-Fi。
3. 依照 [Arduino 設定說明](CoreS3_V7RC_MQTT_Sensors/README.md) 選擇 M5CoreS3 並上傳。
4. 開啟 [V7RC Blockly 編輯器](https://blocky.v7rc.io/)，一次匯入一份 XML，再用 V7RC App 載入執行。

## 三個練習

| 練習 | 操作結果 | 學習重點 |
| --- | --- | --- |
| [感測器與表情音效按鈕](blockly/cores3-mqtt-sensors/README.md) | 用按鈕讀取感測器、切換圖片與播放音效。 | 事件、發送指令、接收資料；使用 MQTT。 |
| [小車跳格子](blockly/cores3-lesson/README.md#1-小車跳格子) | 按 L1，前進與停止交替，重複指定次數；L4 停止。 | 順序、時間、重複、變數；使用 BLE 控制。 |
| [靠近換圖片](blockly/cores3-lesson/README.md#2-靠近換圖片) | 手靠近顯示 QAQ，離開後恢復發呆。 | 感測值、門檻、IF／ELSE；使用 MQTT。 |

圖片與音效依各練習說明，從 `data` 複製到 CoreS3 的 SD 卡。

## MQTT 是什麼

MQTT 是手機和 CoreS3 傳遞訊息的方法。Broker 是負責轉送訊息的伺服器，Topic 是訊息的頻道名稱。

```text
手機送出指令 → MQTT 伺服器 → CoreS3 執行
手機顯示數值 ← MQTT 伺服器 ← CoreS3 傳送感測資料
```

| 設定 | 範例值 |
| --- | --- |
| 公共 MQTT 伺服器 | `broker.emqx.io`，TCP 埠號 `1883` |
| 手機 → CoreS3 | `v7rc/cores3-sensors/to-esp32` |
| CoreS3 → 手機 | `v7rc/cores3-sensors/to-app` |

手機與 Arduino 使用相同的伺服器、埠號和 Topic。分組上課時，每組使用自己的 Topic 名稱。

## 公共 MQTT 與手機更新延遲

**本範例使用公共 MQTT 時，已遇到更新速度限制，手機顯示感測數值會嚴重延遲。** CoreS3 的發送間隔設定為 **100 毫秒**，這是程式送出資料的間隔，手機畫面仍受 MQTT 訊息轉送與接收速度影響。

課堂建議使用**私人或自行架設的 MQTT 伺服器**，讓課程使用自己的服務。由老師提供伺服器位址、TCP 埠號與帳密，再同步填入 Arduino 與 Blockly 的 MQTT 設定。伺服器仍是同一個轉送角色，兩個 Topic 的方向也相同。

觀察時先移動手、再看手機數值與表情的變化；把傳輸延遲和積木的判斷條件分開觀察。

## 為什麼資料交換選 MQTT

改用 BLE，手機就能直接和 CoreS3 溝通，省去公共 MQTT 伺服器的轉送，避開這次使用公共 MQTT 時的巨大延遲。不過，課堂還要考慮每次能傳多少資料，以及指令是否容易閱讀。

### BLE 預設單筆資料為 20 位元組

手機和 CoreS3 連線時，會先決定一次能傳多少資料，這個長度稱為 MTU。使用預設 MTU 23 時，一般單次寫入或通知可放入 **20 位元組（bytes）**的資料。位元組用來計算資料大小；這份教材的英文和數字各占 1 個位元組，中文字會占用多個位元組。[BLE 資料長度說明](https://docs.silabs.com/btmesh/10.2.0/bluetooth-mesh-for-android-and-ios-adk/04-resources)

例如，這份教材的切圖指令：

```text
CMD:IMAGE,"/Pet1/Image/anger.png"#
```

完整指令共有 **34 位元組**，已超過預設的 20 位元組。要透過 BLE 傳送，就要另外協商更大的 MTU，或把指令拆成幾段，再由接收端組回來。

### 不同手機的長度設定不同

手機、作業系統、App 和 CoreS3 共同決定連線能使用的資料長度。不同手機支援的上限與協商方式不同，課堂上不容易統一每次發送的長度。Android 提供 [MTU 協商](https://developer.android.com/reference/android/bluetooth/BluetoothGatt#requestMtu(int))；iOS 則可查詢[單次寫入長度](https://developer.apple.com/documentation/corebluetooth/cbperipheral/maximumwritevaluelength(for:))。

### 保留學生看得懂的完整指令

教材保留 `CMD:START,PROX#`、`CMD:IMAGE,"/Pet1/Image/anger.png"#` 這類能看出動作和參數的指令，讓同學容易理解「啟動什麼、顯示哪張圖片」。若為了塞進 20 位元組而改成難懂的縮寫，就會增加閱讀和學習的負擔。

因此，本課使用 **BLE 傳送小車的短控制指令，MQTT 交換感測資料、圖片路徑與音效指令**；課堂 MQTT 建議採用私人或自行架設的伺服器。

回到 [教材總目錄](../README.md)。
