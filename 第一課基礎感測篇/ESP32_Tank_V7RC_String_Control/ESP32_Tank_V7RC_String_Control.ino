/*
 * 字串移動測試：沿用原車的左右輪接線與全部指令行為。
 * 仍需已安裝的 V7RCRobot-ESP32 及其依賴。
 * 上傳後打開序列監控，速率選 115200，輸入一筆完整指令（最後要有 #）。
 * 前進：SRT1650150015001500#
 * 後退：SRT1350150015001500#
 * 停止：SRT1500150015001500#
 * 若超過 1 秒沒收到新的移動指令，會沿用原程式的逾時停車。
 */
#include <Arduino.h>
#include <esp_mac.h>
#include "V7RCStringRobot.h"

V7RCStringRobot robot;

// 沿用原車接線：左輪 GPIO9/8，右輪 GPIO17/18，兩輪皆不反相。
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

// 沿用參考程式，從藍牙位址取得小車編號。
uint32_t robotIdFromBleMac() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  return (static_cast<uint32_t>(mac[4]) << 8) | mac[5];
}

void setup() {
  Serial.begin(115200);
  robot.beginDifferential(robotIdFromBleMac(), robotOptions, 0, 1);
  robot.sendCommand("SRT1500150015001500#");
  Serial.println("字串控制已啟動，請輸入指令，最後加上 #");
}

void loop() {
  // 這裡示範從序列監控收集文字，每遇到 # 就執行一筆指令。
  static char command[64];
  static size_t length = 0;
  static bool discard = false;
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    // 忽略指令之間的換行，序列監控有沒有設定換行都可以。
    if ((c == '\r' || c == '\n') && length == 0 && !discard) continue;
    if (discard) {
      if (c == '#') discard = false;
      continue;
    }
    if (length >= sizeof(command) - 2) {
      length = 0;
      discard = c != '#';
      robot.stop();
      Serial.println("指令太長，已停車，請重新輸入");
      continue;
    }
    command[length++] = c;
    if (c == '#') {
      command[length] = '\0';
      const bool accepted = robot.sendCommand(command);
      Serial.println(accepted ? "已執行指令" : "無法解析指令");
      length = 0;
    }
  }

  // 必須持續更新，逾時停車、伺服馬達與燈光才會運作。
  robot.loop();

  // 若要直接在程式內測試，可以呼叫以下方式（不用序列傳送）：
  // robot.sendCommand("SRT1500165015001500#");
  // robot.sendCommand("SRT1500150015001500#");
  // HEX／DEG 使用 robot.sendCommand(data, length)，data 是完整位元組陣列。
}
