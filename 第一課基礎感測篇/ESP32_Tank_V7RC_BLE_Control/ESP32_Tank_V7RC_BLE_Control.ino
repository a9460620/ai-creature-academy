#include <Arduino.h>
#include <V7RCCar-esp32.h>
#include <esp_mac.h>

namespace {

V7RCCarRobot robot;

// 每組依序為 IN1、IN2 與方向反相設定，左右輪分別使用 PORT B、PORT C。
V7RC_DCMotorConfig motors[] = {
  {9, 8, false},    // 左輪接 DRV8833 IN1、IN2
  {17, 18, false},  // 右輪接 DRV8833 IN3、IN4
};

V7RCCarRobotOptions robotOptions = {
  .bleBaseName = "V7RC-TANK",
  .motors = motors,
  .numMotors = sizeof(motors) / sizeof(motors[0]),
  .differentialThrottleChannel = 0,
  .differentialSteerChannel = 1,
};

uint32_t robotIdFromBleMac() {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  return ((uint32_t)mac[4] << 8) | mac[5];
}

}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("啟動 CoreS3 雙輪 BLE 遙控");
  Serial.println("ch0=前後，ch1=轉向；左輪 GPIO9/8，右輪 GPIO17/18");

  robot.beginDifferential(robotIdFromBleMac(), robotOptions, 0, 1);
}

void loop() {
  robot.loop();
}
