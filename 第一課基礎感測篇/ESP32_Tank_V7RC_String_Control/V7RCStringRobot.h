#pragma once

/*
 * 從已安裝的 V7RCRobot-ESP32 0.0.5 的 legacy/V7RCServoDriver.cpp 複製控制流程。
 * 授權沿用原函式庫的 GNU GPL v3，原授權文件位於該函式庫的 LICENSE。
 * 保留全部指令解析、通道對應、馬達輸出、伺服馬達、燈光、BLE 及逾時行為。
 * 新增 sendCommand()，讓程式可以直接傳入完整指令，不必透過 BLE 傳送。
 * 此檔仍需安裝原函式庫及其依賴；一台車使用一個物件，沿用原驅動器的共用狀態設計。
 */
#include <Arduino.h>
#include <ESP32Servo.h>
#include <Adafruit_NeoPixel.h>
#include <math.h>
#include <string.h>
// 先載入函式庫的公開入口，讓 Arduino 找到函式庫後，才能載入下方的內部標頭。
#include <V7RCCar-esp32.h>
#include <legacy/V7RCServoDriver.h>
#include <vehicle/car/V7RCCarControl.h>
#include <vehicle/car/V7RCCarRuntimeConfig.h>
#include <core/V7RCRuntimeState.h>
#include <protocol/V7RCProtocol.h>
#include <transport/V7RCBleTransportEsp32.h>

// 將複製的實作放在獨立命名範圍，避免和原函式庫中的同名函式衝突。
namespace v7rc_string {

class V7RCStringRobot {
public:
  // 開機時呼叫一次，設定格式與原驅動器相同。
  void begin(uint32_t robotId, const V7RC_DriverConfig& config);
  void beginDifferential(uint32_t robotId, const V7RCCarRobotOptions& options,
                         int leftMotorIndex, int rightMotorIndex) {
    begin(robotId, config_.buildDifferential(options, leftMotorIndex, rightMotorIndex));
  }
  void beginMecanum(uint32_t robotId, const V7RCCarRobotOptions& options,
                    int frontLeft, int frontRight, int rearLeft, int rearRight) {
    begin(robotId, config_.buildMecanum(options, frontLeft, frontRight, rearLeft, rearRight));
  }

  // 在 Arduino 的 loop() 內持續呼叫，更新 BLE、車輪、伺服馬達、燈光與逾時停車。
  void loop();

  // 文字指令可以直接傳入，例如 sendCommand("SRT1650150015001500#")。
  bool sendCommand(const char* command);
  bool sendCommand(const String& command);

  // HEX／DEG 含二進位資料，可能有數值為 0 的位元組，要傳入資料及實際長度。
  bool sendCommand(const uint8_t* data, size_t length);
  void stop();
  static void setLedColor(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
  static void setAllLeds(uint8_t r, uint8_t g, uint8_t b);

private:
  V7RCCarRuntimeConfig config_;
};


// WS2812 燈條支援

inline const int V7RC_NUM_CHANNELS = V7RCProtocolDecoder::kNumChannels;
inline const int V7RC_FRAME_SIZE = V7RCProtocolDecoder::kBinaryFrameSize;

// ===== 驅動器共用狀態 =====
inline V7RC_ServoConfig*   g_servos      = nullptr;
inline uint8_t             g_numServos   = 0;
inline V7RC_DCMotorConfig* g_dcMotors    = nullptr;
inline uint8_t             g_numDCMotors = 0;

inline V7RC_SmoothConfig   g_smooth      = {3.0f, 0.8f, 10};
inline int                 g_waveDemoServoIndex = -1;

inline V7RC_ChannelConfig* g_channelMap   = nullptr;
inline uint8_t             g_numChannelMap= 0;

inline V7RC_DriveConfig    g_driveCfg;
inline bool                g_driveEnabled = false;
inline V7RCCarControlState g_carControlState = V7RCCarControl::neutralState();
inline V7RCRuntimeState    g_runtimeState;

// WS2812 共用變數
inline Adafruit_NeoPixel*  g_ws2812       = nullptr;
inline uint8_t             g_ws2812Count  = 0;

// 每顆燈的自訂狀態，由 LE 系列指令設定
struct LedState {
  uint8_t r;
  uint8_t g;
  uint8_t b;
  uint8_t blinkLevel; // 範圍 0～10，每一單位代表亮燈 100 毫秒
};
inline LedState*          g_ledStates       = nullptr;
inline bool               g_ledCustomActive = false;

// 沒有自訂燈光指令時，依連線狀態顯示燈光
inline bool               g_ledBlinkState    = false;
inline unsigned long      g_ledLastToggleMs  = 0;

// 伺服馬達物件與狀態
inline Servo* g_servoObjs  = nullptr;
inline float* g_currentDeg = nullptr;
inline float* g_targetDeg  = nullptr;

inline char                  g_bleDeviceName[24] = "V7RC-ROBOT-01";
inline bool                  deviceConnected     = false;
inline V7RCBleTransportEsp32 g_bleTransport;

// 二進位指令的接收陣列
inline char rxBuf[V7RC_FRAME_SIZE];
inline int  rxIndex = 0;

// 心跳 / 逾時
inline const unsigned long COMMAND_TIMEOUT_MS = 1000;

// ===== 工具函式 =====
inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  if (fabsf(in_max - in_min) < 1e-6f) return out_min;
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

inline int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  return 0;
}

// 角度與脈衝寬度（微秒）之間的換算
inline uint16_t degToUs(const V7RC_ServoConfig &cfg, float deg) {
  float d  = clampFloat(deg, cfg.minDeg, cfg.maxDeg);
  float us = mapFloat(d, cfg.minDeg, cfg.maxDeg, cfg.minUs, cfg.maxUs);
  if (us < cfg.minUs) us = cfg.minUs;
  if (us > cfg.maxUs) us = cfg.maxUs;
  return (uint16_t)us;
}

inline float usToDeg(const V7RC_ServoConfig &cfg, float us) {
  float u = clampFloat(us, cfg.minUs, cfg.maxUs);
  float d = mapFloat(u, cfg.minUs, cfg.maxUs, cfg.minDeg, cfg.maxDeg);
  return clampFloat(d, cfg.minDeg, cfg.maxDeg);
}

// 將通道脈衝寬度換算成直流馬達的方向及速度輸出
inline void processDCMotorPwm(uint16_t pwmUs, const V7RC_DCMotorConfig& m) {
  if (pwmUs < 1000) pwmUs = 1000;
  if (pwmUs > 2000) pwmUs = 2000;

  if (pwmUs == 1500) {
    digitalWrite(m.pinDir, LOW);
    analogWrite(m.pinPwm, 0);
  } else if (pwmUs > 1500) {
    int power = map(pwmUs, 1500, 2000, 0 , 255);
    digitalWrite(m.pinDir, LOW);
    analogWrite(m.pinPwm, power);
  } else {
    int power = map(pwmUs, 1500, 1000, 255 , 0);
    digitalWrite(m.pinDir, HIGH);
    analogWrite(m.pinPwm, power);
  }
}

// ===== BLE 回傳資料 =====
inline void sendTxLine(const String &line) {
  if (!deviceConnected) return;
  g_bleTransport.send((const uint8_t*)line.c_str(), (size_t)line.length());
}

inline void applyLegacyFrameDefaults(V7RC_Frame* frame) {
  if (!frame) return;

  for (int ch = 0; ch < V7RC_NUM_CHANNELS; ch++) {
    if (frame->channelPresent[ch]) continue;

    uint16_t us = 1500;

    if (g_channelMap && ch < g_numChannelMap) {
      V7RC_ChannelConfig &cc = g_channelMap[ch];
      if (cc.role == CH_SERVO &&
          cc.targetIndex >= 0 &&
          cc.targetIndex < (int)g_numServos &&
          g_servos) {
        const V7RC_ServoConfig &cfg = g_servos[cc.targetIndex];
        us = degToUs(cfg, cfg.initDeg);
      }
    }

    frame->values[ch] = (int16_t)us;
  }
}

inline void driveDCMotorNorm(float v, const V7RC_DCMotorConfig& m) {
  v = constrain(v, -1.0f, 1.0f);
  // 可依你的遙控抖動調大到 0.03~0.06
  const float dead = 0.03f;

  if (fabs(v) < dead) {
    analogWrite(m.pinPwm, 0);
    // 建議：停車時 DIR 固定到一個狀態，避免某些驅動板在另一狀態是 brake
    digitalWrite(m.pinDir, m.dirInvert ? HIGH : LOW);
    return;
  }

  int power = (int)(fabs(v) * 255.0f);

  if(v < 0) {
    
     power = (int)(fabs(1.0f + v) * 255.0f); 

  }

  power = constrain(power, 0, 255);

    bool dirLevel = (v > 0) ? LOW : HIGH;
    if (m.dirInvert) dirLevel = !dirLevel;

    digitalWrite(m.pinDir, dirLevel);
    analogWrite(m.pinPwm, power);
}

inline void driveDCMotorNorm_IN1IN2(float v, const V7RC_DCMotorConfig& m) {
  v = constrain(v, -1.0f, 1.0f);
  const float dead = 0.03f;

  int power = (int)(fabs(v) * 255.0f);
  power = constrain(power, 0, 255);

  if (fabs(v) < dead) {
    // 兩腳都設為低電位，讓馬達滑行停止
    digitalWrite(m.pinDir, LOW);
    digitalWrite(m.pinPwm, LOW);
    return;
  }

  // 可選：最低起轉力，避免低速卡住
  const int minPwm = 35;
  if (power > 0 && power < minPwm) power = minPwm;

  bool forward = (v > 0);
  if (m.dirInvert) forward = !forward;

  if (forward) {
    // 第一腳輸出速度訊號，第二腳設低電位
    analogWrite(m.pinDir, power);
    digitalWrite(m.pinPwm, LOW);
  } else {
    // 第二腳輸出速度訊號，第一腳設低電位
    analogWrite(m.pinPwm, power);
    digitalWrite(m.pinDir, LOW);
  }
}

// ===== 將解析後的通道數值套用到伺服馬達、直流馬達或車輪 =====
inline void applyFrameToTargets(const V7RC_Frame &frame) {
  if (!frame.valid) return;

  bool anyDriveChannelUsed = false;
  unsigned long now = millis();

  int numCh = g_numChannelMap;
  if (numCh > V7RC_NUM_CHANNELS) numCh = V7RC_NUM_CHANNELS;

  for (int ch = 0; ch < numCh; ch++) {
    V7RC_ChannelConfig &cc = g_channelMap[ch];
    int16_t v = frame.values[ch];
    g_runtimeState.setChannel((uint8_t)ch, v);

    switch (cc.role) {
      case CH_NONE:
        break;

      case CH_SERVO: {
        int idx = cc.targetIndex;
        if (idx < 0 || idx >= (int)g_numServos || !g_servos) break;
        const V7RC_ServoConfig &cfg = g_servos[idx];

        if (frame.type == V7RC_HEX ||
            frame.type == V7RC_SRV ||
            frame.type == V7RC_SS8) {
          float deg = usToDeg(cfg, (float)v);
          g_targetDeg[idx] = deg;
        } else if (frame.type == V7RC_DEG) {
          float deg = (float)v;
          deg = clampFloat(deg, cfg.minDeg, cfg.maxDeg);
          g_targetDeg[idx] = deg;
        }
        break;
      }

      case CH_DC_MOTOR: {
        int midx = cc.targetIndex;
        if (midx < 0 || midx >= (int)g_numDCMotors || !g_dcMotors) break;

        if (frame.type == V7RC_HEX ||
            frame.type == V7RC_SRV ||
            frame.type == V7RC_SS8) {
          uint16_t pwmUs = (uint16_t)v;
          processDCMotorPwm(pwmUs, g_dcMotors[midx]);
        }
        break;
      }

      case CH_DRIVE_THROTTLE:
      case CH_DRIVE_STEER:
      case CH_DRIVE_MEC_VX:
      case CH_DRIVE_MEC_VY:
      case CH_DRIVE_MEC_OMEGA: {
        float s = V7RCCarControl::normalizedInputFromFrameValue(frame.type, v);

        if (cc.role == CH_DRIVE_THROTTLE) {
          V7RCCarControl::applyInput(V7RC_CAR_INPUT_THROTTLE, s, &g_carControlState);
        } else if (cc.role == CH_DRIVE_STEER) {
          V7RCCarControl::applyInput(V7RC_CAR_INPUT_STEER, s, &g_carControlState);
        } else if (cc.role == CH_DRIVE_MEC_VX) {
          V7RCCarControl::applyInput(V7RC_CAR_INPUT_VX, s, &g_carControlState);
        } else if (cc.role == CH_DRIVE_MEC_VY) {
          V7RCCarControl::applyInput(V7RC_CAR_INPUT_VY, s, &g_carControlState);
        } else if (cc.role == CH_DRIVE_MEC_OMEGA) {
          V7RCCarControl::applyInput(V7RC_CAR_INPUT_OMEGA, s, &g_carControlState);
        }

        anyDriveChannelUsed = true;
        break;
      }
    }
  }

  if (anyDriveChannelUsed) {
    g_driveEnabled = true;
    if (g_driveCfg.type == DRIVE_NONE) {
      g_driveCfg.type = DRIVE_MECANUM;
    }
  }

  g_runtimeState.markFrameReceived(now);
}

// ===== 更新車輪輸出（差速／麥克納姆） =====
inline void updateDrive() {
  if (!g_driveEnabled) return;
  if (!g_dcMotors || g_numDCMotors == 0) return;

  if (g_driveCfg.type == DRIVE_DIFF) {
    int li = g_driveCfg.diffLeftMotor;
    int ri = g_driveCfg.diffRightMotor;
    if (li < 0 || ri < 0 || li >= (int)g_numDCMotors || ri >= (int)g_numDCMotors) return;

    V7RCCarMotorMix mix = V7RCCarControl::mixDifferential(g_carControlState.throttle, g_carControlState.steer);
    driveDCMotorNorm(mix.frontLeft, g_dcMotors[li]);
    driveDCMotorNorm(mix.frontRight, g_dcMotors[ri]);
  }
  else if (g_driveCfg.type == DRIVE_MECANUM) {
    int fl = g_driveCfg.mecFrontLeft;
    int fr = g_driveCfg.mecFrontRight;
    int rl = g_driveCfg.mecRearLeft;
    int rr = g_driveCfg.mecRearRight;


    if (fl < 0 || fr < 0 || rl < 0 || rr < 0) return;
    if (fl >= (int)g_numDCMotors || fr >= (int)g_numDCMotors ||
        rl >= (int)g_numDCMotors || rr >= (int)g_numDCMotors) return;

    V7RCCarMotorMix mix = V7RCCarControl::mixMecanum(g_carControlState.vx, g_carControlState.vy, g_carControlState.omega);
    driveDCMotorNorm(mix.frontLeft, g_dcMotors[fl]);
    driveDCMotorNorm(mix.frontRight, g_dcMotors[fr]);
    driveDCMotorNorm(mix.rearLeft, g_dcMotors[rl]);
    driveDCMotorNorm(mix.rearRight, g_dcMotors[rr]);
  }
}

// ===== 讓伺服馬達逐步移到目標角度 =====
inline void updateServosSmooth() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  lastUpdate = now;

  if (!g_servos || !g_servoObjs) return;

  for (int i = 0; i < (int)g_numServos; i++) {
    const V7RC_ServoConfig &cfg = g_servos[i];

    float delta = g_targetDeg[i] - g_currentDeg[i];
    if (fabsf(delta) < g_smooth.deadbandDeg) continue;

    float step = g_smooth.maxStepDeg;
    if (fabsf(delta) <= step) {
      g_currentDeg[i] = g_targetDeg[i];
    } else {
      g_currentDeg[i] += (delta > 0 ? step : -step);
    }

    uint16_t us = degToUs(cfg, g_currentDeg[i]);
    g_servoObjs[i].writeMicroseconds(us);
  }
}

// ===== 逾時時停車，伺服馬達回到初始角度 =====
// ---------- WS2812 燈光操作 ----------

inline void setWs2812Color(uint8_t index, uint8_t r, uint8_t g, uint8_t b) {
  if (!g_ws2812 || index >= g_ws2812Count) return;
  g_ws2812->setPixelColor(index, g_ws2812->Color(r, g, b));
  g_ws2812->show();
}

inline void setWs2812All(uint8_t r, uint8_t g, uint8_t b) {
  if (!g_ws2812) return;
  for (uint8_t i = 0; i < g_ws2812Count; i++) {
    g_ws2812->setPixelColor(i, g_ws2812->Color(r, g, b));
  }
  g_ws2812->show();
}

// 提供程式直接設定燈光的公開函式
inline void V7RCStringRobot::setLedColor(uint8_t index, uint8_t r, uint8_t g, uint8_t b) {
  setWs2812Color(index, r, g, b);
}

inline void V7RCStringRobot::setAllLeds(uint8_t r, uint8_t g, uint8_t b) {
  setWs2812All(r, g, b);
}

inline void safetyStop() {
  // 伺服馬達回到設定的初始角度
  if (g_servos && g_servoObjs && g_currentDeg && g_targetDeg) {
    for (int i = 0; i < (int)g_numServos; i++) {
      g_targetDeg[i]  = g_servos[i].initDeg;
      g_currentDeg[i] = g_servos[i].initDeg;
      uint16_t us = degToUs(g_servos[i], g_servos[i].initDeg);
      g_servoObjs[i].writeMicroseconds(us);
    }
  }

  // 停止直流馬達
  if (g_dcMotors) {
    for (int i = 0; i < (int)g_numDCMotors; i++) {
      processDCMotorPwm(1500, g_dcMotors[i]);
    }
  }

  // 如果有設定燈條，就關閉燈光
  if (g_ws2812) {
    setWs2812All(0, 0, 0);
  }
  // 取消自訂燈光狀態，之後恢復連線狀態的燈光
  g_ledCustomActive = false;

  g_driveEnabled = false;
  g_carControlState = V7RCCarControl::neutralState();
}

inline void handleTimeoutSafety() {
  unsigned long now = millis();
  if (!g_runtimeState.hasFrame()) return;
  if (!g_runtimeState.signalValid(now, COMMAND_TIMEOUT_MS)) {
    safetyStop();
    g_runtimeState.reset();
    Serial.println("Timeout → safety stop");
  }
}

// 更新連線狀態燈光或每顆燈的自訂效果
inline void updateLedAnimation() {
  if (!g_ws2812) return;

  if (g_ledCustomActive) {
    uint32_t now = millis();
    for (uint8_t i = 0; i < g_ws2812Count; i++) {
      LedState &s = g_ledStates[i];
      uint8_t r = 0, g = 0, b = 0;
      if (s.blinkLevel > 0) {
        uint32_t period = 1000;
        uint32_t onTime = s.blinkLevel * 100;
        if (onTime >= period) {
          r = s.r; g = s.g; b = s.b;
        } else {
          uint32_t phase = now % period;
          if (phase < onTime) {
            r = s.r; g = s.g; b = s.b;
          }
        }
      }
      g_ws2812->setPixelColor(i, g_ws2812->Color(r, g, b));
    }
    g_ws2812->show();
  } else {
    if (!deviceConnected) {
      unsigned long now = millis();
      if (now - g_ledLastToggleMs >= 1000) {
        g_ledBlinkState = !g_ledBlinkState;
        g_ledLastToggleMs = now;
        if (g_ledBlinkState) {
          setWs2812All(255, 0, 0);
        } else {
          setWs2812All(0, 0, 0);
        }
      }
    } else {
      setWs2812All(0, 255, 0);
    }
  }
}

// ===== 原有的逐位元組接收流程 =====
inline void handleLedCommand(const char *cmd) {
  // 處理 LED 指令中的顏色及閃爍設定
  int len = strlen(cmd);
  if (len < 3) return;
  if (cmd[0] != 'L' || cmd[1] != 'E') return;
  char grpChar = cmd[2];
  int group;
  // LED 或 LE1 控制第 0 組，也就是前四顆燈
  if (grpChar == 'D' || grpChar == '1') {
    group = 0;
  } else if (grpChar >= '2' && grpChar <= '9') {
    // LE2 控制第 1 組，LE3 控制第 2 組，依此類推
    group = grpChar - '1';
  } else {
    return;
  }
  if (!g_ws2812 || g_ws2812Count == 0) return;
  int start = group * 4;
  if (start >= g_ws2812Count) return;

  const char *p = cmd + 3;
  for (int led = 0; led < 4; led++) {
    int idx = start + led;
    if (idx >= g_ws2812Count) break;
    if ((int)(p - cmd) + 4 > len) break;
    uint8_t r = hexNibble(p[0]) * 17;
    uint8_t g = hexNibble(p[1]) * 17;
    uint8_t b = hexNibble(p[2]) * 17;
    uint8_t blink = hexNibble(p[3]);
    if (blink > 10) blink = 10;
    g_ledStates[idx].r = r;
    g_ledStates[idx].g = g;
    g_ledStates[idx].b = b;
    g_ledStates[idx].blinkLevel = blink;
    p += 4;
  }

  g_ledCustomActive = true;
}

inline char ledBuf[64];
inline int  ledIndex = 0;

inline void processIncomingByte(char c) {
  if (c == '#') {
    // 補上指令結束符號，讓這筆資料成為完整字串
    if (ledIndex < (int)sizeof(ledBuf) - 1) {
      ledBuf[ledIndex] = '#';
      ledBuf[ledIndex + 1] = '\0';
    } else {
      ledBuf[0] = '\0';
    }

    // 解析完整指令，也包含 LED 及 LE 系列指令
    V7RC_Frame frame = V7RCProtocolDecoder::decode(ledBuf, (size_t)(ledIndex + 1));
    if (frame.valid) {
      if (frame.type == V7RC_LED) {
        handleLedCommand(ledBuf);
      } else {
        applyLegacyFrameDefaults(&frame);
        applyFrameToTargets(frame);
      }
    }

    // 將接收位置歸零，準備接下一筆資料
    ledIndex = 0;
    rxIndex  = 0;
  } else {
    // 保存收到的位元組及指令文字
    if (rxIndex < V7RC_FRAME_SIZE - 1) {
      rxBuf[rxIndex++] = c;
    } else {
      rxIndex = 0;  // 資料過長時，從頭重新接收
    }
    if (ledIndex < (int)(sizeof(ledBuf) - 1)) {
      ledBuf[ledIndex++] = c;
    } else {
      ledIndex = 0;
    }
  }
}

inline void processSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    processIncomingByte(c);
  }
}

inline void handleTransportByte(uint8_t byte, void* context) {
  (void)context;
  processIncomingByte((char)byte);
}

inline void handleTransportConnectionChanged(bool connected, void* context) {
  (void)context;
  deviceConnected = connected;

  if (connected) {
    g_runtimeState.reset();
    Serial.println("BLE connected");
    if (g_ws2812) {
      setWs2812All(0, 255, 0);
    }
    return;
  }

  Serial.println("BLE disconnected");
  safetyStop();
  if (g_ws2812) {
    g_ledBlinkState = false;
    g_ledLastToggleMs = millis();
    setWs2812All(0, 0, 0);
  }
}

inline void setupBLE() {
  g_bleTransport.setByteHandler(handleTransportByte, nullptr);
  g_bleTransport.setConnectionHandler(handleTransportConnectionChanged, nullptr);
  g_bleTransport.begin(g_bleDeviceName);

  Serial.print("BLE advertising as: ");
  Serial.println(g_bleDeviceName);
}

// ===== 初始化伺服馬達與直流馬達 =====
inline void initServos() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  if (!g_servos || g_numServos == 0) return;

  g_servoObjs  = new Servo[g_numServos];
  g_currentDeg = new float[g_numServos];
  g_targetDeg  = new float[g_numServos];

  for (int i = 0; i < (int)g_numServos; i++) {
    const V7RC_ServoConfig &cfg = g_servos[i];

    g_servoObjs[i].setPeriodHertz(50);
    g_servoObjs[i].attach(cfg.pin, cfg.minUs, cfg.maxUs);

    g_currentDeg[i] = cfg.initDeg;
    g_targetDeg[i]  = cfg.initDeg;

    uint16_t us = degToUs(cfg, cfg.initDeg);
    g_servoObjs[i].writeMicroseconds(us);

    Serial.print("Servo ");
    Serial.print(i);
    Serial.print(" on pin ");
    Serial.print(cfg.pin);
    Serial.print(", initDeg=");
    Serial.print(cfg.initDeg);
    Serial.print(" (");
    Serial.print(us);
    Serial.println(" us)");
  }
}

inline void initDCMotors() {
  if (!g_dcMotors || g_numDCMotors == 0) return;

  for (int i = 0; i < (int)g_numDCMotors; i++) {
    pinMode(g_dcMotors[i].pinDir, OUTPUT);
    pinMode(g_dcMotors[i].pinPwm, OUTPUT);
    digitalWrite(g_dcMotors[i].pinDir, LOW);
    analogWrite(g_dcMotors[i].pinPwm, 0);
  }
}

// ===== 字串版本的驅動器 =====
inline void V7RCStringRobot::begin(uint32_t robotId, const V7RC_DriverConfig& cfg) {
  if (robotId < 1)  robotId = 1;

  g_servos      = cfg.servos;
  g_numServos   = cfg.numServos;
  g_smooth      = cfg.smooth;
  g_waveDemoServoIndex = cfg.waveDemoServoIndex;

  g_dcMotors    = cfg.dcMotors;
  g_numDCMotors = cfg.numDCMotors;

  g_channelMap   = cfg.channelMap;
  g_numChannelMap= cfg.numChannelMap;

  g_driveCfg     = cfg.drive;
  g_driveEnabled = false;
  g_carControlState = V7RCCarControl::neutralState();
  g_runtimeState.reset();

  snprintf(g_bleDeviceName, sizeof(g_bleDeviceName),
           "%s-%02u", cfg.bleBaseName ? cfg.bleBaseName : "V7RC", robotId);

  Serial.println();
  Serial.print("V7RC Servo Driver Begin, BLE Name = ");
  Serial.println(g_bleDeviceName);

  initServos();
  initDCMotors();
  setupBLE();

  // 有啟用燈條時，才初始化 WS2812
  if (cfg.ws2812Enable) {
    uint8_t count = cfg.ws2812Count;
    if (count == 0) {
      count = 8; // 沒有填數量時，預設為八顆燈
    }
    uint8_t pin = cfg.ws2812Pin ? cfg.ws2812Pin : 8;
    g_ws2812Count = count;
    g_ws2812 = new Adafruit_NeoPixel(g_ws2812Count, pin, NEO_GRB + NEO_KHZ800);
    g_ws2812->begin();

    // 套用亮度設定，沒有填寫時使用預設值
    uint8_t br = cfg.ws2812Brightness;
    if (br == 0) {
      br = 50; // 預設亮度為 50，避免一開始就全亮
    }
    g_ws2812->setBrightness(br);

    // 為每顆燈建立儲存狀態的陣列
    g_ledStates = new LedState[g_ws2812Count];
    for (uint8_t i = 0; i < g_ws2812Count; i++) {
      g_ledStates[i].r = 255;
      g_ledStates[i].g = 0;
      g_ledStates[i].b = 0;
      g_ledStates[i].blinkLevel = 5; // 預設每秒亮 500 毫秒
      g_ws2812->setPixelColor(i, g_ws2812->Color(255, 0, 0));
    }
    g_ws2812->show();
    // 記錄閃爍的起始時間
    g_ledBlinkState   = true;
    g_ledLastToggleMs = millis();
  }
}

inline void V7RCStringRobot::loop() {
  unsigned long startTime = millis();

  g_bleTransport.poll();
  // 序列輸入由 .ino 收齊後交給 sendCommand()；BLE 仍沿用原處理方式。
  updateDrive();
  updateServosSmooth();
  handleTimeoutSafety();
  updateLedAnimation();

  unsigned long endTime = millis();
  int waitTime = (int)g_smooth.updateMs - (int)(endTime - startTime);
  if (waitTime > 2) {
    delay(waitTime - 1);
  }
}

// 完整資料直接交給原解碼器，HEX／DEG 中間的零值及 # 位元組不會被當成結尾。
inline bool V7RCStringRobot::sendCommand(const uint8_t* data, size_t length) {
  if (!data || length == 0 || length >= sizeof(ledBuf)) return false;
  V7RC_Frame frame = V7RCProtocolDecoder::decode(reinterpret_cast<const char*>(data), length);
  if (!frame.valid) return false;
  if (frame.type == V7RC_LED) {
    // 燈光處理函式需要以零結尾的文字，所以先複製到本次指令專用的陣列。
    char command[sizeof(ledBuf)];
    memcpy(command, data, length);
    command[length] = '\0';
    handleLedCommand(command);
  } else {
    applyLegacyFrameDefaults(&frame);
    applyFrameToTargets(frame);
    updateDrive();
  }
  return true;
}

inline bool V7RCStringRobot::sendCommand(const char* command) {
  if (!command) return false;
  return sendCommand(reinterpret_cast<const uint8_t*>(command), strlen(command));
}

inline bool V7RCStringRobot::sendCommand(const String& command) {
  return sendCommand(reinterpret_cast<const uint8_t*>(command.c_str()), command.length());
}

inline void V7RCStringRobot::stop() {
  safetyStop();
  g_runtimeState.reset();
}

}  // 字串版本的實作結束。

using V7RCStringRobot = v7rc_string::V7RCStringRobot;
