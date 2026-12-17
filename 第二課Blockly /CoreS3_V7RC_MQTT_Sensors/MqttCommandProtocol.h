#pragma once

/*
 * MQTT 指令格式檢查與回傳文字組裝工具
 *
 * 這個檔案只處理「文字檢查」與「狀態規則」，不操作馬達、螢幕或記憶卡，
 * 因此除了給 CoreS3 使用，也可以在電腦上單獨測試指令解析是否正確。
 *
 * 固定輸入指令格式：
 *   開頭必須是 CMD:，結尾必須是 #，動作與參數之間一律使用逗號 , 分隔。
 *   只要涉及記憶卡檔案路徑，路徑必須用雙引號 "..." 包起來，避免解析出錯。
 *
 *   1. 啟動感測器：CMD:START,MIC#  CMD:START,PROX#  CMD:START,IMU#  CMD:START,ALL#
 *   2. 停止感測器：CMD:STOP,MIC#   CMD:STOP,PROX#   CMD:STOP,IMU#   CMD:STOP,ALL#
 *   3. 查詢感測器：CMD:GET,MIC#    CMD:GET,PROX#    CMD:GET,IMU#    CMD:GET,ALL#
 *   4. 切換圖片　：CMD:IMAGE,"/Pet1/Image/anger.png"#
 *   5. 切回狀態頁：CMD:IMAGE,STATUS#
 *   6. 播放音檔　：CMD:PLAY,"/Pet1/SE/anger_pet.wav"#
 *   7. 停止播音　：CMD:STOP,AUDIO#
 *   8. 連線測試　：CMD:PING#（也相容舊版的 PING）
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// 單一筆 MQTT 訊息的最大字元數，沿用原相機範例的 127 位元組上限。
const size_t MAXIMUM_MQTT_MESSAGE_LENGTH = 127;

// 記憶卡檔案路徑的最大字元數（不含雙引號與結尾空字元）。
// 即使加上回覆前綴 OK:IMAGE,"..."，總長度也不會超過 127 位元組。
const size_t MAXIMUM_FILE_PATH_LENGTH = 96;

// ===== 固定回傳文字（成功、測試、錯誤訊息） =====
const char* const REPLY_PONG = "PONG";
const char* const REPLY_OK_IMAGE_STATUS = "OK:IMAGE,STATUS";
const char* const REPLY_OK_STOP_AUDIO = "OK:STOP,AUDIO";

const char* const REPLY_ERROR_INVALID_COMMAND = "ERROR:INVALID_COMMAND";
const char* const REPLY_ERROR_INVALID_PATH = "ERROR:INVALID_PATH";
const char* const REPLY_ERROR_MIC_ACTIVE_PLAY_DISABLED = "ERROR:MIC_ACTIVE_PLAY_DISABLED";
const char* const REPLY_ERROR_AUDIO_PLAYING_MIC_REJECTED = "ERROR:AUDIO_PLAYING_MIC_REJECTED";
const char* const REPLY_ERROR_SD_NOT_READY = "ERROR:SD_NOT_READY";
const char* const REPLY_ERROR_FILE_NOT_FOUND = "ERROR:FILE_NOT_FOUND";
const char* const REPLY_ERROR_INVALID_FILE = "ERROR:INVALID_FILE";
const char* const REPLY_ERROR_SPEAKER_START_FAILED = "ERROR:SPEAKER_START_FAILED";

const char* const REPLY_ERROR_SENSOR_STOPPED_MICROPHONE = "ERROR:SENSOR_STOPPED,MIC";
const char* const REPLY_ERROR_SENSOR_STOPPED_PROXIMITY = "ERROR:SENSOR_STOPPED,PROX";
const char* const REPLY_ERROR_SENSOR_STOPPED_IMU = "ERROR:SENSOR_STOPPED,IMU";

const char* const REPLY_ERROR_SENSOR_FAILED_MICROPHONE = "ERROR:SENSOR_READ_FAILED,MIC";
const char* const REPLY_ERROR_SENSOR_FAILED_PROXIMITY = "ERROR:SENSOR_READ_FAILED,PROX";
const char* const REPLY_ERROR_SENSOR_FAILED_IMU = "ERROR:SENSOR_READ_FAILED,IMU";

// 解析後的動作類型。
enum MqttCommandAction {
  COMMAND_ACTION_INVALID,
  COMMAND_ACTION_PING,
  COMMAND_ACTION_START_SENSOR,
  COMMAND_ACTION_STOP_SENSOR,
  COMMAND_ACTION_GET_SENSOR,
  COMMAND_ACTION_SHOW_IMAGE,
  COMMAND_ACTION_SHOW_STATUS_SCREEN,
  COMMAND_ACTION_PLAY_AUDIO,
  COMMAND_ACTION_STOP_AUDIO
};

// 解析後的感測器對象。
enum SensorTarget {
  SENSOR_TARGET_NONE,
  SENSOR_TARGET_MICROPHONE,
  SENSOR_TARGET_PROXIMITY,
  SENSOR_TARGET_IMU,
  SENSOR_TARGET_ALL
};

// 解析失敗時的原因分類。
enum CommandParseError {
  PARSE_ERROR_NONE,
  PARSE_ERROR_INVALID_COMMAND,
  PARSE_ERROR_INVALID_PATH
};

// 保存一筆指令解析完成後的全部結果。
struct ParsedMqttCommand {
  MqttCommandAction action;
  SensorTarget sensorTarget;
  CommandParseError parseError;
  char filePath[MAXIMUM_FILE_PATH_LENGTH + 1];
};

// 比較一段指定長度的文字，是否與目標關鍵字完全相同。
inline bool textSliceEquals(const char* textStart, size_t textLength, const char* expectedWord) {
  if (textStart == nullptr || expectedWord == nullptr) {
    return false;
  }
  size_t expectedLength = strlen(expectedWord);
  if (textLength != expectedLength) {
    return false;
  }
  if (memcmp(textStart, expectedWord, expectedLength) != 0) {
    return false;
  }
  return true;
}

// 將感測器關鍵字（MIC、PROX、IMU、ALL）轉換成對應的列舉值。
inline SensorTarget parseSensorTarget(const char* parameterStart, size_t parameterLength) {
  if (textSliceEquals(parameterStart, parameterLength, "MIC") == true) {
    return SENSOR_TARGET_MICROPHONE;
  }
  if (textSliceEquals(parameterStart, parameterLength, "PROX") == true) {
    return SENSOR_TARGET_PROXIMITY;
  }
  if (textSliceEquals(parameterStart, parameterLength, "IMU") == true) {
    return SENSOR_TARGET_IMU;
  }
  if (textSliceEquals(parameterStart, parameterLength, "ALL") == true) {
    return SENSOR_TARGET_ALL;
  }
  return SENSOR_TARGET_NONE;
}

// 檢查並取出雙引號內的記憶卡檔案路徑，例如 "/Pet1/Image/anger.png"。
// 回傳 true 代表格式合法，並會把去掉雙引號後的路徑寫入 outputPath。
inline bool extractQuotedSdCardPath(const char* parameterStart,
                                    size_t parameterLength,
                                    char* outputPath,
                                    size_t outputCapacity) {
  if (parameterStart == nullptr || outputPath == nullptr || outputCapacity == 0) {
    return false;
  }
  outputPath[0] = '\0';

  // 最短合法路徑像 "/a" 加上前後雙引號，至少要有 4 個字元。
  if (parameterLength < 4) {
    return false;
  }
  // 開頭與結尾都必須是雙引號 "。
  if (parameterStart[0] != '"' || parameterStart[parameterLength - 1] != '"') {
    return false;
  }

  const char* innerPathStart = parameterStart + 1;
  size_t innerPathLength = parameterLength - 2;

  if (innerPathLength < 2 || innerPathLength > MAXIMUM_FILE_PATH_LENGTH) {
    return false;
  }
  if (innerPathLength >= outputCapacity) {
    return false;
  }
  // 記憶卡路徑必須從根目錄斜線 / 開始，而且結尾不能是斜線（不能是資料夾）。
  if (innerPathStart[0] != '/') {
    return false;
  }
  if (innerPathStart[innerPathLength - 1] == '/') {
    return false;
  }

  // 逐字檢查路徑內是否含有危險字元或不合法符號。
  for (size_t index = 0; index < innerPathLength; index = index + 1) {
    unsigned char currentByte = static_cast<unsigned char>(innerPathStart[index]);
    char currentCharacter = innerPathStart[index];

    // 拒絕不可見的控制字元（例如換行符號）。
    if (currentByte < 32) {
      return false;
    }
    // 拒絕雙引號、井字號、冒號、反斜線與常見的非法檔名字元。
    if (currentCharacter == '"' ||
        currentCharacter == '#' ||
        currentCharacter == ':' ||
        currentCharacter == '\\' ||
        currentCharacter == '*' ||
        currentCharacter == '?' ||
        currentCharacter == '<' ||
        currentCharacter == '>' ||
        currentCharacter == '|') {
      return false;
    }
    // 拒絕連續兩個斜線 // 與上一層目錄跳轉 ..。
    if (index + 1 < innerPathLength) {
      char nextCharacter = innerPathStart[index + 1];
      if (currentCharacter == '/' && nextCharacter == '/') {
        return false;
      }
      if (currentCharacter == '.' && nextCharacter == '.') {
        return false;
      }
    }
  }

  memcpy(outputPath, innerPathStart, innerPathLength);
  outputPath[innerPathLength] = '\0';
  return true;
}

// 解析從 MQTT 收到的原始文字指令。
inline ParsedMqttCommand parseMqttCommand(const char* rawText, size_t rawLength) {
  ParsedMqttCommand result;
  result.action = COMMAND_ACTION_INVALID;
  result.sensorTarget = SENSOR_TARGET_NONE;
  result.parseError = PARSE_ERROR_INVALID_COMMAND;
  result.filePath[0] = '\0';

  if (rawText == nullptr || rawLength == 0 || rawLength > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return result;
  }

  // 訊息內容不可包含換行或空字元，確保格式嚴格一致。
  for (size_t index = 0; index < rawLength; index = index + 1) {
    if (rawText[index] == '\0' || rawText[index] == '\r' || rawText[index] == '\n') {
      return result;
    }
  }

  // 相容舊版範例的 PING 測試指令。
  if (textSliceEquals(rawText, rawLength, "PING") == true) {
    result.action = COMMAND_ACTION_PING;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  // 所有正式指令必須以 "CMD:" 開頭，且以 "#" 結尾。
  const size_t prefixLength = 4;
  if (rawLength <= prefixLength + 1) {
    return result;
  }
  if (memcmp(rawText, "CMD:", prefixLength) != 0) {
    return result;
  }
  if (rawText[rawLength - 1] != '#') {
    return result;
  }

  // 取出 "CMD:" 與 "#" 中間的主體內容。
  const char* bodyStart = rawText + prefixLength;
  size_t bodyLength = rawLength - prefixLength - 1;

  // 先檢查不需要參數的 CMD:PING#。
  if (textSliceEquals(bodyStart, bodyLength, "PING") == true) {
    result.action = COMMAND_ACTION_PING;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  // 尋找第一個逗號，前面是「動作」，後面是「參數」。
  bool foundComma = false;
  size_t firstCommaIndex = 0;
  for (size_t index = 0; index < bodyLength; index = index + 1) {
    if (bodyStart[index] == ',') {
      foundComma = true;
      firstCommaIndex = index;
      break;
    }
  }
  if (foundComma == false) {
    return result;
  }

  const char* actionStart = bodyStart;
  size_t actionLength = firstCommaIndex;
  const char* parameterStart = bodyStart + firstCommaIndex + 1;
  size_t parameterLength = bodyLength - firstCommaIndex - 1;

  if (actionLength == 0 || parameterLength == 0) {
    return result;
  }

  if (textSliceEquals(actionStart, actionLength, "START") == true) {
    SensorTarget target = parseSensorTarget(parameterStart, parameterLength);
    if (target == SENSOR_TARGET_NONE) {
      return result;
    }
    result.action = COMMAND_ACTION_START_SENSOR;
    result.sensorTarget = target;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  if (textSliceEquals(actionStart, actionLength, "STOP") == true) {
    if (textSliceEquals(parameterStart, parameterLength, "AUDIO") == true) {
      result.action = COMMAND_ACTION_STOP_AUDIO;
      result.parseError = PARSE_ERROR_NONE;
      return result;
    }
    SensorTarget target = parseSensorTarget(parameterStart, parameterLength);
    if (target == SENSOR_TARGET_NONE) {
      return result;
    }
    result.action = COMMAND_ACTION_STOP_SENSOR;
    result.sensorTarget = target;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  if (textSliceEquals(actionStart, actionLength, "GET") == true) {
    SensorTarget target = parseSensorTarget(parameterStart, parameterLength);
    if (target == SENSOR_TARGET_NONE) {
      return result;
    }
    result.action = COMMAND_ACTION_GET_SENSOR;
    result.sensorTarget = target;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  if (textSliceEquals(actionStart, actionLength, "IMAGE") == true) {
    if (textSliceEquals(parameterStart, parameterLength, "STATUS") == true) {
      result.action = COMMAND_ACTION_SHOW_STATUS_SCREEN;
      result.parseError = PARSE_ERROR_NONE;
      return result;
    }
    if (extractQuotedSdCardPath(parameterStart, parameterLength,
                                result.filePath, sizeof(result.filePath)) == false) {
      result.parseError = PARSE_ERROR_INVALID_PATH;
      return result;
    }
    result.action = COMMAND_ACTION_SHOW_IMAGE;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  if (textSliceEquals(actionStart, actionLength, "PLAY") == true) {
    if (extractQuotedSdCardPath(parameterStart, parameterLength,
                                result.filePath, sizeof(result.filePath)) == false) {
      result.parseError = PARSE_ERROR_INVALID_PATH;
      return result;
    }
    result.action = COMMAND_ACTION_PLAY_AUDIO;
    result.parseError = PARSE_ERROR_NONE;
    return result;
  }

  return result;
}

// ===== 麥克風與喇叭的硬體互斥規則 =====
// CoreS3 的麥克風與喇叭共用同一組音訊通道（I2S），不能同時運作。

// 播音進行中時，拒絕啟動麥克風。
inline bool canStartMicrophone(bool audioPlaybackActive) {
  if (audioPlaybackActive == true) {
    return false;
  }
  return true;
}

// 麥克風啟動中時，停用播音功能。
inline bool canPlayAudio(bool microphoneEnabled) {
  if (microphoneEnabled == true) {
    return false;
  }
  return true;
}

// ===== 組裝固定格式的回傳文字 =====

inline bool formatMicrophoneDataReply(int soundLevel, char* outputBuffer, size_t bufferSize) {
  if (outputBuffer == nullptr || bufferSize == 0) {
    return false;
  }
  int writtenLength = snprintf(outputBuffer, bufferSize, "DATA:MIC,%d", soundLevel);
  if (writtenLength <= 0 || static_cast<size_t>(writtenLength) >= bufferSize) {
    return false;
  }
  if (static_cast<size_t>(writtenLength) > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return false;
  }
  return true;
}

inline bool formatProximityDataReply(int proximityValue, char* outputBuffer, size_t bufferSize) {
  if (outputBuffer == nullptr || bufferSize == 0) {
    return false;
  }
  int writtenLength = snprintf(outputBuffer, bufferSize, "DATA:PROX,%d", proximityValue);
  if (writtenLength <= 0 || static_cast<size_t>(writtenLength) >= bufferSize) {
    return false;
  }
  if (static_cast<size_t>(writtenLength) > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return false;
  }
  return true;
}

inline bool formatImuDataReply(float tiltAngleDegrees,
                               float accelerationX,
                               float accelerationY,
                               float accelerationZ,
                               char* outputBuffer,
                               size_t bufferSize) {
  if (outputBuffer == nullptr || bufferSize == 0) {
    return false;
  }
  int writtenLength = snprintf(outputBuffer, bufferSize, "DATA:IMU,%.1f,%.2f,%.2f,%.2f",
                               tiltAngleDegrees, accelerationX, accelerationY, accelerationZ);
  if (writtenLength <= 0 || static_cast<size_t>(writtenLength) >= bufferSize) {
    return false;
  }
  if (static_cast<size_t>(writtenLength) > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return false;
  }
  return true;
}

inline bool formatSensorOkReply(const char* actionWord,
                                const char* sensorWord,
                                char* outputBuffer,
                                size_t bufferSize) {
  if (actionWord == nullptr || sensorWord == nullptr || outputBuffer == nullptr || bufferSize == 0) {
    return false;
  }
  int writtenLength = snprintf(outputBuffer, bufferSize, "OK:%s,%s", actionWord, sensorWord);
  if (writtenLength <= 0 || static_cast<size_t>(writtenLength) >= bufferSize) {
    return false;
  }
  if (static_cast<size_t>(writtenLength) > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return false;
  }
  return true;
}

inline bool formatQuotedPathOkReply(const char* actionWord,
                                    const char* filePath,
                                    char* outputBuffer,
                                    size_t bufferSize) {
  if (actionWord == nullptr || filePath == nullptr || outputBuffer == nullptr || bufferSize == 0) {
    return false;
  }
  int writtenLength = snprintf(outputBuffer, bufferSize, "OK:%s,\"%s\"", actionWord, filePath);
  if (writtenLength <= 0 || static_cast<size_t>(writtenLength) >= bufferSize) {
    return false;
  }
  if (static_cast<size_t>(writtenLength) > MAXIMUM_MQTT_MESSAGE_LENGTH) {
    return false;
  }
  return true;
}
