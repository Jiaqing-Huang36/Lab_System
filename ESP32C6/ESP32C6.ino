/**
 * ESP32-C6 网关程序
 * 功能：
 * 1. 连接 WiFi
 * 2. 通过 UDP 接收 MQLib 端 ESP32 发来的 JSON 传感器数据
 * 3. 将接收到的数据按 OneNet 物模型格式转发到 MQTT
 *
 * MQLib 端发送 JSON 示例：
 * {"type":"MQ_DATA","temperature":26.08,"humidity":58.20,"mq2":3.10,...}
 */

#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <math.h>
#include <esp_now.h>

// ====================== 网络配置区（按实际修改）======================
const char* ssid = "OPPO Reno10 5G";
const char* password = "Ecoli7h3j";

// ====================== OneNet MQTT配置区 ======================
const char* mqtt_server = "mqtts.heclouds.com";
const int mqtt_port = 1883;
const char* mqtt_client_id = "ESP8266_Aht20";
const char* mqtt_username = "0cW35lG95o";
const char* mqtt_password = "version=2018-10-31&res=products%2F0cW35lG95o%2Fdevices%2FESP8266_Aht20&et=2066274331&method=md5&sign=cKGrv%2FjLsIO08pjyggxwcA%3D%3D";
const char* topic = "$sys/0cW35lG95o/ESP8266_Aht20/thing/property/post";
const char* topic_reply = "$sys/0cW35lG95o/ESP8266_Aht20/thing/property/post/reply";

const uint16_t mqtt_buffer_size = 1024;

typedef struct __attribute__((packed)) {
  float temperature;
  float humidity;
  float mq2;
  float mq3;
  float mq4;
  float mq7;
  float mq8;
} SensorFrame;

static const uint8_t ESP_NOW_BROADCAST_ADDR[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static const uint8_t TTS_FIRE_MESSAGE[] = {
  0xBB, 0xF0, 0xD4, 0xD6, 0xBE, 0xAF, 0xB1, 0xA8, 0xA3, 0xAC, 0xC7, 0xEB, 0xC1, 0xA2,
  0xBC, 0xB4, 0xB3, 0xB7, 0xC0, 0xEB, 0xA3, 0xA1
};

static const uint8_t TTS_GAS_WARNING_MESSAGE[] = {
  0xC6, 0xF8, 0xCC, 0xE5, 0xC5, 0xA8, 0xB6, 0xC8, 0xBE, 0xAF, 0xB8, 0xE6, 0xA3, 0xAC,
  0xC7, 0xEB, 0xD7, 0xA2, 0xD2, 0xE2, 0xCD, 0xA8, 0xB7, 0xE7, 0xA1, 0xA3
};

static const uint8_t TTS_GAS_DANGER_MESSAGE[] = {
  0xC6, 0xF8, 0xCC, 0xE5, 0xC5, 0xA8, 0xB6, 0xC8, 0xD1, 0xCF, 0xD6, 0xD8, 0xB3, 0xAC,
  0xB1, 0xEA, 0xA3, 0xAC, 0xC7, 0xEB, 0xC1, 0xA2, 0xBC, 0xB4, 0xB3, 0xB7, 0xC0, 0xEB,
  0xA3, 0xA1
};

#pragma pack(push, 1)
typedef struct {
  uint8_t type;
  float temperature;
  float humidity;
  float mq2;
  float mq3;
  float mq4;
  float mq7;
  float mq8;
} EspNowSensorPacket;

typedef struct {
  uint8_t type;
  uint8_t locked;
  uint8_t source;
  uint8_t reserved;
} EspNowDoorStatePacket;

typedef struct {
  uint8_t type;
  uint8_t command;
  uint8_t reason;
  uint8_t reserved;
} EspNowDoorCommandPacket;

typedef struct {
  uint8_t type;
  uint8_t mqState;
  uint8_t tempLevel;
  uint8_t humidityLevel;
} EspNowFireControlPacket;

typedef struct {
  uint8_t type;
  uint8_t fireDetected;
  uint8_t reserved1;
  uint8_t reserved2;
} EspNowFireStatusPacket;
#pragma pack(pop)

enum EspNowMessageType : uint8_t {
  ESPNOW_MSG_SENSOR = 1,
  ESPNOW_MSG_DOOR_STATE = 2,
  ESPNOW_MSG_DOOR_COMMAND = 3,
  ESPNOW_MSG_FIRE_STATUS = 4,
  ESPNOW_MSG_FIRE_CONTROL = 5,
};

enum DoorCommand : uint8_t {
  DOOR_COMMAND_OPEN = 1,
  DOOR_COMMAND_LOCK = 2,
};

enum DoorReason : uint8_t {
  DOOR_REASON_UNKNOWN = 0,
  DOOR_REASON_OPEN = 1,
  DOOR_REASON_FIRE = 2,
  DOOR_REASON_GAS = 3,
};

WiFiClient espClient;
PubSubClient mqttClient(espClient);
SensorFrame latestFrame = {0};
volatile bool frameReady = false;
portMUX_TYPE frameMux = portMUX_INITIALIZER_UNLOCKED;
bool espNowReady = false;
bool doorLockedFromCam = true;
unsigned long lastDoorStateLogAt = 0;
bool hasLatestFrame = false;
bool onenetUploadPending = false;
unsigned long lastTelemetryUploadAt = 0;
bool initialTelemetrySent = false;

// Emergency strategy: threshold must remain active for a duration before unlock command is sent.
const float FIRE_TEMP_THRESHOLD_C = 42.0f;
const float FIRE_CO_THRESHOLD_PPM = 120.0f;
const float GAS_MQ2_THRESHOLD_PPM = 80.0f;
const float GAS_MQ4_THRESHOLD_PPM = 80.0f;
const float GAS_MQ8_THRESHOLD_PPM = 80.0f;
const float GAS_MQ2_WARNING_PPM = 50.0f;
const float GAS_MQ4_WARNING_PPM = 50.0f;
const float GAS_MQ7_WARNING_PPM = 70.0f;
const float GAS_MQ8_WARNING_PPM = 50.0f;
const float ENV_TEMP_WARNING_C = 28.0f; // 修改前: 32.0f
const float ENV_TEMP_DANGER_C = 42.0f;
const float ENV_HUMIDITY_HIGH_WARNING_PCT = 80.0f;
const float ENV_HUMIDITY_HIGH_DANGER_PCT = 90.0f;
const float ENV_HUMIDITY_LOW_WARNING_PCT = 25.0f;
const float ENV_HUMIDITY_LOW_DANGER_PCT = 15.0f;
// Recovery thresholds (hysteresis): risk state exits only after dropping below these lower values.
const float FIRE_TEMP_RECOVER_C = 38.0f;
const float FIRE_CO_RECOVER_PPM = 90.0f;
const float GAS_MQ2_RECOVER_PPM = 60.0f;
const float GAS_MQ4_RECOVER_PPM = 60.0f;
const float GAS_MQ8_RECOVER_PPM = 60.0f;
const float ENV_TEMP_RECOVER_C = 30.0f;
const float ENV_HUMIDITY_HIGH_RECOVER_PCT = 75.0f;
const float ENV_HUMIDITY_LOW_RECOVER_PCT = 30.0f;
const unsigned long FIRE_HOLD_MS = 15000;
const unsigned long GAS_HOLD_MS = 15000;
const unsigned long ENV_HOLD_MS = 90000;
const unsigned long EMERGENCY_COMMAND_COOLDOWN_MS = 30000;
const unsigned long TELEMETRY_INTERVAL_NORMAL_MS = 30000;
const unsigned long TELEMETRY_INTERVAL_WARNING_MS = 10000;
const unsigned long TELEMETRY_INTERVAL_DANGER_MS = 5000;
const unsigned long DOOR_COMMAND_RETRY_MS = 3000;
const unsigned long DOOR_SAFETY_RECOVER_DELAY_MS = 15000;

bool fireActiveWindow = false;
bool gasActiveWindow = false;
bool envActiveWindow = false;
unsigned long fireActiveSince = 0;
unsigned long gasActiveSince = 0;
unsigned long envActiveSince = 0;
bool fireCommandSent = false;
bool gasCommandSent = false;
bool envCommandSent = false;
unsigned long lastEmergencyCommandAt = 0;
bool fireDetectedFromModule = false;
uint8_t lastSentMqStateToFireModule = 255;
uint8_t lastSentTempLevelToFireModule = 255;
uint8_t lastSentHumidityLevelToFireModule = 255;
bool fireDoorCommandIssuedByModule = false;
unsigned long lastTtsSpeakAt = 0;
uint8_t lastTtsPrompt = 0;
bool doorEmergencyHoldActive = false;
unsigned long doorRiskClearSince = 0;
unsigned long lastDoorCommandSentAt = 0;
uint8_t lastDoorCommandReason = DOOR_REASON_UNKNOWN;

enum TtsPromptType : uint8_t {
  TTS_PROMPT_NONE = 0,
  TTS_PROMPT_GAS_WARNING = 1,
  TTS_PROMPT_GAS_DANGER = 2,
  TTS_PROMPT_FIRE = 3,
};

void setupWifi();
bool setupEspNow();
void reconnectMqtt();
void reconnectWifiIfNeeded();
void printLocalIdentity();
void uploadToOnenet(const SensorFrame& frame);
void sendDoorCommandToCam(uint8_t command, uint8_t reason);
void sendFireControlToModule(uint8_t mqState, uint8_t tempLevel, uint8_t humidityLevel);
void sendDoorStateToCam(bool locked, uint8_t source, uint8_t reason);
void applyDoorCommandFromEspNow(uint8_t command, uint8_t reason);
bool evaluateEmergencyAndDispatch(const SensorFrame& frame);
uint8_t computeMqState(const SensorFrame& frame);
uint8_t computeTempLevel(const SensorFrame& frame);
uint8_t computeHumidityLevel(const SensorFrame& frame);
unsigned long getTelemetryIntervalMs(const SensorFrame& frame);
bool shouldKeepDoorOpenForEmergency(const SensorFrame& frame);
void updateDoorEmergencyControl(const SensorFrame& frame);
void setupTtsSerial();
void handleTtsBroadcast(const SensorFrame& frame);
uint8_t computeTtsPrompt(const SensorFrame& frame);
unsigned long getTtsIntervalMs(uint8_t prompt);
void speakTtsPrompt(uint8_t prompt);
const char* doorReasonToText(uint8_t reason);
uint8_t normalizeDoorReason(uint8_t reason);
void onEspNowDataRecv(const esp_now_recv_info_t* info, const uint8_t* incomingData, int length);
void onMqttMessage(char* recvTopic, byte* payload, unsigned int length);

void setup() {
  Serial.begin(115200);
  delay(200);

  setupTtsSerial();

  setupWifi();
  printLocalIdentity();

  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(onMqttMessage);
  if (mqttClient.setBufferSize(mqtt_buffer_size)) {
    Serial.print("MQTT缓冲区已设置为: ");
    Serial.println(mqtt_buffer_size);
  } else {
    Serial.println("MQTT缓冲区设置失败，可能导致大报文发送失败");
  }

  espNowReady = setupEspNow();

  Serial.println("ESP32-C6网关初始化完成");
}

void loop() {
  reconnectWifiIfNeeded();

  if (!espNowReady && WiFi.status() == WL_CONNECTED) {
    espNowReady = setupEspNow();
  }

  if (!mqttClient.connected()) {
    reconnectMqtt();
  }
  mqttClient.loop();

  if (mqttClient.connected() && !initialTelemetrySent) {
    uploadToOnenet(latestFrame);
    lastTelemetryUploadAt = millis();
    hasLatestFrame = true;
    onenetUploadPending = false;
    initialTelemetrySent = true;
  }

  SensorFrame frameCopy;
  bool hasFrame = false;
  portENTER_CRITICAL(&frameMux);
  if (frameReady) {
    frameCopy = latestFrame;
    frameReady = false;
    hasFrame = true;
  }
  portEXIT_CRITICAL(&frameMux);

  if (hasFrame) {
    hasLatestFrame = true;
    if (evaluateEmergencyAndDispatch(frameCopy)) {
      onenetUploadPending = true;
    }

    uint8_t mqState = computeMqState(frameCopy);
    uint8_t tempLevel = computeTempLevel(frameCopy);
    uint8_t humidityLevel = computeHumidityLevel(frameCopy);
    if (mqState != lastSentMqStateToFireModule ||
        tempLevel != lastSentTempLevelToFireModule ||
        humidityLevel != lastSentHumidityLevelToFireModule) {
      sendFireControlToModule(mqState, tempLevel, humidityLevel);
      lastSentMqStateToFireModule = mqState;
      lastSentTempLevelToFireModule = tempLevel;
      lastSentHumidityLevelToFireModule = humidityLevel;
      onenetUploadPending = true;
    }
  }

  if (hasLatestFrame && mqttClient.connected()) {
    unsigned long now = millis();
    SensorFrame snapshot;
    portENTER_CRITICAL(&frameMux);
    snapshot = latestFrame;
    portEXIT_CRITICAL(&frameMux);

    unsigned long telemetryInterval = getTelemetryIntervalMs(snapshot);
    bool periodicDue = (lastTelemetryUploadAt == 0) || ((now - lastTelemetryUploadAt) >= telemetryInterval);
    if (onenetUploadPending || periodicDue) {
      uploadToOnenet(snapshot);
      lastTelemetryUploadAt = now;
      onenetUploadPending = false;
    }
  }

  if (hasLatestFrame) {
    SensorFrame snapshot;
    portENTER_CRITICAL(&frameMux);
    snapshot = latestFrame;
    portEXIT_CRITICAL(&frameMux);
    updateDoorEmergencyControl(snapshot);
    handleTtsBroadcast(snapshot);
  }

  delay(20);
}

void setupTtsSerial() {
  Serial1.begin(9600, SERIAL_8N1, 22, 21);
  Serial.println("[TTS] 串口已初始化: RX=22 TX=21 baud=9600");
}

void setupWifi() {
  Serial.println();
  Serial.print("[NET] 连接WiFi: ");
  Serial.println(ssid);

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[NET] WiFi连接成功");
    Serial.print("[NET] IP地址: ");
    Serial.println(WiFi.localIP());
    Serial.print("[NET] MAC地址: ");
    Serial.println(WiFi.macAddress());
    Serial.print("[NET] WiFi信道: ");
    Serial.println(WiFi.channel());
    WiFi.setSleep(false);
  } else {
    Serial.println("\n[NET] WiFi连接失败");
  }
}

void reconnectWifiIfNeeded() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.println("[NET] WiFi断开，尝试重连...");
  WiFi.disconnect();
  WiFi.begin(ssid, password);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print("#");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[NET] WiFi重连成功");
    Serial.print("[NET] IP地址: ");
    Serial.println(WiFi.localIP());
    Serial.print("[NET] MAC地址: ");
    Serial.println(WiFi.macAddress());
    Serial.print("[NET] WiFi信道: ");
    Serial.println(WiFi.channel());
    WiFi.setSleep(false);
  } else {
    Serial.println("\n[NET] WiFi重连失败");
  }
}

void printLocalIdentity() {
  Serial.print("[NET] C6本机IP: ");
  Serial.println(WiFi.localIP());
  Serial.print("[NET] C6本机MAC: ");
  Serial.println(WiFi.macAddress());
}

bool setupEspNow() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[ESP-NOW] 初始化跳过: WiFi未连接");
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESP-NOW] 初始化失败");
    return false;
  }

  esp_now_register_recv_cb(onEspNowDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, ESP_NOW_BROADCAST_ADDR, 6);
  peerInfo.channel = WiFi.channel();
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("[ESP-NOW] 广播peer添加失败");
    return false;
  }

  Serial.print("[ESP-NOW] 接收已启动, channel=");
  Serial.println(WiFi.channel());
  return true;
}

void sendDoorCommandToCam(uint8_t command, uint8_t reason) {
  if (!espNowReady) {
    Serial.println("[ESP-NOW] 未就绪，无法发送门控制指令");
    return;
  }

  EspNowDoorCommandPacket packet = {};
  packet.type = ESPNOW_MSG_DOOR_COMMAND;
  packet.command = command;
  packet.reason = reason;

  esp_err_t result = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (result == ESP_OK) {
    Serial.print("[ESP-NOW] 已发送门控制指令 command=");
    Serial.print(command);
    Serial.print(" reason=");
    Serial.println(reason);
  } else {
    Serial.print("[ESP-NOW] 门控制指令发送失败, err=");
    Serial.println((int)result);
  }
}

void sendFireControlToModule(uint8_t mqState, uint8_t tempLevel, uint8_t humidityLevel) {
  if (!espNowReady) {
    Serial.println("[ESP-NOW] 未就绪，无法发送消防控制指令");
    return;
  }

  EspNowFireControlPacket packet = {};
  packet.type = ESPNOW_MSG_FIRE_CONTROL;
  packet.mqState = mqState;
  packet.tempLevel = tempLevel;
  packet.humidityLevel = humidityLevel;

  esp_err_t result = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (result == ESP_OK) {
    Serial.print("[ESP-NOW] 已发送消防控制 mq_state=");
    Serial.print(mqState);
    Serial.print(" temp_level=");
    Serial.print(packet.tempLevel);
    Serial.print(" humidity_level=");
    Serial.println(packet.humidityLevel);
  } else {
    Serial.print("[ESP-NOW] 消防控制发送失败, err=");
    Serial.println((int)result);
  }
}

void triggerFireDoorOpen() {
  sendDoorCommandToCam(DOOR_COMMAND_OPEN, DOOR_REASON_FIRE);
}

void triggerGasDoorOpen() {
  sendDoorCommandToCam(DOOR_COMMAND_OPEN, DOOR_REASON_GAS);
}

bool evaluateEmergencyAndDispatch(const SensorFrame& frame) {
  unsigned long now = millis();
  bool stateChanged = false;

  bool fireTriggerNow = (frame.temperature >= FIRE_TEMP_THRESHOLD_C) || (frame.mq7 >= FIRE_CO_THRESHOLD_PPM);
  bool fireRecoverNow = (frame.temperature <= FIRE_TEMP_RECOVER_C) && (frame.mq7 <= FIRE_CO_RECOVER_PPM);
  bool gasTriggerNow = (frame.mq2 >= GAS_MQ2_THRESHOLD_PPM) || (frame.mq4 >= GAS_MQ4_THRESHOLD_PPM) || (frame.mq8 >= GAS_MQ8_THRESHOLD_PPM);
  bool gasRecoverNow = (frame.mq2 <= GAS_MQ2_RECOVER_PPM) && (frame.mq4 <= GAS_MQ4_RECOVER_PPM) && (frame.mq8 <= GAS_MQ8_RECOVER_PPM);
  bool envTriggerNow = (frame.temperature >= ENV_TEMP_WARNING_C) ||
                       (frame.humidity >= ENV_HUMIDITY_HIGH_WARNING_PCT) ||
                       (frame.humidity <= ENV_HUMIDITY_LOW_WARNING_PCT);
  bool envRecoverNow = (frame.temperature <= ENV_TEMP_RECOVER_C) &&
                       (frame.humidity < ENV_HUMIDITY_HIGH_RECOVER_PCT) &&
                       (frame.humidity > ENV_HUMIDITY_LOW_RECOVER_PCT);

  if (!fireActiveWindow) {
    if (fireTriggerNow) {
      fireActiveWindow = true;
      fireActiveSince = now;
      fireCommandSent = false;
      stateChanged = true;
      Serial.println("[RISK] 火情状态进入");
    }
  } else if (fireRecoverNow) {
    fireActiveWindow = false;
    fireCommandSent = false;
    stateChanged = true;
    Serial.println("[RISK] 火情状态恢复");
  }

  if (!gasActiveWindow) {
    if (gasTriggerNow) {
      gasActiveWindow = true;
      gasActiveSince = now;
      gasCommandSent = false;
      stateChanged = true;
      Serial.println("[RISK] 气体状态进入");
    }
  } else if (gasRecoverNow) {
    gasActiveWindow = false;
    gasCommandSent = false;
    stateChanged = true;
    Serial.println("[RISK] 气体状态恢复");
  }

  if (!envActiveWindow) {
    if (envTriggerNow) {
      envActiveWindow = true;
      envActiveSince = now;
      envCommandSent = false;
      stateChanged = true;
      Serial.println("[RISK] 温湿度异常进入");
    }
  } else if (envRecoverNow) {
    envActiveWindow = false;
    envCommandSent = false;
    stateChanged = true;
    Serial.println("[RISK] 温湿度异常恢复");
  }

  bool cooldownExpired = (now - lastEmergencyCommandAt) >= EMERGENCY_COMMAND_COOLDOWN_MS;
  if (envActiveWindow && !envCommandSent && (now - envActiveSince) >= ENV_HOLD_MS && cooldownExpired) {
    Serial.print("[RISK] 温湿度异常持续, 保持通风告警. temp=");
    Serial.print(frame.temperature);
    Serial.print(" humidity=");
    Serial.println(frame.humidity);
    envCommandSent = true;
    stateChanged = true;
  }

  return stateChanged;
}

bool shouldKeepDoorOpenForEmergency(const SensorFrame& frame) {
  if (fireActiveWindow || fireDetectedFromModule) {
    return true;
  }

  if (gasActiveWindow) {
    return true;
  }

  return computeMqState(frame) >= 2;
}

void updateDoorEmergencyControl(const SensorFrame& frame) {
  unsigned long now = millis();
  bool keepDoorOpen = shouldKeepDoorOpenForEmergency(frame);

  if (keepDoorOpen) {
    doorRiskClearSince = 0;
    uint8_t reason = (fireActiveWindow || fireDetectedFromModule) ? DOOR_REASON_FIRE : DOOR_REASON_GAS;
    bool shouldResendOpen = !doorEmergencyHoldActive ||
                            doorLockedFromCam ||
                            (reason != lastDoorCommandReason) ||
                            ((now - lastDoorCommandSentAt) >= DOOR_COMMAND_RETRY_MS);
    if (shouldResendOpen) {
      sendDoorCommandToCam(DOOR_COMMAND_OPEN, reason);
      lastDoorCommandSentAt = now;
      lastDoorCommandReason = reason;
    }
    doorEmergencyHoldActive = true;
    return;
  }

  if (!doorEmergencyHoldActive) {
    return;
  }

  if (doorRiskClearSince == 0) {
    doorRiskClearSince = now;
    Serial.println("[RISK] 风险解除候选，进入门禁恢复等待");
    return;
  }

  if ((now - doorRiskClearSince) < DOOR_SAFETY_RECOVER_DELAY_MS) {
    return;
  }

  bool shouldSendLock = !doorLockedFromCam || ((now - lastDoorCommandSentAt) >= DOOR_COMMAND_RETRY_MS);
  if (shouldSendLock) {
    sendDoorCommandToCam(DOOR_COMMAND_LOCK, DOOR_REASON_OPEN);
    lastDoorCommandSentAt = now;
    lastDoorCommandReason = DOOR_REASON_OPEN;
  }

  if (doorLockedFromCam) {
    doorEmergencyHoldActive = false;
    doorRiskClearSince = 0;
    lastDoorCommandReason = DOOR_REASON_UNKNOWN;
    Serial.println("[RISK] 风险解除稳定，门禁恢复锁定");
  }
}

void sendDoorStateToCam(bool locked, uint8_t source, uint8_t reason) {
  if (!espNowReady) {
    return;
  }

  EspNowDoorStatePacket packet = {};
  packet.type = ESPNOW_MSG_DOOR_STATE;
  packet.locked = locked ? 1 : 0;
  packet.source = source;
  packet.reserved = reason;

  esp_err_t result = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (result == ESP_OK) {
    Serial.print("[ESP-NOW] 已同步门状态 locked=");
    Serial.print(locked ? "1" : "0");
    Serial.print(" source=");
    Serial.print(source);
    Serial.print(" reason=");
    Serial.println(reason);
  }
}

void applyDoorCommandFromEspNow(uint8_t command, uint8_t reason) {
  if (command == DOOR_COMMAND_OPEN) {
    doorLockedFromCam = false;
    sendDoorStateToCam(false, 0, reason);
    Serial.println("ESP-NOW控制: 开门");
  } else if (command == DOOR_COMMAND_LOCK) {
    doorLockedFromCam = true;
    sendDoorStateToCam(true, 0, reason);
    Serial.println("ESP-NOW控制: 锁门");
  }
}

void reconnectMqtt() {
  while (!mqttClient.connected() && WiFi.status() == WL_CONNECTED) {
    Serial.print("尝试连接OneNet MQTT服务器...");

    if (mqttClient.connect(mqtt_client_id, mqtt_username, mqtt_password)) {
      Serial.println("连接成功");
      if (mqttClient.subscribe(topic_reply)) {
        Serial.print("已订阅回复主题: ");
        Serial.println(topic_reply);
      } else {
        Serial.print("订阅回复主题失败, state=");
        Serial.println(mqttClient.state());
      }
    } else {
      Serial.print("失败, rc=");
      Serial.print(mqttClient.state());
      Serial.println(" 5秒后重试");
      delay(5000);
    }
  }
}

void uploadToOnenet(const SensorFrame& frame) {
  StaticJsonDocument<768> outDoc;
  outDoc["id"] = String(millis());
  outDoc["version"] = "1.0";
  outDoc["method"] = "thing.property.post";

  JsonObject params = outDoc.createNestedObject("params");

  float temperature = roundf(frame.temperature * 100.0f) / 100.0f;
  float humidity = roundf(frame.humidity * 100.0f) / 100.0f;
  float mq2 = roundf(frame.mq2 * 100.0f) / 100.0f;
  float mq3 = roundf(frame.mq3 * 100.0f) / 100.0f;
  float mq4 = roundf(frame.mq4 * 100.0f) / 100.0f;
  float mq7 = roundf(frame.mq7 * 100.0f) / 100.0f;
  float mq8 = roundf(frame.mq8 * 100.0f) / 100.0f;

  uint8_t doorState = doorLockedFromCam ? 0 : 1;
  uint8_t fireState = (fireActiveWindow || fireDetectedFromModule) ? 1 : 0;
  uint8_t mqState = computeMqState(frame);

  params.createNestedObject("temperature")["value"] = temperature;
  params.createNestedObject("humidity")["value"] = humidity;
  params.createNestedObject("mq2")["value"] = mq2;
  params.createNestedObject("mq3")["value"] = mq3;
  params.createNestedObject("mq4")["value"] = mq4;
  params.createNestedObject("mq7")["value"] = mq7;
  params.createNestedObject("mq8")["value"] = mq8;
  params.createNestedObject("door_state")["value"] = doorState;
  params.createNestedObject("fire_state")["value"] = fireState;
  params.createNestedObject("mq_state")["value"] = mqState;

  char jsonBuffer[768];
  size_t outLen = serializeJson(outDoc, jsonBuffer, sizeof(jsonBuffer));

  Serial.print("[UPLOAD] OneNet JSON: ");
  Serial.println(jsonBuffer);
  Serial.print("[UPLOAD] JSON长度: ");
  Serial.println(outLen);

  if (!mqttClient.connected()) {
    Serial.print("[MQTT] 未连接，state=");
    Serial.println(mqttClient.state());
    return;
  }

  if (mqttClient.publish(topic, (const uint8_t*)jsonBuffer, outLen)) {
    Serial.println("[UPLOAD] 数据上传成功");
  } else {
    Serial.print("[UPLOAD] 数据上传失败，MQTT state=");
    Serial.print(mqttClient.state());
    Serial.print("，topic长度=");
    Serial.print(strlen(topic));
    Serial.print("，payload长度=");
    Serial.println(outLen);
    Serial.println("[UPLOAD] 建议检查：1) 是否超出MQTT缓冲区 2) 鉴权是否过期 3) Topic与物模型字段是否匹配");
  }
}

uint8_t computeMqState(const SensorFrame& frame) {
  bool gasDanger = gasActiveWindow ||
                   (frame.mq2 >= GAS_MQ2_THRESHOLD_PPM) ||
                   (frame.mq4 >= GAS_MQ4_THRESHOLD_PPM) ||
                   (frame.mq8 >= GAS_MQ8_THRESHOLD_PPM);
  if (gasDanger) {
    return 2;
  }

  bool gasWarning = (frame.mq2 >= GAS_MQ2_WARNING_PPM) ||
                    (frame.mq4 >= GAS_MQ4_WARNING_PPM) ||
                    (frame.mq7 >= GAS_MQ7_WARNING_PPM) ||
                    (frame.mq8 >= GAS_MQ8_WARNING_PPM);
  if (gasWarning) {
    return 1;
  }

  return 0;
}

uint8_t computeTempLevel(const SensorFrame& frame) {
  if (frame.temperature >= ENV_TEMP_DANGER_C) {
    return 2;
  }
  if (frame.temperature >= ENV_TEMP_WARNING_C) {
    return 1;
  }
  return 0;
}

uint8_t computeHumidityLevel(const SensorFrame& frame) {
  if (frame.humidity >= ENV_HUMIDITY_HIGH_DANGER_PCT ||
      frame.humidity <= ENV_HUMIDITY_LOW_DANGER_PCT) {
    return 2;
  }
  if (frame.humidity >= ENV_HUMIDITY_HIGH_WARNING_PCT ||
      frame.humidity <= ENV_HUMIDITY_LOW_WARNING_PCT) {
    return 1;
  }
  return 0;
}

unsigned long getTelemetryIntervalMs(const SensorFrame& frame) {
  if (fireDetectedFromModule) {
    return TELEMETRY_INTERVAL_DANGER_MS;
  }

  uint8_t mqState = computeMqState(frame);
  if (mqState >= 2) {
    return TELEMETRY_INTERVAL_DANGER_MS;
  }
  if (mqState == 1 || envActiveWindow) {
    return TELEMETRY_INTERVAL_WARNING_MS;
  }
  return TELEMETRY_INTERVAL_NORMAL_MS;
}

uint8_t computeTtsPrompt(const SensorFrame& frame) {
  if (fireActiveWindow || fireDetectedFromModule) {
    return TTS_PROMPT_FIRE;
  }

  uint8_t mqState = computeMqState(frame);
  if (mqState >= 2) {
    return TTS_PROMPT_GAS_DANGER;
  }
  if (mqState == 1) {
    return TTS_PROMPT_GAS_WARNING;
  }

  return TTS_PROMPT_NONE;
}

unsigned long getTtsIntervalMs(uint8_t prompt) {
  switch (prompt) {
    case TTS_PROMPT_FIRE:
      return 6000;
    case TTS_PROMPT_GAS_DANGER:
      return 6000;
    case TTS_PROMPT_GAS_WARNING:
      return 12000;
    default:
      return 0;
  }
}

void speakTtsPrompt(uint8_t prompt) {
  const uint8_t* message = nullptr;
  size_t messageLength = 0;

  switch (prompt) {
    case TTS_PROMPT_FIRE:
      message = TTS_FIRE_MESSAGE;
      messageLength = sizeof(TTS_FIRE_MESSAGE);
      break;
    case TTS_PROMPT_GAS_DANGER:
      message = TTS_GAS_DANGER_MESSAGE;
      messageLength = sizeof(TTS_GAS_DANGER_MESSAGE);
      break;
    case TTS_PROMPT_GAS_WARNING:
      message = TTS_GAS_WARNING_MESSAGE;
      messageLength = sizeof(TTS_GAS_WARNING_MESSAGE);
      break;
    default:
      return;
  }

  Serial1.write(message, messageLength);
  Serial1.flush();

  Serial.print("[TTS] 已播报: ");
  switch (prompt) {
    case TTS_PROMPT_FIRE:
      Serial.println("火灾警报，请立即撤离！");
      break;
    case TTS_PROMPT_GAS_DANGER:
      Serial.println("气体浓度严重超标，请立即撤离！");
      break;
    case TTS_PROMPT_GAS_WARNING:
      Serial.println("气体浓度警告，请注意通风。");
      break;
  }
}

void handleTtsBroadcast(const SensorFrame& frame) {
  uint8_t prompt = computeTtsPrompt(frame);
  if (prompt == TTS_PROMPT_NONE) {
    lastTtsPrompt = TTS_PROMPT_NONE;
    return;
  }

  unsigned long now = millis();
  unsigned long intervalMs = getTtsIntervalMs(prompt);
  bool promptChanged = (prompt != lastTtsPrompt);
  bool intervalElapsed = (lastTtsSpeakAt == 0) || ((now - lastTtsSpeakAt) >= intervalMs);

  if (promptChanged || intervalElapsed) {
    speakTtsPrompt(prompt);
    lastTtsPrompt = prompt;
    lastTtsSpeakAt = now;
  }
}

const char* doorReasonToText(uint8_t reason) {
  switch (reason) {
    case DOOR_REASON_OPEN:
      return "OPEN";
    case DOOR_REASON_FIRE:
      return "FIRE";
    case DOOR_REASON_GAS:
      return "GAS";
    default:
      return "OPEN";
  }
}

uint8_t normalizeDoorReason(uint8_t reason) {
  if (reason == DOOR_REASON_FIRE) {
    return DOOR_REASON_FIRE;
  }
  if (reason == DOOR_REASON_GAS) {
    return DOOR_REASON_GAS;
  }
  return DOOR_REASON_OPEN;
}

void onEspNowDataRecv(const esp_now_recv_info_t* info, const uint8_t* incomingData, int length) {
  if (length <= 0) {
    return;
  }

  const uint8_t* macAddr = (info != nullptr) ? info->src_addr : nullptr;
  if (macAddr == nullptr) {
    return;
  }

  uint8_t packetType = incomingData[0];

  if (packetType == ESPNOW_MSG_SENSOR && length == (int)sizeof(EspNowSensorPacket)) {
    EspNowSensorPacket packet;
    memcpy(&packet, incomingData, sizeof(packet));

    SensorFrame frame = {};
    frame.temperature = packet.temperature;
    frame.humidity = packet.humidity;
    frame.mq2 = packet.mq2;
    frame.mq3 = packet.mq3;
    frame.mq4 = packet.mq4;
    frame.mq7 = packet.mq7;
    frame.mq8 = packet.mq8;

    portENTER_CRITICAL(&frameMux);
    latestFrame = frame;
    frameReady = true;
    portEXIT_CRITICAL(&frameMux);

    Serial.print("[ESP-NOW] 收到传感数据 from ");
    for (int i = 0; i < 6; i++) {
      if (i > 0) {
        Serial.print(":");
      }
      if (macAddr[i] < 16) {
        Serial.print("0");
      }
      Serial.print(macAddr[i], HEX);
    }
    Serial.println();
    return;
  }

  if (packetType == ESPNOW_MSG_DOOR_STATE && length == (int)sizeof(EspNowDoorStatePacket)) {
    EspNowDoorStatePacket packet;
    memcpy(&packet, incomingData, sizeof(packet));

    doorLockedFromCam = packet.locked != 0;
    uint8_t normalizedReason = normalizeDoorReason(packet.reserved);
    onenetUploadPending = true;
    Serial.print("[ESP-NOW] 收到门状态 locked=");
    Serial.print(doorLockedFromCam ? "1" : "0");
    Serial.print(" reason=");
    Serial.print(normalizedReason);
    Serial.print("(");
    Serial.print(doorReasonToText(normalizedReason));
    Serial.println(")");
    return;
  }

  if (packetType == ESPNOW_MSG_DOOR_COMMAND && length == (int)sizeof(EspNowDoorCommandPacket)) {
    EspNowDoorCommandPacket packet;
    memcpy(&packet, incomingData, sizeof(packet));

    Serial.print("[ESP-NOW] 收到门控制指令 command=");
    Serial.print(packet.command);
    Serial.print(" reason=");
    Serial.println(packet.reason);
    applyDoorCommandFromEspNow(packet.command, packet.reason);
    onenetUploadPending = true;
    return;
  }

  if (packetType == ESPNOW_MSG_FIRE_STATUS && length == (int)sizeof(EspNowFireStatusPacket)) {
    EspNowFireStatusPacket packet;
    memcpy(&packet, incomingData, sizeof(packet));

    bool oldFireDetected = fireDetectedFromModule;
    fireDetectedFromModule = packet.fireDetected != 0;

    Serial.print("[ESP-NOW] 收到消防状态 fire=");
    Serial.print(fireDetectedFromModule ? "1" : "0");
    Serial.println();

    if (fireDetectedFromModule && !fireDoorCommandIssuedByModule) {
      triggerFireDoorOpen();
      fireDoorCommandIssuedByModule = true;
    } else if (!fireDetectedFromModule) {
      fireDoorCommandIssuedByModule = false;
    }

    if (oldFireDetected != fireDetectedFromModule) {
      onenetUploadPending = true;
    }
    return;
  }

  Serial.print("[ESP-NOW] 收到未知包, type=");
  Serial.print(packetType);
  Serial.print(" len=");
  Serial.println(length);
}

void onMqttMessage(char* recvTopic, byte* payload, unsigned int length) {
  char msg[512];
  unsigned int copyLen = length;
  if (copyLen >= sizeof(msg)) {
    copyLen = sizeof(msg) - 1;
  }
  memcpy(msg, payload, copyLen);
  msg[copyLen] = '\0';

  Serial.print("[MQTT] 收到消息 topic=");
  Serial.println(recvTopic);
  Serial.print("[MQTT] 消息内容: ");
  Serial.println(msg);

  if (strcmp(recvTopic, topic_reply) != 0) {
    return;
  }

  StaticJsonDocument<384> replyDoc;
  DeserializationError err = deserializeJson(replyDoc, msg);
  if (err) {
    Serial.print("[MQTT] reply JSON解析失败: ");
    Serial.println(err.c_str());
    return;
  }

  int code = replyDoc["code"] | -1;
  const char* message = replyDoc["message"] | replyDoc["msg"] | "";
  Serial.print("[MQTT] OneNet应答 code=");
  Serial.print(code);
  Serial.print(" message=");
  Serial.println(message);
}