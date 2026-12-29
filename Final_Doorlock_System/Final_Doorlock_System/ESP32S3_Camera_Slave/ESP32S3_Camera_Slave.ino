#include "esp_camera.h"
#include <WiFi.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <esp_now.h>
#include "esp32-hal-ledc.h"

// ===========================
// Camera model selection
// ===========================
#include "board_config.h"

// ===========================
// WiFi credentials
// ===========================
const char *ssid = "OPPO Reno10 5G";
const char *password = "Ecoli7h3j";

// ===========================
// I2C communication (slave)
// ===========================
#define ESP32_I2C_ADDRESS 0x08
#define I2C_SDA_PIN 41
#define I2C_SCL_PIN 42

// Servo pin
#define SERVO_PIN 21

// Servo PWM config (50Hz, 500us-2400us pulse)
#define SERVO_PWM_FREQ 50
#define SERVO_PWM_RES_BITS 12
#define SERVO_MIN_PULSE_US 500
#define SERVO_MAX_PULSE_US 2400
#define SERVO_PERIOD_US 20000
#define SERVO_PWM_CHANNEL 6
#define SERVO_LOCK_ANGLE 180
#define SERVO_OPEN_ANGLE 90
#define SERVO_STEP_DEG 2
#define SERVO_STEP_DELAY_MS 12
#define SERVO_PRELOAD_DEG 8
#define SERVO_SETTLE_DELAY_MS 120

// Auto lock
#define UNLOCK_DURATION 5000   // 开锁后5秒自动上锁

static const uint8_t ESP_NOW_BROADCAST_ADDR[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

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
  uint8_t reason;
} EspNowDoorStatePacket;

typedef struct {
  uint8_t type;
  uint8_t command;
  uint8_t reason;
  uint8_t reserved;
} EspNowDoorCommandPacket;
#pragma pack(pop)

enum EspNowMessageType : uint8_t {
  ESPNOW_MSG_SENSOR = 1,
  ESPNOW_MSG_DOOR_STATE = 2,
  ESPNOW_MSG_DOOR_COMMAND = 3,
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

enum DoorSource : uint8_t {
  DOOR_SOURCE_I2C = 1,
  DOOR_SOURCE_FACE = 2,
  DOOR_SOURCE_AUTO = 3,
  DOOR_SOURCE_ESP_NOW = 4,
};

// OLED uses software I2C so hardware Wire can stay dedicated to I2C slave.
U8G2_SSD1306_128X64_NONAME_F_SW_I2C u8g2(U8G2_R0, 40, 39, U8X8_PIN_NONE);
bool servoPwmReady = false;
uint8_t activeServoPin = SERVO_PIN;
int currentServoAngle = -1;

bool doorLocked = true;
char receivedMessage[64] = "";
volatile bool messageReceived = false;
volatile byte messageLength = 0;

// Auto lock state
bool isUnlocked = false;
unsigned long unlockTimer = 0;
bool espNowReady = false;
bool emergencyHoldOpen = false;
uint8_t emergencyHoldReason = DOOR_REASON_UNKNOWN;

void startCameraServer();
void setupLedFlash();

void receiveEvent(int howMany);
void processCommand(char *command, char *data);
bool initEspNow();
void sendDoorStateToC6(bool locked, uint8_t source, uint8_t reason);
void handleEspNowPacket(const esp_now_recv_info_t *info, const uint8_t *incomingData, int length);
void openDoorAndReport(uint8_t source, uint8_t reason);
void lockDoorAndReport(uint8_t source, uint8_t reason);
void updateDisplay(const char *state);
void showPassword(const char *stars);
void showEnrollId(const char *id);
void servoInit();
void servoWriteAngle(uint8_t angle);
static void servoWriteAngleRaw(uint8_t angle);
static void servoRampTo(int target);
void face_unlock_trigger();   // 供 app_httpd.cpp 调用

static bool initCameraAndServer();

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  Serial.println();
  Serial.println(F("ESP32-S3 Doorlock + Camera Init"));

  // 1) I2C slave
  Serial.println(F("[INIT] I2C slave begin"));
  bool i2cOk = Wire.begin((uint8_t)ESP32_I2C_ADDRESS, I2C_SDA_PIN, I2C_SCL_PIN, 100000);
  if (!i2cOk) {
    Serial.println(F("[INIT] I2C slave begin failed"));
  }
  Wire.setTimeOut(30);
  Wire.onReceive(receiveEvent);

  // 2) OLED
  Serial.println(F("[INIT] OLED begin"));
  u8g2.begin();

  // 3) Camera & Web server
  Serial.println(F("[INIT] Camera/Web begin"));
  bool cameraOk = initCameraAndServer();
  if (!cameraOk) {
    Serial.println(F("Camera/Web server init failed, lock subsystem remains active."));
  }

  Serial.println(F("[INIT] ESP-NOW begin"));
  espNowReady = initEspNow();

  // 4) Servo
  Serial.println(F("[INIT] Servo begin"));
  servoInit();
  servoWriteAngle(SERVO_LOCK_ANGLE);
  doorLocked = true;
  updateDisplay("LOCK");
  sendDoorStateToC6(true, DOOR_SOURCE_AUTO, DOOR_COMMAND_LOCK);

  Serial.println(F("System ready"));
}

void loop() {
  // Auto lock after timeout
  if (!emergencyHoldOpen && isUnlocked && millis() - unlockTimer >= UNLOCK_DURATION) {
    lockDoorAndReport(DOOR_SOURCE_AUTO, DOOR_COMMAND_LOCK);
    Serial.println(F("Auto lock after timeout"));
  }

  if (messageReceived) {
    char msg[64];

    noInterrupts();
    memcpy(msg, receivedMessage, messageLength);
    msg[messageLength] = '\0';
    messageReceived = false;
    messageLength = 0;
    interrupts();

    char *sep = strchr(msg, ':');
    if (sep != NULL && sep > msg) {
      *sep = '\0';
      char *data = sep + 1;
      processCommand(msg, data);
    } else {
      processCommand(msg, (char *)"");
    }
  }

  delay(5);
}

bool initEspNow() {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("[ESP-NOW] WiFi未连接，跳过初始化"));
    return false;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("[ESP-NOW] 初始化失败"));
    return false;
  }

  esp_now_register_recv_cb(handleEspNowPacket);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, ESP_NOW_BROADCAST_ADDR, 6);
  peerInfo.channel = WiFi.channel();
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println(F("[ESP-NOW] 广播peer添加失败"));
    return false;
  }

  Serial.print(F("[ESP-NOW] ready channel="));
  Serial.println(WiFi.channel());
  return true;
}

void sendDoorStateToC6(bool locked, uint8_t source, uint8_t reason) {
  if (!espNowReady) {
    return;
  }

  EspNowDoorStatePacket packet = {};
  packet.type = ESPNOW_MSG_DOOR_STATE;
  packet.locked = locked ? 1 : 0;
  packet.source = source;
  packet.reason = reason;

  esp_err_t result = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (result == ESP_OK) {
    Serial.print(F("[ESP-NOW] door state locked="));
    Serial.print(locked ? F("1") : F("0"));
    Serial.print(F(" source="));
    Serial.print(source);
    Serial.print(F(" reason="));
    Serial.println(reason);
  } else {
    Serial.print(F("[ESP-NOW] door state send failed, err="));
    Serial.println((int)result);
  }
}

void openDoorAndReport(uint8_t source, uint8_t reason) {
  servoWriteAngle(SERVO_OPEN_ANGLE);
  doorLocked = false;
  bool keepOpenForEmergency = emergencyHoldOpen ||
                              (source == DOOR_SOURCE_ESP_NOW &&
                               (reason == DOOR_REASON_FIRE || reason == DOOR_REASON_GAS));
  if (keepOpenForEmergency) {
    isUnlocked = false;
    unlockTimer = 0;
  } else {
    isUnlocked = true;
    unlockTimer = millis();
  }
  updateDisplay("OPEN");
  sendDoorStateToC6(false, source, reason);
}

void lockDoorAndReport(uint8_t source, uint8_t reason) {
  servoWriteAngle(SERVO_LOCK_ANGLE);
  doorLocked = true;
  isUnlocked = false;
  if (source == DOOR_SOURCE_ESP_NOW) {
    emergencyHoldOpen = false;
    emergencyHoldReason = DOOR_REASON_UNKNOWN;
  }
  updateDisplay("LOCK");
  sendDoorStateToC6(true, source, reason);
}

void handleEspNowPacket(const esp_now_recv_info_t *info, const uint8_t *incomingData, int length) {
  if (length != (int)sizeof(EspNowDoorCommandPacket)) {
    return;
  }

  const uint8_t *macAddr = (info != nullptr) ? info->src_addr : nullptr;
  if (macAddr == nullptr) {
    return;
  }

  EspNowDoorCommandPacket packet;
  memcpy(&packet, incomingData, sizeof(packet));
  if (packet.type != ESPNOW_MSG_DOOR_COMMAND) {
    return;
  }

  Serial.print(F("[ESP-NOW] command received from "));
  for (int i = 0; i < 6; i++) {
    if (i > 0) {
      Serial.print(':');
    }
    if (macAddr[i] < 16) {
      Serial.print('0');
    }
    Serial.print(macAddr[i], HEX);
  }
  Serial.print(F(" command="));
  Serial.print(packet.command);
  Serial.print(F(" reason="));
  Serial.println(packet.reason);

  if (packet.command == DOOR_COMMAND_OPEN) {
    if (packet.reason == DOOR_REASON_FIRE || packet.reason == DOOR_REASON_GAS) {
      emergencyHoldOpen = true;
      emergencyHoldReason = packet.reason;
      Serial.print(F("[ESP-NOW] emergency hold open reason="));
      Serial.println(packet.reason);
    }
    openDoorAndReport(DOOR_SOURCE_ESP_NOW, packet.reason);
  } else if (packet.command == DOOR_COMMAND_LOCK) {
    if (emergencyHoldOpen) {
      Serial.println(F("[ESP-NOW] emergency clear, lock enabled"));
    }
    lockDoorAndReport(DOOR_SOURCE_ESP_NOW, packet.reason);
  }
}

// ------------------------------------------------------------
// Camera & WiFi & Web Server
// ------------------------------------------------------------
static bool initCameraAndServer() {
  Serial.println(F("[CAM] Build config"));
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size = FRAMESIZE_UXGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 1;

  if (config.pixel_format == PIXFORMAT_JPEG) {
    if (psramFound()) {
      config.jpeg_quality = 10;
      config.fb_count = 2;
      config.grab_mode = CAMERA_GRAB_LATEST;
    } else {
      config.frame_size = FRAMESIZE_SVGA;
      config.fb_location = CAMERA_FB_IN_DRAM;
    }
  } else {
    config.frame_size = FRAMESIZE_240X240;
#if CONFIG_IDF_TARGET_ESP32S3
    config.fb_count = 2;
#endif
  }

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  Serial.println(F("[CAM] esp_camera_init start"));
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    return false;
  }
  Serial.println(F("[CAM] esp_camera_init done"));

  sensor_t *s = esp_camera_sensor_get();
  if (s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  }

  if (config.pixel_format == PIXFORMAT_JPEG) {
    s->set_framesize(s, FRAMESIZE_QVGA);
  }

#if defined(CAMERA_MODEL_M5STACK_WIDE) || defined(CAMERA_MODEL_M5STACK_ESP32CAM)
  s->set_vflip(s, 1);
  s->set_hmirror(s, 1);
#endif

#if defined(CAMERA_MODEL_ESP32S3_EYE)
  s->set_vflip(s, 1);
#endif

#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif

  Serial.println(F("[CAM] WiFi begin"));
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);

  Serial.print(F("WiFi connecting"));
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("WiFi connect timeout"));
    return false;
  }

  Serial.println(F("WiFi connected"));
  startCameraServer();

  Serial.print(F("Camera Ready! Use 'http://"));
  Serial.print(WiFi.localIP());
  Serial.println(F("' to connect"));
  return true;
}

// ------------------------------------------------------------
// I2C Slave callback
// ------------------------------------------------------------
void receiveEvent(int howMany) {
  if (howMany == 0 || howMany >= 63) {
    return;
  }

  byte idx = 0;
  while (Wire.available() && idx < 63) {
    receivedMessage[idx++] = Wire.read();
  }

  receivedMessage[idx] = '\0';
  messageLength = idx;
  messageReceived = true;
}

// ------------------------------------------------------------
// Command processor
// ------------------------------------------------------------
void processCommand(char *command, char *data) {
  if (strcmp(command, "UNLOCK") == 0 || strcmp(command, "OPEN") == 0) {
    Serial.println(F("[SERVO] Command OPEN"));
    openDoorAndReport(DOOR_SOURCE_I2C, DOOR_COMMAND_OPEN);
  } else if (strcmp(command, "LOCK") == 0) {
    Serial.println(F("[SERVO] Command LOCK"));
    lockDoorAndReport(DOOR_SOURCE_I2C, DOOR_COMMAND_LOCK);
  } else if (strcmp(command, "DISPLAY") == 0) {
    updateDisplay(data);
  } else if (strcmp(command, "PASSWORD") == 0) {
    showPassword(data);
  } else if (strcmp(command, "ENROLL_ID") == 0) {
    showEnrollId(data);
  } else if (strcmp(command, "STATUS") == 0) {
    updateDisplay(data);
  } else {
    Serial.print(F("Unknown command: "));
    Serial.println(command);
  }
}

// ------------------------------------------------------------
// OLED Display
// ------------------------------------------------------------
void updateDisplay(const char *state) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_10x20_tr);

  if (strcmp(state, "LOCK") == 0) {
    u8g2.drawStr(20, 25, "DOOR LOCK");
    u8g2.drawStr(40, 50, "LOCKED");
  } else if (strcmp(state, "OPEN") == 0 || strcmp(state, "UNLOCK") == 0) {
    u8g2.drawStr(20, 25, "DOOR LOCK");
    u8g2.drawStr(40, 50, "OPEN");
  } else if (strcmp(state, "CLEAR") == 0) {
    u8g2.drawStr(20, 25, "DOOR LOCK");
    u8g2.drawStr(40, 50, "LOCKED");
  } else if (strcmp(state, "WRONG_PASS") == 0) {
    u8g2.drawStr(10, 25, "WRONG");
    u8g2.drawStr(30, 50, "PASSWORD");
  } else if (strcmp(state, "ENROLL_ID") == 0) {
    u8g2.drawStr(10, 25, "ENTER");
    u8g2.drawStr(10, 50, "FINGER ID");
  } else if (strcmp(state, "ENROLLING") == 0) {
    u8g2.drawStr(10, 25, "FINGER");
    u8g2.drawStr(10, 50, "ENROLLING");
  } else if (strcmp(state, "ENROLL_SUCCESS") == 0) {
    u8g2.drawStr(10, 25, "ENROLL");
    u8g2.drawStr(10, 50, "SUCCESS");
  } else if (strcmp(state, "ENROLL_FAIL") == 0) {
    u8g2.drawStr(10, 25, "ENROLL");
    u8g2.drawStr(10, 50, "FAILED");
  } else if (strcmp(state, "BLOCKED") == 0) {
    u8g2.drawStr(20, 25, "SYSTEM");
    u8g2.drawStr(20, 50, "LOCKED");
  } else {
    u8g2.drawStr(10, 25, "RFID UID:");
    u8g2.drawStr(10, 50, state);
  }

  u8g2.sendBuffer();
}

void showPassword(const char *stars) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_10x20_tr);
  u8g2.drawStr(10, 25, "PASSWORD:");
  u8g2.drawStr(50, 50, stars);
  u8g2.sendBuffer();
}

void showEnrollId(const char *id) {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_10x20_tr);
  u8g2.drawStr(10, 25, "FINGER ID:");
  u8g2.drawStr(50, 50, id);
  u8g2.sendBuffer();
}

// ------------------------------------------------------------
// Servo Control
// ------------------------------------------------------------
void servoInit() {
  servoPwmReady = false;
  activeServoPin = SERVO_PIN;

  servoPwmReady = ledcAttachChannel(activeServoPin, SERVO_PWM_FREQ, SERVO_PWM_RES_BITS, SERVO_PWM_CHANNEL);
  if (!servoPwmReady) {
    Serial.println(F("[INIT] Servo ledcAttachChannel failed"));
    return;
  }

  Serial.print(F("[INIT] Servo PWM attached on GPIO "));
  Serial.print(activeServoPin);
  Serial.print(F(", channel "));
  Serial.println(SERVO_PWM_CHANNEL);
}

void servoWriteAngle(uint8_t angle) {
  if (!servoPwmReady) {
    Serial.println(F("[SERVO] PWM not ready"));
    return;
  }

  if (angle > 180) {
    angle = 180;
  }

  if (currentServoAngle < 0) {
    servoWriteAngleRaw(angle);
    currentServoAngle = angle;
    return;
  }

  int target = angle;
  int start = currentServoAngle;
  if (start == target) {
    servoWriteAngleRaw((uint8_t)target);
    return;
  }

  int dir = (target > start) ? 1 : -1;
  int preload = target - (dir * SERVO_PRELOAD_DEG);
  if (preload < 0) {
    preload = 0;
  } else if (preload > 180) {
    preload = 180;
  }

  servoRampTo(preload);
  servoRampTo(target);
  delay(SERVO_SETTLE_DELAY_MS);
  servoWriteAngleRaw((uint8_t)target);
  currentServoAngle = target;
}

static void servoRampTo(int target) {
  if (target < 0) {
    target = 0;
  } else if (target > 180) {
    target = 180;
  }

  int start = currentServoAngle;
  if (start < 0) {
    servoWriteAngleRaw((uint8_t)target);
    currentServoAngle = target;
    return;
  }

  if (start == target) {
    return;
  }

  int dir = (target > start) ? 1 : -1;
  int step = SERVO_STEP_DEG;
  if (step < 1) {
    step = 1;
  }

  for (int a = start; a != target; a += (dir * step)) {
    int next = a + (dir * step);
    if ((dir > 0 && next > target) || (dir < 0 && next < target)) {
      next = target;
    }
    servoWriteAngleRaw((uint8_t)next);
    currentServoAngle = next;
    delay(SERVO_STEP_DELAY_MS);
  }
}

static void servoWriteAngleRaw(uint8_t angle) {
  if (angle > 180) {
    angle = 180;
  }

  uint32_t pulseUs = SERVO_MIN_PULSE_US + ((uint32_t)angle * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180;
  uint32_t duty = (pulseUs * ((1UL << SERVO_PWM_RES_BITS) - 1UL)) / SERVO_PERIOD_US;
  Serial.print(F("[SERVO] angle="));
  Serial.print(angle);
  Serial.print(F(" pulseUs="));
  Serial.print(pulseUs);
  Serial.print(F(" duty="));
  Serial.println(duty);
  ledcWrite(activeServoPin, duty);
}

// ------------------------------------------------------------
// Face unlock trigger (called from app_httpd.cpp)
// ------------------------------------------------------------
void face_unlock_trigger() {
  Serial.println("[FACE] Unlock triggered by Python");
  openDoorAndReport(DOOR_SOURCE_FACE, DOOR_COMMAND_OPEN);
}

// ------------------------------------------------------------
// LED Flash (if defined)
// ------------------------------------------------------------
// void setupLedFlash() {
// #if defined(LED_GPIO_NUM)
//   ledcAttach(LED_GPIO_NUM, 5000, 8);
// #else
//   Serial.println(F("LED flash is disabled -> LED_GPIO_NUM undefined"));
// #endif
// }