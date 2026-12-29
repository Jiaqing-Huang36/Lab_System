/*
 * 消防专用模块 - ESP32-S3-CAM
 * 功能：
 *   1. 通过 ESP-NOW 接收 C6 网关的火灾/燃气开门联动命令
 *   2. 控制继电器模拟断电 (GPIO 14)
 *   3. 驱动 L298N 控制水泵和风扇 (GPIO 38~42, GPIO 21)
 *   4. 内置摄像头通过 WiFi 提供网页预览与抓拍
 *
 * 硬件连接：
 *   - 继电器    : GPIO 14 (低电平触发)
 *   - L298N IN1 : GPIO 38
 *   - L298N IN2 : GPIO 39
 *   - L298N IN3 : GPIO 40
 *   - L298N IN4 : GPIO 41
 *   - L298N ENA : GPIO 42
 *   - L298N ENB : GPIO 21
 *
 * 注意事项：
 *   - 请根据实际网络修改 WiFi 配置
 *   - 摄像头引脚采用 ESP32-S3-EYE 风格，避开常见冲突引脚
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_timer.h>
#include <img_converters.h>
#include <Adafruit_NeoPixel.h>
#include "board_config.h"

// ===================== WiFi 配置 =====================
const char* ssid     = "OPPO Reno10 5G";
const char* password = "Ecoli7h3j";

// ===================== 引脚定义 =====================
#define RELAY_PIN       14   // 继电器控制（低电平吸合）
#define L298N_IN1       38   // L298N 水泵方向控制 1
#define L298N_IN2       39   // L298N 水泵方向控制 2
#define L298N_IN3       40   // L298N 风扇方向控制 1
#define L298N_IN4       41   // L298N 风扇方向控制 2
#define L298N_ENA       42   // L298N 水泵 PWM 使能
#define L298N_ENB       21   // L298N 风扇 PWM 使能
#define FLAME_SENSOR_PIN 2   // 红外火焰传感器输入

#define ALERT_STRIP_PIN 45   // WS2812 灯带数据脚
#define ALERT_STRIP_PIXELS 15 // 灯珠数量

#define MOTOR_PWM_FREQ_HZ 1000   // 电机 PWM 频率
#define MOTOR_PWM_RES_BITS 8     // 电机 PWM 分辨率
#define MOTOR_PWM_MAX_DUTY 255   // 电机 PWM 满占空比
#define MOTOR_ENA_CHANNEL 6      // 水泵 PWM 通道号
#define MOTOR_ENB_CHANNEL 7      // 风扇 PWM 通道号

#define FAN_LEVEL_OFF 0    // 风扇关闭
#define FAN_LEVEL_LOW 1    // 风扇低速
#define FAN_LEVEL_HIGH 2   // 风扇高速

#define FLAME_ACTIVE_LEVEL LOW   // 火焰传感器有效电平

#define ALERT_MODE_OFF 0      // 灯带关闭
#define ALERT_MODE_WARNING 1  // 警告灯效
#define ALERT_MODE_DANGER 2   // 危险灯效

#define ALERT_ANIM_STEP_MS 30            // 灯效最小刷新间隔
#define ALERT_WARNING_CYCLE_MS 1200      // 警告双闪总周期（ms）
#define ALERT_WARNING_FLASH_MS 120        // 警告单次闪亮时长（ms）
#define ALERT_WARNING_FLASH_GAP_MS 120    // 警告双闪之间间隔（ms）
#define ALERT_DANGER_CYCLE_MS 600         // 危险爆闪总周期（ms）
#define ALERT_DANGER_BURST_MS 360         // 危险爆闪活跃窗口（ms）
#define ALERT_DANGER_ALT_MS 60            // 危险红白交替节拍（ms）

#define VISION_FIRE_HOLD_MS 12000         // 视觉火情保持窗口，防止单帧误判后立刻清警

// OV5640 画质/流畅度预设：0=均衡, 1=低光稳定, 2=明亮清晰
#define CAM_PROFILE_BALANCED 0
#define CAM_PROFILE_LOW_LIGHT 1
#define CAM_PROFILE_BRIGHT_DETAIL 2
#define CAM_PROFILE CAM_PROFILE_BRIGHT_DETAIL

#pragma pack(push, 1)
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
  ESPNOW_MSG_DOOR_COMMAND = 3,
  ESPNOW_MSG_FIRE_STATUS = 4,
  ESPNOW_MSG_FIRE_CONTROL = 5,
};

// ===================== 全局变量 =====================
bool fireAlarmActive = false;
bool cameraReady = false;
bool wifiReady = false;
bool espNowReady = false;
unsigned long lastWifiRetryAt = 0;
bool flameDetected = false;
bool visionFireDetected = false;
unsigned long lastVisionFireAt = 0;
uint8_t fanLevel = FAN_LEVEL_OFF;
uint8_t mqStateFromC6 = 0;
uint8_t tempLevelFromC6 = 0;
uint8_t humidityLevelFromC6 = 0;
unsigned long lastFlameCheckAt = 0;
unsigned long lastFireStatusSentAt = 0;
bool motorPwmReady = false;
bool alertStripReady = false;
uint8_t currentAlertMode = ALERT_MODE_OFF;
unsigned long lastAlertRenderAt = 0;

static const uint8_t ESP_NOW_BROADCAST_ADDR[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
Adafruit_NeoPixel alertStrip(ALERT_STRIP_PIXELS, ALERT_STRIP_PIN, NEO_GRB + NEO_KHZ800);

// ===================== 函数声明 =====================
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len);
void OnDataSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status);
bool InitESPNow();
void ExecuteFireResponse();
void ResetFireResponse();
void ControlPumpAndFan(bool enable);
void ApplyVentilationByMqState(uint8_t mqState);
void SetRelay(bool cutPower);
bool initCameraAndServer();
void startCameraServer();
void setupLedFlash();
static void ensureServices();
void pollFlameSensor();
void onVisionFireResult(bool fireDetected);
bool isVisionFireActive();
void refreshFireAlarmState();
void sendFireStatusToC6();
void setPumpDuty(uint8_t duty);
void setFanDuty(uint8_t duty);
void initAlertStrip();
void updateAlertStrip();
void applyOv5640Preset(sensor_t* s, bool hasPsram);

// ===================== 初始化 =====================
void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  // 初始化输出引脚
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(L298N_IN1, OUTPUT);
  pinMode(L298N_IN2, OUTPUT);
  pinMode(L298N_IN3, OUTPUT);
  pinMode(L298N_IN4, OUTPUT);
  pinMode(L298N_ENA, OUTPUT);
  pinMode(L298N_ENB, OUTPUT);
  pinMode(FLAME_SENSOR_PIN, INPUT_PULLUP);

  motorPwmReady = ledcAttachChannel(L298N_ENA, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS, MOTOR_ENA_CHANNEL);
  motorPwmReady = ledcAttachChannel(L298N_ENB, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS, MOTOR_ENB_CHANNEL) && motorPwmReady;
  if (!motorPwmReady) {
    Serial.println("[FIRE] 电机PWM初始化失败，回退为数字输出模式");
  }

  // 默认状态：继电器释放，电机停止
  digitalWrite(RELAY_PIN, HIGH);    // 假设继电器低电平触发，高电平释放
  setPumpDuty(0);
  setFanDuty(0);
  ControlPumpAndFan(false);
  initAlertStrip();

  // 连接 WiFi (用于后续摄像头或网络功能)
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  WiFi.setSleep(false);
  Serial.print("Connecting to WiFi");
  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 15000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWiFi connected");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    wifiReady = true;
  } else {
    Serial.println("\nWiFi connection failed, will retry in background");
    // Stop the ongoing STA connect attempt to avoid repeated "sta is connecting" errors.
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_STA);
    wifiReady = false;
  }

  if (wifiReady) {
    cameraReady = initCameraAndServer();
    espNowReady = InitESPNow();
  }

  Serial.println("Fire module initialization complete.");
}

// ===================== 主循环 =====================
void loop() {
  ensureServices();
  pollFlameSensor();
  updateAlertStrip();

  if (!fireAlarmActive) {
    // 保持报警状态，主要通过继电器/水泵/风扇体现
  }

  if (fireAlarmActive) {
    // 报警状态下保持断电与全速排风/抽水
    delay(10);
  }

  if (espNowReady && millis() - lastFireStatusSentAt >= 3000) {
    sendFireStatusToC6();
  }

  delay(10);
}

// ===================== ESP-NOW 初始化 =====================
bool InitESPNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW initialization failed");
    return false;
  }

  esp_now_register_recv_cb(OnDataRecv);
  esp_now_register_send_cb(OnDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, ESP_NOW_BROADCAST_ADDR, 6);
  peerInfo.channel = WiFi.channel();
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;
  esp_now_add_peer(&peerInfo);

  Serial.println("ESP-NOW ready, waiting for C6 commands");
  sendFireStatusToC6();
  return true;
}

// ===================== ESP-NOW 接收回调 =====================
void OnDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  (void)info;
  if (len <= 0) {
    return;
  }

  uint8_t packetType = incomingData[0];

  if (packetType == ESPNOW_MSG_FIRE_CONTROL && len == (int)sizeof(EspNowFireControlPacket)) {
    EspNowFireControlPacket fireCtl;
    memcpy(&fireCtl, incomingData, sizeof(fireCtl));

    mqStateFromC6 = fireCtl.mqState;
    tempLevelFromC6 = fireCtl.tempLevel;
    humidityLevelFromC6 = fireCtl.humidityLevel;
    Serial.print("[ESP-NOW] fire control mq_state=");
    Serial.print(mqStateFromC6);
    Serial.print(" temp_level=");
    Serial.print(tempLevelFromC6);
    Serial.print(" humidity_level=");
    Serial.println(humidityLevelFromC6);

    // 风扇仅用于通风，因此无论是否火警都按通风策略更新风扇档位。
    ApplyVentilationByMqState(mqStateFromC6);
    sendFireStatusToC6();
    return;
  }

  Serial.print("[ESP-NOW] unexpected packet type=");
  Serial.print(packetType);
  Serial.print(" len=");
  Serial.println(len);
}

// ===================== ESP-NOW 发送回调 =====================
void OnDataSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status) {
  (void)txInfo;
  (void)status;
  // 可在此处理发送结果，本模块目前仅接收
}

// ===================== 执行火灾响应 =====================
void ExecuteFireResponse() {
  SetRelay(true);                // 模拟断电 (继电器吸合)
  // 火警执行只控制水泵，风扇由通风策略控制。
  digitalWrite(L298N_IN1, HIGH);
  digitalWrite(L298N_IN2, LOW);
  setPumpDuty(MOTOR_PWM_MAX_DUTY);
  Serial.println("[FIRE] response executed (pump only)");
}

// ===================== 复位消防设备 =====================
void ResetFireResponse() {
  SetRelay(false);
  // 复位时只关闭水泵，风扇状态维持通风策略。
  digitalWrite(L298N_IN1, LOW);
  digitalWrite(L298N_IN2, LOW);
  setPumpDuty(0);
  Serial.println("[FIRE] response reset (pump only)");
}

// ===================== 继电器控制 (模拟断电) =====================
void SetRelay(bool cutPower) {
  if (cutPower) {
    digitalWrite(RELAY_PIN, LOW);   // 低电平触发，继电器吸合
    Serial.println("Relay activated (power cut)");
  } else {
    digitalWrite(RELAY_PIN, HIGH);
    Serial.println("Relay released (power restored)");
  }
}

// ===================== L298N 电机控制 =====================
void ControlPumpAndFan(bool enable) {
  if (enable) {
    // 水泵正转
    digitalWrite(L298N_IN1, HIGH);
    digitalWrite(L298N_IN2, LOW);
    // 风扇正转
    digitalWrite(L298N_IN3, HIGH);
    digitalWrite(L298N_IN4, LOW);
    // 使能 PWM (全速)
    setPumpDuty(MOTOR_PWM_MAX_DUTY);
    setFanDuty(MOTOR_PWM_MAX_DUTY);
    Serial.println("[FIRE] pump and fan started");
  } else {
    digitalWrite(L298N_IN1, LOW);
    digitalWrite(L298N_IN2, LOW);
    digitalWrite(L298N_IN3, LOW);
    digitalWrite(L298N_IN4, LOW);
    setPumpDuty(0);
    setFanDuty(0);
    Serial.println("[FIRE] pump and fan stopped");
  }
}

void ApplyVentilationByMqState(uint8_t mqState) {
  // 仅控制风扇通道，不改动水泵状态。
  bool needStrongVent = (mqState == 2) || (tempLevelFromC6 >= 2) || (humidityLevelFromC6 >= 2);
  bool needMediumVent = (mqState == 1) || (tempLevelFromC6 == 1) || (humidityLevelFromC6 == 1);

  if (needStrongVent) {
    digitalWrite(L298N_IN3, HIGH);
    digitalWrite(L298N_IN4, LOW);
    setFanDuty(MOTOR_PWM_MAX_DUTY);
    fanLevel = FAN_LEVEL_HIGH;
    Serial.println("[FIRE] 强通风, 风扇全速");
  } else if (needMediumVent) {
    digitalWrite(L298N_IN3, HIGH);
    digitalWrite(L298N_IN4, LOW);
    setFanDuty(140);
    fanLevel = FAN_LEVEL_LOW;
    Serial.println("[FIRE] 中等通风, 风扇中速");
  } else {
    digitalWrite(L298N_IN3, LOW);
    digitalWrite(L298N_IN4, LOW);
    setFanDuty(0);
    fanLevel = FAN_LEVEL_OFF;
  }
}

void setPumpDuty(uint8_t duty) {
  if (motorPwmReady) {
    ledcWrite(L298N_ENA, duty);
  } else {
    digitalWrite(L298N_ENA, duty > 0 ? HIGH : LOW);
  }
}

void setFanDuty(uint8_t duty) {
  if (motorPwmReady) {
    ledcWrite(L298N_ENB, duty);
  } else {
    digitalWrite(L298N_ENB, duty > 0 ? HIGH : LOW);
  }
}

void initAlertStrip() {
  alertStrip.begin();
  alertStrip.clear();
  alertStrip.show();
  alertStripReady = true;
  Serial.print("[FIRE] alert strip ready, pin=");
  Serial.print(ALERT_STRIP_PIN);
  Serial.print(" pixels=");
  Serial.println(ALERT_STRIP_PIXELS);
}

void updateAlertStrip() {
  if (!alertStripReady) {
    return;
  }

  uint8_t nextMode = ALERT_MODE_OFF;
  if (fireAlarmActive || flameDetected || mqStateFromC6 == 2) {
    nextMode = ALERT_MODE_DANGER;
  } else if (mqStateFromC6 == 1) {
    nextMode = ALERT_MODE_WARNING;
  }

  unsigned long now = millis();
  if (nextMode == currentAlertMode && (now - lastAlertRenderAt) < ALERT_ANIM_STEP_MS) {
    return;
  }
  currentAlertMode = nextMode;
  lastAlertRenderAt = now;

  if (currentAlertMode == ALERT_MODE_OFF) {
    alertStrip.clear();
    alertStrip.show();
    return;
  }

  if (currentAlertMode == ALERT_MODE_WARNING) {
    unsigned long phase = now % ALERT_WARNING_CYCLE_MS;
    bool flashOn = false;
    if (phase < ALERT_WARNING_FLASH_MS) {
      flashOn = true;
    } else if (phase >= (ALERT_WARNING_FLASH_MS + ALERT_WARNING_FLASH_GAP_MS) &&
               phase < (ALERT_WARNING_FLASH_MS * 2 + ALERT_WARNING_FLASH_GAP_MS)) {
      flashOn = true;
    }

    uint32_t color = flashOn ? alertStrip.Color(220, 120, 0) : alertStrip.Color(0, 0, 0);
    for (uint16_t i = 0; i < alertStrip.numPixels(); i++) {
      alertStrip.setPixelColor(i, color);
    }
    alertStrip.show();
    return;
  }

  unsigned long phase = now % ALERT_DANGER_CYCLE_MS;
  uint32_t color = alertStrip.Color(0, 0, 0);
  if (phase < ALERT_DANGER_BURST_MS) {
    bool redPhase = ((phase / ALERT_DANGER_ALT_MS) % 2) == 0;
    color = redPhase ? alertStrip.Color(255, 0, 0) : alertStrip.Color(255, 255, 255);
  }
  for (uint16_t i = 0; i < alertStrip.numPixels(); i++) {
    alertStrip.setPixelColor(i, color);
  }
  alertStrip.show();
}

void pollFlameSensor() {
  if (millis() - lastFlameCheckAt < 200) {
    return;
  }
  lastFlameCheckAt = millis();

  bool nowDetected = digitalRead(FLAME_SENSOR_PIN) == FLAME_ACTIVE_LEVEL;
  if (nowDetected != flameDetected) {
    flameDetected = nowDetected;
    Serial.print("[FIRE] flame sensor changed -> ");
    Serial.println(flameDetected ? "DETECTED" : "CLEAR");
  }

  // 视觉火情过了保持窗口后会自动失效，需要周期刷新一次总状态。
  refreshFireAlarmState();
}

void onVisionFireResult(bool fireDetected) {
  if (fireDetected) {
    lastVisionFireAt = millis();
  }

  if (visionFireDetected != fireDetected) {
    visionFireDetected = fireDetected;
    Serial.print("[AI] vision result -> ");
    Serial.println(visionFireDetected ? "FIRE" : "SAFE");
  }

  refreshFireAlarmState();
}

bool isVisionFireActive() {
  if (visionFireDetected) {
    return true;
  }

  if (lastVisionFireAt == 0) {
    return false;
  }

  return (millis() - lastVisionFireAt) <= VISION_FIRE_HOLD_MS;
}

void refreshFireAlarmState() {
  bool shouldAlarm = flameDetected || isVisionFireActive();
  if (shouldAlarm == fireAlarmActive) {
    return;
  }

  fireAlarmActive = shouldAlarm;
  if (fireAlarmActive) {
    ExecuteFireResponse();
  } else {
    ResetFireResponse();
    ApplyVentilationByMqState(mqStateFromC6);
  }
  sendFireStatusToC6();
}

void sendFireStatusToC6() {
  if (!espNowReady) {
    return;
  }

  EspNowFireStatusPacket packet = {};
  packet.type = ESPNOW_MSG_FIRE_STATUS;
  packet.fireDetected = fireAlarmActive ? 1 : 0;

  esp_err_t res = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (res == ESP_OK) {
    lastFireStatusSentAt = millis();
    Serial.print("[ESP-NOW] fire status sent fire=");
    Serial.println(packet.fireDetected);
  }
}

static void ensureServices() {
  static unsigned long lastRetry = 0;
  wl_status_t wifiStatus = WiFi.status();

  if (wifiStatus != WL_CONNECTED) {
    // WL_IDLE_STATUS means STA is still connecting; do not call WiFi.begin again.
    if (wifiStatus == WL_IDLE_STATUS) {
      wifiReady = false;
      return;
    }

    if (millis() - lastRetry > 10000) {
      lastRetry = millis();
      Serial.println("[NET] reconnecting WiFi...");
      WiFi.disconnect(true, true);
      WiFi.mode(WIFI_STA);
      WiFi.begin(ssid, password);
      WiFi.setSleep(false);
    }
    wifiReady = false;
    if (espNowReady) {
      esp_now_deinit();
    }
    espNowReady = false;
    return;
  }

  wifiReady = true;

  if (!cameraReady) {
    cameraReady = initCameraAndServer();
  }

  if (!espNowReady) {
    espNowReady = InitESPNow();
  }
}

bool initCameraAndServer() {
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
  config.frame_size = FRAMESIZE_SVGA;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count = 2;

  if (psramFound()) {
    config.jpeg_quality = 10;
    config.fb_count = 2;
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.frame_size = FRAMESIZE_VGA;
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.jpeg_quality = 14;
  }

  Serial.println("[CAM] init start");
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[CAM] init failed 0x%x\n", err);
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr && s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, -2);
  } else if (s != nullptr && s->id.PID == OV5640_PID) {
    applyOv5640Preset(s, psramFound());
  }

  if (config.pixel_format == PIXFORMAT_JPEG && s != nullptr) {
    if (s->id.PID != OV5640_PID) {
      s->set_framesize(s, psramFound() ? FRAMESIZE_VGA : FRAMESIZE_QVGA);
    }
  }

#if defined(LED_GPIO_NUM)
  setupLedFlash();
#endif

  startCameraServer();
  Serial.print("[CAM] ready at http://");
  Serial.println(WiFi.localIP());
  return true;
}

void applyOv5640Preset(sensor_t* s, bool hasPsram) {
  if (s == nullptr) {
    return;
  }

  s->set_vflip(s, 1);

#if CAM_PROFILE == CAM_PROFILE_LOW_LIGHT
  // 低光稳定：优先降低码率和分辨率，提升暗光可视性并减少黑屏概率。
  s->set_framesize(s, FRAMESIZE_QVGA);
  s->set_quality(s, hasPsram ? 14 : 16);
  s->set_brightness(s, 1);
  s->set_contrast(s, 0);
  s->set_saturation(s, -1);
  s->set_aec2(s, 1);
  s->set_ae_level(s, 1);
  Serial.println("[CAM] OV5640 preset=LOW_LIGHT");
#elif CAM_PROFILE == CAM_PROFILE_BRIGHT_DETAIL
  // 消防实战固定参数：清晰优先，同时保证实时流不出现明显卡顿。
  s->set_framesize(s, FRAMESIZE_VGA);
  s->set_quality(s, hasPsram ? 10 : 12);
  s->set_brightness(s, 0);
  s->set_contrast(s, 1);
  s->set_saturation(s, 0);
  s->set_sharpness(s, 2);
  s->set_denoise(s, 1);
  s->set_aec2(s, 1);
  s->set_ae_level(s, 0);
  Serial.println("[CAM] OV5640 preset=BRIGHT_DETAIL");
#else
  // 均衡：兼顾流畅度和清晰度，作为默认推荐。
  s->set_framesize(s, hasPsram ? FRAMESIZE_VGA : FRAMESIZE_QVGA);
  s->set_quality(s, hasPsram ? 12 : 14);
  s->set_brightness(s, 0);
  s->set_contrast(s, 0);
  s->set_saturation(s, 0);
  s->set_aec2(s, 1);
  s->set_ae_level(s, 0);
  Serial.println("[CAM] OV5640 preset=BALANCED");
#endif
}
