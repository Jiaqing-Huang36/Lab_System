/*
 *  This sketch fixes the MQ2 measuring issue when using Wifi.h
 *  Wifi.h deactivates pin 25 analogical input on esp32.ino default sketch.
 *  This is because Wifi.h works only with ADC1 for analogical measurement
 *  Please check the esp32-wroom-32d.jpg image on ESP32 folder
 * 

 * ADC1 GPIO
 * ADC1_CH0 (GPIO 36) // MQ2
 * ADC1_CH1 (GPIO 37) 
 * ADC1_CH2 (GPIO 38) 
 * ADC1_CH3 (GPIO 39) // MQ3
 * ADC1_CH4 (GPIO 32) // MQ8
 * ADC1_CH5 (GPIO 33) 
 * ADC1_CH6 (GPIO 34) // MQ4
 * ADC1_CH7 (GPIO 35) // MQ7
 *
 * ADC2 GPIO
 * ADC2_CH0 (GPIO 4)
 * ADC2_CH1 (GPIO 0)
 * ADC2_CH2 (GPIO 2)
 * ADC2_CH3 (GPIO 15)
 * ADC2_CH4 (GPIO 13)
 * ADC2_CH5 (GPIO 12)
 * ADC2_CH6 (GPIO 14)
 * ADC2_CH7 (GPIO 27)
 * ADC2_CH8 (GPIO 25)
 * ADC2_CH9 (GPIO 26)
 *
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
//Include the library
#include <Adafruit_AHTX0.h>   //AHT20
#include <MQUnifiedsensor.h>    //MQ

/************************Hardware Related Macros************************************/
#define         Board                   ("ESP-32") // Wemos ESP-32 or other board, whatever have ESP32 core.
#define         Voltage_Resolution      (3.3) // 3V3 <- IMPORTANT. Source: https://randomnerdtutorials.com/esp32-adc-analog-read-arduino-ide/
#define         ADC_Bit_Resolution      (12) // ESP-32 bit resolution. Source: https://randomnerdtutorials.com/esp32-adc-analog-read-arduino-ide/

// Pin definitions (check esp32-wroom-32d.jpg)
#define         Pin_MQ2                     (36)
#define         Pin_MQ3                     (39)
#define         Pin_MQ4                     (34)
#define         Pin_MQ7                     (35)
#define         Pin_MQ8                     (32)

/***********************Software Related Macros************************************/
#define         Type_MQ2                ("MQ-2")
#define         RatioMQ2CleanAir        (9.83) // RS/R0 in clean air

#define         Type_MQ3                ("MQ-3")
#define         RatioMQ3CleanAir        (60)   // RS/R0 in clean air

#define         Type_MQ4                ("MQ-4")
#define         RatioMQ4CleanAir        (4.4)  // RS/R0 in clean air

#define         Type_MQ7                ("MQ-7")
#define         RatioMQ7CleanAir        (27.5) // RS/R0 in clean air

#define         Type_MQ8                ("MQ-8")
#define         RatioMQ8CleanAir        (70)   // RS/R0 in clean air

/*****************************Globals***********************************************/
Adafruit_AHTX0 aht;  // AHT20 sensor object

MQUnifiedsensor MQ2(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin_MQ2, Type_MQ2);
MQUnifiedsensor MQ3(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin_MQ3, Type_MQ3);
MQUnifiedsensor MQ4(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin_MQ4, Type_MQ4);
MQUnifiedsensor MQ7(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin_MQ7, Type_MQ7);
MQUnifiedsensor MQ8(Board, Voltage_Resolution, ADC_Bit_Resolution, Pin_MQ8, Type_MQ8);

/*****************************Network Globals***************************************/
const uint8_t ESPNOW_DEFAULT_CHANNEL = 1;
const uint8_t ESPNOW_MIN_CHANNEL = 1;
const uint8_t ESPNOW_MAX_CHANNEL = 13;
const unsigned long CHANNEL_HOP_INTERVAL_MS = 800;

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
} SensorPacket;
#pragma pack(pop)

enum EspNowMessageType : uint8_t {
  ESPNOW_MSG_SENSOR = 1,
  ESPNOW_MSG_DOOR_STATE = 2,
  ESPNOW_MSG_DOOR_COMMAND = 3,
  ESPNOW_MSG_FIRE_STATUS = 4,
  ESPNOW_MSG_FIRE_CONTROL = 5,
};

bool espNowReady = false;
unsigned long lastWaitLogAt = 0;
uint8_t currentChannel = ESPNOW_DEFAULT_CHANNEL;
bool c6ChannelLocked = false;
unsigned long lastChannelHopAt = 0;

void ensureEspNowReady();
bool initEspNow();
bool setEspNowChannel(uint8_t channel);
void hopChannelIfNeeded();
void onEspNowDataSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status);
void onEspNowDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int length);
void sendDataToEsp32C6(float temperature, float humidity, float mq2, float mq3, float mq4, float mq7, float mq8);

void setup()
{
  // Init the serial port communication - to debug the library
  Serial.begin(115200);
  delay(10);

  // Initialize AHT20
  if (!aht.begin()) {
    Serial.println("Could not find AHT20 sensor, check wiring!");
    while (1) delay(10);
  }
  Serial.println("AHT20 found!");

  // Set math model to calculate PPM concentration and constants
  // MQ2: LPG (changed from H2 per user request)
  MQ2.setRegressionMethod(1);
  MQ2.setA(574.25); MQ2.setB(-2.222);  // LPG coefficients

  // MQ3: Alcohol (changed from Benzene)
  MQ3.setRegressionMethod(1);
  MQ3.setA(0.3934); MQ3.setB(-1.504);  // Alcohol coefficients

  // MQ4: CH4 (methane)
  MQ4.setRegressionMethod(1);
  MQ4.setA(1012.7); MQ4.setB(-2.786);

  // MQ7: CO
  MQ7.setRegressionMethod(1);
  MQ7.setA(99.042); MQ7.setB(-1.518);

  // MQ8: H2
  MQ8.setRegressionMethod(1);
  MQ8.setA(976.97); MQ8.setB(-0.688);

  /*****************************  MQ Init ********************************************/
  MQ2.init();
  MQ3.init();
  MQ4.init();
  MQ7.init();
  MQ8.init();

  /*****************************  MQ Calibration ********************************************/
  Serial.print("Calibrating please wait.");

  float calcR0 = 0;
  for(int i = 1; i<=10; i ++)
  {
    MQ2.update();
    calcR0 += MQ2.calibrate(RatioMQ2CleanAir);
    Serial.print(".");
  }
  MQ2.setR0(calcR0/10);
  Serial.println("  done!.");
  if(isinf(calcR0)) {Serial.println("Warning: Connection issue, R0 is infinite (Open circuit detected) please check your wiring and supply"); while(1);}
  if(calcR0 == 0){Serial.println("Warning: Connection issue found, R0 is zero (Analog pin shorts to ground) please check your wiring and supply"); while(1);}

  calcR0 = 0;
  for(int i = 1; i<=10; i ++)
  {
    MQ3.update();
    calcR0 += MQ3.calibrate(RatioMQ3CleanAir);
    Serial.print(".");
  }
  MQ3.setR0(calcR0/10);
  Serial.println("  done!.");
  if(isinf(calcR0)) {Serial.println("Warning: Connection issue, R0 is infinite (Open circuit detected) please check your wiring and supply"); while(1);}
  if(calcR0 == 0){Serial.println("Warning: Connection issue found, R0 is zero (Analog pin shorts to ground) please check your wiring and supply"); while(1);}

  calcR0 = 0;
  for(int i = 1; i<=10; i ++)
  {
    MQ4.update();
    calcR0 += MQ4.calibrate(RatioMQ4CleanAir);
    Serial.print(".");
  }
  MQ4.setR0(calcR0/10);
  Serial.println("  done!.");
  if(isinf(calcR0)) {Serial.println("Warning: Connection issue, R0 is infinite (Open circuit detected) please check your wiring and supply"); while(1);}
  if(calcR0 == 0){Serial.println("Warning: Connection issue found, R0 is zero (Analog pin shorts to ground) please check your wiring and supply"); while(1);}

  calcR0 = 0;
  for(int i = 1; i<=10; i ++)
  {
    MQ7.update();
    calcR0 += MQ7.calibrate(RatioMQ7CleanAir);
    Serial.print(".");
  }
  MQ7.setR0(calcR0/10);
  Serial.println("  done!.");
  if(isinf(calcR0)) {Serial.println("Warning: Connection issue, R0 is infinite (Open circuit detected) please check your wiring and supply"); while(1);}
  if(calcR0 == 0){Serial.println("Warning: Connection issue found, R0 is zero (Analog pin shorts to ground) please check your wiring and supply"); while(1);}

  calcR0 = 0;
  for(int i = 1; i<=10; i ++)
  {
    MQ8.update();
    calcR0 += MQ8.calibrate(RatioMQ8CleanAir);
    Serial.print(".");
  }
  MQ8.setR0(calcR0/10);
  Serial.println("  done!.");
  if(isinf(calcR0)) {Serial.println("Warning: Connection issue, R0 is infinite (Open circuit detected) please check your wiring and supply"); while(1);}
  if(calcR0 == 0){Serial.println("Warning: Connection issue found, R0 is zero (Analog pin shorts to ground) please check your wiring and supply"); while(1);}

  Serial.println();
  Serial.println("ESP-NOW only mode (no AP connection)");
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);
  WiFi.setSleep(false);

  if (!setEspNowChannel(currentChannel)) {
    Serial.println("Set ESP-NOW channel failed");
  }

  Serial.print("Local MAC: ");
  Serial.println(WiFi.macAddress());
  Serial.print("ESP-NOW start channel: ");
  Serial.println(currentChannel);

  if (!espNowReady) {
    espNowReady = initEspNow();
  }
}

void loop()
{
  ensureEspNowReady();
  hopChannelIfNeeded();

  // Read AHT20
  sensors_event_t humidity, temp;
  aht.getEvent(&humidity, &temp);
  Serial.print("Temperature: "); Serial.print(temp.temperature); Serial.print(" degrees C;");
  Serial.print("Humidity: "); Serial.print(humidity.relative_humidity); Serial.print("% RH;");

  // Update MQ sensors
  MQ2.update();
  MQ3.update();
  MQ4.update();
  MQ7.update();
  MQ8.update();
  float mq2Value = MQ2.readSensor(false, 0.0f);
  float mq3Value = MQ3.readSensor(false, 0.0f);
  float mq4Value = MQ4.readSensor(false, 0.0f);
  float mq7Value = MQ7.readSensor(false, 0.0f);
  float mq8Value = MQ8.readSensor(false, 0.0f);

  // Print values to serial
  Serial.print("MQ2: "); Serial.print(mq2Value); Serial.print(" PPM; ");
  Serial.print("MQ3: "); Serial.print(mq3Value); Serial.print(" PPM; ");
  Serial.print("MQ4: "); Serial.print(mq4Value); Serial.print(" PPM; ");
  Serial.print("MQ7: "); Serial.print(mq7Value); Serial.print(" PPM; ");
  Serial.print("MQ8: "); Serial.print(mq8Value); Serial.println(" PPM");

  // Send data to C6 gateway
  sendDataToEsp32C6(
    temp.temperature,
    humidity.relative_humidity,
    mq2Value,
    mq3Value,
    mq4Value,
    mq7Value,
    mq8Value
  );

  delay(500);
}

void ensureEspNowReady() {
  if (espNowReady) {
    return;
  }

  if (millis() - lastWaitLogAt > 3000) {
    Serial.println("ESP-NOW not ready, retry init...");
    lastWaitLogAt = millis();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  setEspNowChannel(currentChannel);
  espNowReady = initEspNow();
}

void hopChannelIfNeeded() {
  if (!espNowReady || c6ChannelLocked) {
    return;
  }

  unsigned long now = millis();
  if (now - lastChannelHopAt < CHANNEL_HOP_INTERVAL_MS) {
    return;
  }

  uint8_t nextChannel = currentChannel + 1;
  if (nextChannel > ESPNOW_MAX_CHANNEL) {
    nextChannel = ESPNOW_MIN_CHANNEL;
  }

  if (setEspNowChannel(nextChannel)) {
    currentChannel = nextChannel;
    Serial.print("[ADAPT] hop to channel ");
    Serial.println(currentChannel);
  }
  lastChannelHopAt = now;
}

bool setEspNowChannel(uint8_t channel) {
  if (channel < 1 || channel > 13) {
    return false;
  }

  esp_err_t err = esp_wifi_set_promiscuous(true);
  if (err != ESP_OK) {
    return false;
  }

  err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  return err == ESP_OK;
}

bool initEspNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW初始化失败");
    return false;
  }

  esp_now_register_send_cb(onEspNowDataSent);
  esp_now_register_recv_cb(onEspNowDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, ESP_NOW_BROADCAST_ADDR, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;
  peerInfo.ifidx = WIFI_IF_STA;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("ESP-NOW广播peer添加失败");
    return false;
  }

  Serial.print("ESP-NOW已就绪, channel=");
  Serial.println(currentChannel);
  return true;
}

void onEspNowDataSent(const wifi_tx_info_t *txInfo, esp_now_send_status_t status) {
  (void)txInfo;
  Serial.print("ESP-NOW发送状态: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "SUCCESS" : "FAIL");
}

void onEspNowDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int length) {
  (void)info;
  if (length <= 0 || incomingData == nullptr || c6ChannelLocked) {
    return;
  }

  uint8_t packetType = incomingData[0];
  // 仅用于信道自适应锁定：识别 C6 下发的控制包后锁定当前信道。
  if (packetType == ESPNOW_MSG_DOOR_STATE ||
      packetType == ESPNOW_MSG_DOOR_COMMAND ||
      packetType == ESPNOW_MSG_FIRE_CONTROL) {
    c6ChannelLocked = true;
    Serial.print("[ADAPT] lock channel=");
    Serial.println(currentChannel);
  }
}

void sendDataToEsp32C6(float temperature, float humidity, float mq2, float mq3, float mq4, float mq7, float mq8) {
  if (!espNowReady) {
    if (millis() - lastWaitLogAt > 3000) {
      Serial.println("等待ESP-NOW就绪...（尚未发送传感数据）");
      lastWaitLogAt = millis();
    }
    return;
  }

  temperature = roundf(temperature * 100.0f) / 100.0f;
  humidity = roundf(humidity * 100.0f) / 100.0f;
  mq2 = roundf(mq2 * 100.0f) / 100.0f;
  mq3 = roundf(mq3 * 100.0f) / 100.0f;
  mq4 = roundf(mq4 * 100.0f) / 100.0f;
  mq7 = roundf(mq7 * 100.0f) / 100.0f;
  mq8 = roundf(mq8 * 100.0f) / 100.0f;

  SensorPacket packet = {};
  packet.type = ESPNOW_MSG_SENSOR;
  packet.temperature = temperature;
  packet.humidity = humidity;
  packet.mq2 = mq2;
  packet.mq3 = mq3;
  packet.mq4 = mq4;
  packet.mq7 = mq7;
  packet.mq8 = mq8;

  esp_err_t result = esp_now_send(ESP_NOW_BROADCAST_ADDR, (const uint8_t *)&packet, sizeof(packet));
  if (result == ESP_OK) {
    Serial.println("ESP-NOW已发送传感数据");
  } else {
    Serial.print("ESP-NOW发送失败, err=");
    Serial.println((int)result);
  }
}