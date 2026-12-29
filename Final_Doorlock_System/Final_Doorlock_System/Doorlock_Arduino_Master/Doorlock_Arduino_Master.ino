#include <SPI.h>
#include <MFRC522.h>
#include <Keypad.h>
#include <Adafruit_Fingerprint.h>
#include <Wire.h>

// I2C通信 (A4=SDA, A5=SCL)
#define ESP32_I2C_ADDRESS 0x08

// RFID配置
#define RST_PIN 9
#define SS_PIN 10
MFRC522 mfrc522(SS_PIN, RST_PIN);

// 键盘配置
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
  {'1','2','3','A'},
  {'4','5','6','B'},
  {'7','8','9','C'},
  {'*','0','#','D'}
};
byte rowPins[ROWS] = {2, 3, 4, 5};
byte colPins[COLS] = {6, 7, 8, A0};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// 指纹模块
SoftwareSerial fingerSerial(A2, A3);  // RX, TX
Adafruit_Fingerprint finger = Adafruit_Fingerprint(&fingerSerial);

// 蜂鸣器
#define BUZZER_PIN A1

// 错误次数限制
#define MAX_PASSWORD_ERRORS 3
#define MAX_RFID_ERRORS 3
#define MAX_FINGERPRINT_ERRORS 5

// 系统状态
char inputPassword[7] = "";  // 6位密码+结束符
char masterPassword[7] = "123456";
byte inEnrollMode = 0;  // 0=正常, 1=录入指纹, 2=删除指纹, 3=修改密码
int enrollId = 0;

// 指纹录入状态机
byte enrollStep = 0;  // 0=等待, 1=第一次采集, 2=等待移开, 3=第二次采集
unsigned long enrollTimer = 0;

// 开锁状态机
bool isUnlocked = false;
unsigned long unlockTimer = 0;
#define UNLOCK_DURATION 5000  // 开锁持续时间 5 秒

// 检测计时器
unsigned long lastRFIDCheck = 0;
unsigned long lastFingerCheck = 0;
#define RFID_CHECK_INTERVAL 50      // 50ms 快速响应
#define FINGER_CHECK_INTERVAL 200   // 200ms 快速响应

// 互斥访问标志
bool isRFIDActive = false;
bool isFingerprintActive = false;
bool fingerprintModuleReady = false;
bool rfidModuleReady = false;
unsigned long fingerprintCooldownUntil = 0;
uint8_t fingerprintErrorStreak = 0;

// SPI 通信状态重置计时器
unsigned long lastSPIReset = 0;
#define SPI_RESET_INTERVAL 15000   // 每15秒重置一次 SPI
unsigned long lastRFIDHealthCheck = 0;
unsigned long lastRFIDProbe = 0;
uint8_t rfidReadFailStreak = 0;
#define RFID_READ_FAIL_LIMIT 6
#define RFID_HEALTH_CHECK_INTERVAL 5000
#define RFID_PROBE_INTERVAL 3000
#define FINGERPRINT_COOLDOWN_MS 2500

// 授权RFID卡
const char* authorizedCards[] = {"8E 06 61 06", "6B AD CD 06"};
const byte numCards = 2;

// 错误计数
int passwordErrorCount = 0;
int rfidErrorCount = 0;
int fingerprintErrorCount = 0;

// 系统锁定
bool systemLocked = false;
unsigned long lockUntil = 0;
#define LOCK_DURATION 60000  // 1分钟

// ---------- 函数原型声明 ----------
void sendToESP32(const char* command, const char* data = "");
void beep(bool success);
void checkKeypad();
void handleNumberInput(char key);
void clearPassword();
void checkPassword();
void startEnrollFingerprint();
void processEnrollFingerprint();
void cancelEnroll();
void handleEnrollMode(char key);
void startDeleteFingerprint();
void startChangePassword();
void checkRFID();
void checkFingerprint();
void showSystemStatus();
bool waitForESP32Slave(unsigned long timeoutMs);
void scanI2CBus();
bool initRFIDReader();
bool isRFIDReaderAlive();

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  Serial.println(F("Arduino Master Init"));
  
  pinMode(BUZZER_PIN, OUTPUT);
  
  // 延迟等待 ESP32 完全初始化
  delay(1500);
  
  Wire.begin();
  Wire.setClock(50000);

  bool slaveReady = false;
  for (byte attempt = 1; attempt <= 5 && !slaveReady; attempt++) {
    scanI2CBus();
    slaveReady = waitForESP32Slave(1500);
    if (!slaveReady) {
      Serial.print(F("ESP32 I2C not ready, retry #"));
      Serial.println(attempt);
      delay(300);
    }
  }

  // Wait for ESP32 I2C slave to acknowledge before sending initial commands.
  if (!slaveReady) {
    Serial.println(F("ESP32 I2C slave not detected at boot"));
  }
  
  SPI.begin();
  rfidModuleReady = initRFIDReader();
  if (!rfidModuleReady) {
    Serial.println(F("RFID init failed, will retry in background"));
  }
  
  fingerSerial.begin(57600);
  delay(100);
 
  if (finger.verifyPassword()) {
    fingerprintModuleReady = true;
    finger.getTemplateCount();
    Serial.print(F("Stored templates: "));
    Serial.println(finger.templateCount);
    Serial.println(F("Fingerprint OK"));
    sendToESP32("STATUS", "OK");
  } else {
    fingerprintModuleReady = false;
    Serial.println(F("Stored templates: N/A"));
    Serial.println(F("Fingerprint Fail"));
    sendToESP32("STATUS", "FAIL");
  }
  
  delay(1000);
  sendToESP32("DISPLAY", "LOCK");
}

// ---------- loop ----------
void loop() {
  // 系统锁定处理
  if (systemLocked) {
    if (millis() >= lockUntil) {
      systemLocked = false;
      passwordErrorCount = 0;
      rfidErrorCount = 0;
      fingerprintErrorCount = 0;
      sendToESP32("DISPLAY", "LOCK");
    } else {
      static unsigned long lastLockDisplay = 0;
      if (millis() - lastLockDisplay > 5000) { // 每5秒刷新一次锁定显示
        lastLockDisplay = millis();
        sendToESP32("DISPLAY", "BLOCKED");
      }
      return; // 跳过所有开锁检测
    }
  }

  checkKeypad();

  if (!inEnrollMode) {
    unsigned long now = millis();

    if (!rfidModuleReady && (now - lastRFIDProbe >= RFID_PROBE_INTERVAL)) {
      lastRFIDProbe = now;
      rfidModuleReady = initRFIDReader();
      if (rfidModuleReady) {
        Serial.println(F("RFID recovered"));
      }
    }

    // 定期重置 SPI 通信
    if (now - lastSPIReset >= SPI_RESET_INTERVAL) {
      if (!isFingerprintActive) {
        mfrc522.PCD_Init();
        lastSPIReset = now;
      }
    }

    // 快速检测 RFID（仅在指纹非活跃时）
    if (!isFingerprintActive && now - lastRFIDCheck >= RFID_CHECK_INTERVAL) {
      checkRFID();
      lastRFIDCheck = now;
    }

    // 快速检测指纹（仅在 RFID 非活跃时）
    if (fingerprintModuleReady && millis() >= fingerprintCooldownUntil && !isRFIDActive && now - lastFingerCheck >= FINGER_CHECK_INTERVAL) {
      checkFingerprint();
      lastFingerCheck = now;
    }
  } else if (inEnrollMode == 1 && enrollStep > 0) {
    processEnrollFingerprint();
  }

  // 自动上锁
  if (isUnlocked && millis() - unlockTimer >= UNLOCK_DURATION) {
    isUnlocked = false;
    sendToESP32("LOCK");
    Serial.println(F("Lock timeout"));
  }

  delay(5);
}

// ---------- 功能函数 ----------
void sendToESP32(const char* command, const char* data) {
  Serial.print(F("Sending: "));
  Serial.print(command);
  if (data[0] != '\0') {
    Serial.print(F(":"));
    Serial.print(data);
  }
  Serial.println();

  byte error = 4;
  for (byte attempt = 1; attempt <= 3; attempt++) {
    Wire.beginTransmission(ESP32_I2C_ADDRESS);
    Wire.write(command);
    Wire.write(':');
    Wire.write(data);
    error = Wire.endTransmission();
    if (error == 0) {
      break;
    }

    // Recover AVR I2C bus state before retrying when we get NACK/bus errors.
    Wire.begin();
    Wire.setClock(50000);
    delay(20);
  }

  if (error == 0) {
    Serial.println(F("Sent OK"));
  } else {
    Serial.print(F("Sent Error: "));
    Serial.println(error);
  }
  delay(10);
}

bool waitForESP32Slave(unsigned long timeoutMs) {
  unsigned long start = millis();
  while (millis() - start < timeoutMs) {
    Wire.beginTransmission(ESP32_I2C_ADDRESS);
    byte err = Wire.endTransmission();
    if (err == 0) {
      Serial.println(F("ESP32 I2C slave detected"));
      return true;
    }
    delay(100);
  }
  return false;
}

void scanI2CBus() {
  Serial.println(F("I2C scan start..."));
  byte found = 0;

  for (byte addr = 8; addr < 120; addr++) {
    Wire.beginTransmission(addr);
    byte err = Wire.endTransmission();
    if (err == 0) {
      Serial.print(F("I2C device found at 0x"));
      if (addr < 16) {
        Serial.print('0');
      }
      Serial.println(addr, HEX);
      found++;
    }
  }

  if (found == 0) {
    Serial.println(F("I2C scan: no device found"));
  }
}

void beep(bool success) {
  if (success) {
    tone(BUZZER_PIN, 1000, 200); // 短促成功音
  } else {
    tone(BUZZER_PIN, 500, 500);  // 长鸣失败音
  }
}

void checkKeypad() {
  if (systemLocked) return; // 锁定期间不响应按键

  char key = keypad.getKey();
  if (key) {
    Serial.print(F("Key: "));
    Serial.println(key);
    
    if (inEnrollMode > 0) {
      handleEnrollMode(key);
      return;
    }
    
    switch(key) {
      case '#': checkPassword(); break;
      case '*': clearPassword(); break;
      case 'A': showSystemStatus(); break;
      case 'B': startEnrollFingerprint(); break;
      case 'C': startDeleteFingerprint(); break;
      case 'D': startChangePassword(); break;
      default: handleNumberInput(key); break;
    }
  }
}

void handleNumberInput(char key) {
  if (key >= '0' && key <= '9') {
    byte len = strlen(inputPassword);
    if (len < 6) {
      inputPassword[len] = key;
      inputPassword[len + 1] = '\0';

      // 生成显示字符串：前面星号，最后一位为当前数字
      char displayStr[7];
      memset(displayStr, 0, sizeof(displayStr));
      for (byte i = 0; i < len; i++) {
        displayStr[i] = '*';
      }
      displayStr[len] = key;
      displayStr[len + 1] = '\0';

      Serial.print(F("Display: "));
      Serial.println(displayStr);
      sendToESP32("PASSWORD", displayStr);
    }
  }
}

void clearPassword() {
  inputPassword[0] = '\0';
  sendToESP32("DISPLAY", "LOCK");
}

void checkPassword() {
  if (strlen(inputPassword) == 6 && strcmp(inputPassword, masterPassword) == 0) {
    Serial.println(F("Pass OK"));
    passwordErrorCount = 0;
    isUnlocked = true;
    unlockTimer = millis();
    sendToESP32("OPEN");
    beep(true);
  } else {
    Serial.println(F("Pass Fail"));
    passwordErrorCount++;
    if (passwordErrorCount >= MAX_PASSWORD_ERRORS) {
      systemLocked = true;
      lockUntil = millis() + LOCK_DURATION;
      sendToESP32("DISPLAY", "BLOCKED");
    } else {
      sendToESP32("DISPLAY", "WRONG_PASS");
      beep(false);
      delay(2000);
      sendToESP32("DISPLAY", "LOCK");
    }
  }
  inputPassword[0] = '\0';
}

// 指纹录入
void startEnrollFingerprint() {
  if (!fingerprintModuleReady) {
    Serial.println(F("Enroll blocked: fingerprint module unavailable"));
    sendToESP32("DISPLAY", "ENROLL_FAIL");
    beep(false);
    return;
  }

  Serial.println(F("Enroll Mode"));
  sendToESP32("DISPLAY", "ENROLL_ID");
  inEnrollMode = 1;
  enrollId = 0;
  enrollStep = 0;
  enrollTimer = millis();
  // 不立即占用指纹，等待用户输入ID
}

void processEnrollFingerprint() {
  isFingerprintActive = true; // 开始占用指纹

  int p;
  unsigned long now = millis();
  
  switch(enrollStep) {
    case 0: // 未开始，不应进入
      isFingerprintActive = false;
      return;
      
    case 1: // 第一次采集
      if (now - enrollTimer < 100) {
        isFingerprintActive = false;
        return;
      }
      p = finger.getImage();
      if (p == FINGERPRINT_OK) {
        p = finger.image2Tz(1);
        if (p == FINGERPRINT_OK) {
          Serial.println(F("Remove finger"));
          sendToESP32("DISPLAY", "ENROLL_ID");
          enrollStep = 2;
          enrollTimer = now;
          isFingerprintActive = false; // 释放指纹，等待移开
          return;
        } else {
          Serial.println(F("First fail"));
          sendToESP32("DISPLAY", "ENROLL_FAIL");
          cancelEnroll();
          return;
        }
      } else if (p == FINGERPRINT_NOFINGER) {
        // 等待手指，释放标志
        isFingerprintActive = false;
        return;
      } else {
        Serial.println(F("Image fail"));
        sendToESP32("DISPLAY", "ENROLL_FAIL");
        cancelEnroll();
        return;
      }
      
    case 2: // 等待移开手指
      if (now - enrollTimer < 2000) {
        p = finger.getImage();
        if (p == FINGERPRINT_NOFINGER) {
          Serial.println(F("Place again"));
          enrollStep = 3;
          enrollTimer = now;
          isFingerprintActive = false; // 释放，等待放置
          return;
        }
      } else {
        Serial.println(F("Place again"));
        enrollStep = 3;
        enrollTimer = now;
        isFingerprintActive = false;
        return;
      }
      isFingerprintActive = false;
      return;
      
    case 3: // 第二次采集
      p = finger.getImage();
      if (p == FINGERPRINT_OK) {
        p = finger.image2Tz(2);
        if (p == FINGERPRINT_OK) {
          p = finger.createModel();
          if (p == FINGERPRINT_OK) {
            p = finger.storeModel(enrollId);
            if (p == FINGERPRINT_OK) {
              sendToESP32("DISPLAY", "ENROLL_SUCCESS");
              Serial.println(F("Enroll OK"));
              beep(true);
            } else {
              sendToESP32("DISPLAY", "ENROLL_FAIL");
              Serial.println(F("Store fail"));
              beep(false);
            }
          } else {
            sendToESP32("DISPLAY", "ENROLL_FAIL");
            Serial.println(F("Create fail"));
            beep(false);
          }
        } else {
          sendToESP32("DISPLAY", "ENROLL_FAIL");
          Serial.println(F("Second fail"));
          beep(false);
        }
        cancelEnroll();
        return;
      } else if (p == FINGERPRINT_NOFINGER) {
        isFingerprintActive = false;
        return;
      } else {
        sendToESP32("DISPLAY", "ENROLL_FAIL");
        Serial.println(F("Image fail"));
        cancelEnroll();
        return;
      }
  }
}

void cancelEnroll() {
  inEnrollMode = 0;
  enrollId = 0;
  enrollStep = 0;
  isFingerprintActive = false;
  delay(2000);
  sendToESP32("DISPLAY", "LOCK");
}

void handleEnrollMode(char key) {
  if (inEnrollMode == 1) { // 录入指纹
    if (key >= '0' && key <= '9') {
      enrollId = enrollId * 10 + (key - '0');
      char idStr[4];
      itoa(enrollId, idStr, 10);
      sendToESP32("ENROLL_ID", idStr);
    } else if (key == '#') {
      if (enrollId >= 1 && enrollId <= 127) {
        Serial.print(F("Enroll ID: "));
        Serial.println(enrollId);
        enrollStep = 1;
        enrollTimer = millis();
        sendToESP32("DISPLAY", "ENROLLING");
      } else {
        Serial.println(F("Invalid ID"));
        sendToESP32("DISPLAY", "WRONG_PASS");
        delay(2000);
        sendToESP32("DISPLAY", "LOCK");
        inEnrollMode = 0;
        enrollId = 0;
      }
    } else if (key == '*') {
      cancelEnroll();
    }
  }
  else if (inEnrollMode == 2) { // 删除指纹
    if (key >= '0' && key <= '9') {
      enrollId = enrollId * 10 + (key - '0');
      char idStr[4];
      itoa(enrollId, idStr, 10);
      sendToESP32("ENROLL_ID", idStr);
    } else if (key == '#') {
      if (enrollId >= 1 && enrollId <= 127) {
        if (finger.deleteModel(enrollId) == FINGERPRINT_OK) {
          sendToESP32("DISPLAY", "ENROLL_SUCCESS");
          beep(true);
        } else {
          sendToESP32("DISPLAY", "ENROLL_FAIL");
          beep(false);
        }
        delay(2000);
        sendToESP32("DISPLAY", "LOCK");
      } else {
        Serial.println(F("Invalid ID"));
        sendToESP32("DISPLAY", "WRONG_PASS");
        delay(2000);
        sendToESP32("DISPLAY", "LOCK");
      }
      inEnrollMode = 0;
      enrollId = 0;
    } else if (key == '*') {
      inEnrollMode = 0;
      enrollId = 0;
      sendToESP32("DISPLAY", "LOCK");
    }
  }
  else if (inEnrollMode == 3) { // 修改密码
    if (key >= '0' && key <= '9') {
      byte len = strlen(inputPassword);
      if (len < 6) {
        inputPassword[len] = key;
        inputPassword[len + 1] = '\0';
        // 可发送星号显示，这里简化，不实时显示
      }
    } else if (key == '#') {
      if (strlen(inputPassword) == 6) {
        strcpy(masterPassword, inputPassword);
        Serial.println(F("Pass Changed"));
        sendToESP32("DISPLAY", "ENROLL_SUCCESS");
        beep(true);
        delay(2000);
        sendToESP32("DISPLAY", "LOCK");
      } else {
        Serial.println(F("Invalid Length"));
        sendToESP32("DISPLAY", "WRONG_PASS");
        beep(false);
        delay(2000);
        sendToESP32("DISPLAY", "LOCK");
      }
      inputPassword[0] = '\0';
      inEnrollMode = 0;
    } else if (key == '*') {
      inputPassword[0] = '\0';
      inEnrollMode = 0;
      sendToESP32("DISPLAY", "LOCK");
    }
  }
}

void startDeleteFingerprint() {
  Serial.println(F("Delete Mode"));
  sendToESP32("DISPLAY", "ENROLL_ID");
  inEnrollMode = 2;
  enrollId = 0;
}

void startChangePassword() {
  Serial.println(F("Change Pass"));
  inputPassword[0] = '\0';
  inEnrollMode = 3;
  sendToESP32("DISPLAY", "ENROLL_ID"); // 提示输入新密码（6位）
}

void checkRFID() {
  if (systemLocked) return;
  if (!rfidModuleReady) return;

  isRFIDActive = true;

  if (millis() - lastRFIDHealthCheck >= RFID_HEALTH_CHECK_INTERVAL) {
    lastRFIDHealthCheck = millis();
    if (!isRFIDReaderAlive()) {
      Serial.println(F("[RFID] health check failed"));
      rfidModuleReady = false;
      isRFIDActive = false;
      return;
    }
  }

  if (!mfrc522.PICC_IsNewCardPresent()) {
    isRFIDActive = false;
    return;
  }

  if (!mfrc522.PICC_ReadCardSerial()) {
    rfidReadFailStreak++;
    if (rfidReadFailStreak >= RFID_READ_FAIL_LIMIT) {
      Serial.println(F("[RFID] read serial fail, reinit"));
      rfidModuleReady = initRFIDReader();
      if (!rfidModuleReady) {
        Serial.println(F("[RFID] reinit failed"));
      }
    }
    isRFIDActive = false;
    return;
  }

  rfidReadFailStreak = 0;

  char uid[16] = "";
  for (byte i = 0; i < mfrc522.uid.size; i++) {
    char hex[4];
    sprintf(hex, "%02X", mfrc522.uid.uidByte[i]);
    strcat(uid, hex);
    if (i < mfrc522.uid.size - 1) strcat(uid, " ");
  }

  Serial.print(F("RFID UID: "));
  Serial.println(uid);
  sendToESP32("DISPLAY", uid);

  bool authorized = false;
  for (byte i = 0; i < numCards; i++) {
    if (strcmp(uid, authorizedCards[i]) == 0) {
      authorized = true;
      break;
    }
  }

  if (authorized) {
    Serial.println(F("RFID Authorized"));
    rfidErrorCount = 0;
    isUnlocked = true;
    unlockTimer = millis();
    sendToESP32("OPEN");
    beep(true);
  } else {
    Serial.println(F("RFID Unauthorized"));
    rfidErrorCount++;
    if (rfidErrorCount >= MAX_RFID_ERRORS) {
      systemLocked = true;
      lockUntil = millis() + LOCK_DURATION;
      sendToESP32("DISPLAY", "BLOCKED");
    } else {
      sendToESP32("DISPLAY", "WRONG_PASS");
      beep(false);
      delay(2000);
      sendToESP32("DISPLAY", "LOCK");
    }
  }

  mfrc522.PICC_HaltA();
  mfrc522.PCD_StopCrypto1();
  isRFIDActive = false;
}

void checkFingerprint() {
  if (systemLocked) return;
  if (!fingerprintModuleReady) return;

  isFingerprintActive = true;

  int p = finger.getImage();
  if (p == FINGERPRINT_NOFINGER) {
    isFingerprintActive = false;
    return;
  }
  if (p != FINGERPRINT_OK) {
    isFingerprintActive = false;
    return;
  }

  p = finger.image2Tz();
  if (p != FINGERPRINT_OK) {
    isFingerprintActive = false;
    return;
  }

  p = finger.fingerSearch();
  if (p == FINGERPRINT_OK) {
    fingerprintErrorStreak = 0;
    Serial.println(F("Finger OK"));
    fingerprintErrorCount = 0;
    isUnlocked = true;
    unlockTimer = millis();
    sendToESP32("OPEN");
    beep(true);
  } else if (p == FINGERPRINT_NOTFOUND) {
    fingerprintErrorStreak = 0;
    fingerprintErrorCount++;
    if (fingerprintErrorCount >= MAX_FINGERPRINT_ERRORS) {
      systemLocked = true;
      lockUntil = millis() + LOCK_DURATION;
      sendToESP32("DISPLAY", "BLOCKED");
    } else {
      sendToESP32("DISPLAY", "WRONG_PASS");
      beep(false);
      delay(2000);
      sendToESP32("DISPLAY", "LOCK");
    }
  } else {
    fingerprintErrorStreak++;
    if (fingerprintErrorStreak >= 3) {
      fingerprintCooldownUntil = millis() + FINGERPRINT_COOLDOWN_MS;
      fingerprintErrorStreak = 0;
    }
    Serial.println(F("Fingerprint search error"));
  }

  isFingerprintActive = false;
}

bool isRFIDReaderAlive() {
  byte version = mfrc522.PCD_ReadRegister(MFRC522::VersionReg);
  return version != 0x00 && version != 0xFF;
}

bool initRFIDReader() {
  for (byte i = 0; i < 3; i++) {
    mfrc522.PCD_Reset();
    delay(2);
    mfrc522.PCD_Init();
    mfrc522.PCD_AntennaOn();
    delay(3);
    if (isRFIDReaderAlive()) {
      rfidReadFailStreak = 0;
      return true;
    }
  }
  return false;
}

void showSystemStatus() {
  Serial.println(F("=== Status ==="));
  Serial.print(F("Pass: "));
  Serial.println(masterPassword);
  Serial.print(F("Mode: "));
  Serial.println(inEnrollMode);
  Serial.print(F("Locked: "));
  Serial.println(systemLocked ? "Yes" : "No");
}