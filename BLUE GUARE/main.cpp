/*
 * ============================================================
 *  ESP32-S3 蓝牙防丢报警器（支持微信小程序控制）
 * ============================================================
 *  芯片：ESP32-S3（revision v0.2，16MB flash）
 *  板型：esp32-s3-devkitc-1
 *
 *  接线：
 *    有源蜂鸣器   VCC -> 3V3
 *                GND -> GND
 *                I/O -> GPIO4
 *    BOOT 按键    板载自带（GPIO0），无需外接
 *
 *  功能：
 *    1. 手机（nRF Connect / 微信小程序）连接本设备
 *    2. 断开超过 3 秒宽限期 -> 蜂鸣器报警，串口每 2 秒刷状态
 *    3. 按 BOOT 键 / 串口输入 s -> 停止报警；重连自动恢复
 *    4. 手机向特征写入 'R' -> 板子响 3 秒（反向寻呼找板子）
 *    5. 报警连续 5 分钟仍未重连 -> 自动停止，静音直到下次连接
 *
 *  串口命令：s 停止报警 / r 解除静音 / i 查看状态
 * ============================================================
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <math.h>

/* ------------------ 引脚 ------------------ */
const int BUZZER_PIN = 4;    // 有源蜂鸣器信号脚（S3 上无 GPIO25）
const int BUTTON_PIN = 0;    // S3 板载 BOOT 键

/* ------------------ 参数 ------------------ */
const char* DEVICE_NAME = "iPhone-Guard";

#define SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHAR_UUID    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

const unsigned long DISCONNECT_GRACE_MS = 3000;  // 断开宽限期，防抖动误报
const unsigned long BEEP_ON_MS   = 250;          // 报警"嘀"时长
const unsigned long BEEP_OFF_MS  = 250;          // 报警间隔
const unsigned long ALARM_PRINT_MS = 2000;       // 报警期间日志刷新间隔
const unsigned long RING_MS        = 3000;       // 寻呼响铃总时长
const unsigned long RING_TOGGLE_MS = 150;        // 寻呼响铃翻转间隔
const unsigned long ALARM_TIMEOUT_MS = 5UL * 60UL * 1000UL;  // 报警最长持续 5 分钟

/* ------------------ 状态 ------------------ */
BLEServer* pServer = nullptr;
BLECharacteristic* pChar = nullptr;

volatile bool deviceConnected = false;   // 当前是否连着手机
bool everConnected = false;              // 是否曾经连上过（没连过不报警）
bool alarmActive = false;                // 正在报警
bool alarmMuted  = false;                // 用户主动静音，直到下次重新连接

unsigned long disconnectAt = 0;
unsigned long alarmStartAt = 0;          // 本次报警开始时刻，用于超时判定
bool alarmTimedOut = false;              // 本次失联是否已因超时静音
unsigned long lastBeep = 0;
bool beepState = false;

unsigned long lastAlarmPrint = 0;        // 报警日志刷新计时

volatile unsigned long ringUntil = 0;    // 寻呼响铃截止时刻（0 = 无寻呼）
bool ringBeepState = false;
unsigned long ringLastToggle = 0;

int lastBtnLevel = HIGH;
unsigned long btnDownAt = 0;

/* ============================================================
 *  BLE 连接回调
 * ============================================================ */
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    deviceConnected = true;
    everConnected = true;
    alarmActive = false;
    alarmMuted = false;
    alarmTimedOut = false;
    ringUntil = 0;
    digitalWrite(BUZZER_PIN, LOW);
    beepState = false;

    Serial.println();
    Serial.println("[BLE] 手机已连接，进入监控状态");
  }

  void onDisconnect(BLEServer* server) override {
    deviceConnected = false;
    disconnectAt = millis();
    if (!alarmMuted) alarmTimedOut = false;   // 已静音的历史不重复计时

    Serial.println("[BLE] 连接断开，进入 3 秒宽限期...");
    server->getAdvertising()->start();   // 重新广播，方便连回来
  }
};

/* ============================================================
 *  特征写入回调：手机发 'R' -> 板子响 3 秒（反向寻呼）
 * ============================================================ */
class CharCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    std::string v = c->getValue();          // 2.0.x 返回 std::string，不是 String
    if (v.length() > 0 && v[0] == 'R') {    // std::string 直接下标取字符
      if (!alarmActive) {
        Serial.println("[手机] 收到寻呼指令 'R'，蜂鸣器响 3 秒");
        ringUntil = millis() + RING_MS;
        ringLastToggle = millis();
        ringBeepState = false;
      } else {
        Serial.println("[手机] 收到寻呼指令，但当前正在报警，忽略");
      }
    }
  }
};

CharCallbacks* charCb = new CharCallbacks();

/* ============================================================
 *  停止报警
 * ============================================================ */
void stopAlarm(const char* reason) {
  alarmActive = false;
  alarmMuted = true;
  alarmTimedOut = false;
  digitalWrite(BUZZER_PIN, LOW);
  beepState = false;
  Serial.printf("[操作] 报警已停止（%s），静音直到重新连接\n", reason);
}

/* ============================================================
 *  报警超时：连续 5 分钟未重连则自动静音（失联状态仍保留）
 * ============================================================ */
void checkAlarmTimeout() {
  if (!alarmActive) return;
  if (millis() - alarmStartAt < ALARM_TIMEOUT_MS) return;

  alarmActive = false;
  alarmMuted = true;          // 和手动停止保持一致：直到重新连接才恢复
  alarmTimedOut = true;
  digitalWrite(BUZZER_PIN, LOW);
  beepState = false;

  Serial.println();
  Serial.println("[报警] 已持续 5 分钟仍未重连，自动停止");
  Serial.println("       设备仍在失联状态，重新连接后恢复监控能力");
}

/* ============================================================
 *  报警音（断续"嘀—嘀—"）
 * ============================================================ */
void updateBuzzer() {
  if (!alarmActive) {
    if (beepState) {
      digitalWrite(BUZZER_PIN, LOW);
      beepState = false;
    }
    return;
  }

  unsigned long interval = beepState ? BEEP_ON_MS : BEEP_OFF_MS;
  if (millis() - lastBeep >= interval) {
    lastBeep = millis();
    beepState = !beepState;
    digitalWrite(BUZZER_PIN, beepState ? HIGH : LOW);
  }
}

/* ============================================================
 *  寻呼响铃（比报警更急促）
 * ============================================================ */
void updateRing() {
  if (millis() - ringLastToggle >= RING_TOGGLE_MS) {
    ringLastToggle = millis();
    ringBeepState = !ringBeepState;
    digitalWrite(BUZZER_PIN, ringBeepState ? HIGH : LOW);
  }
}

/* ============================================================
 *  按键：短按停止报警
 * ============================================================ */
void handleButton() {
  int level = digitalRead(BUTTON_PIN);

  if (level == LOW && lastBtnLevel == HIGH) {      // 按下
    btnDownAt = millis();
  }
  if (level == HIGH && lastBtnLevel == LOW) {      // 松开
    unsigned long dur = millis() - btnDownAt;
    if (dur > 30 && dur < 1500) {                  // 短按
      if (alarmActive) {
        stopAlarm("按键");
      } else {
        Serial.println("[按键] 当前没有报警");
      }
    }
  }
  lastBtnLevel = level;
}

/* ============================================================
 *  串口命令：s 停止报警 / r 解除静音 / i 查看状态
 * ============================================================ */
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;

    if (c == 's' || c == 'S') {
      if (alarmActive) stopAlarm("串口");
      else Serial.println("[串口] 当前没有报警");
    } else if (c == 'r' || c == 'R') {
      alarmMuted = false;
      Serial.println("[串口] 已解除静音");
    } else if (c == 'i' || c == 'I') {
      Serial.printf("[状态] 连接：%s｜报警：%s｜静音：%s｜超时静音：%s\n",
                    deviceConnected ? "已连接" : "未连接",
                    alarmActive ? "是" : "否",
                    alarmMuted ? "是" : "否",
                    alarmTimedOut ? "是" : "否");
    }
  }
}

/* ============================================================
 *  初始化
 * ============================================================ */
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println();
  Serial.println("==================================================");
  Serial.println(" ESP32-S3 蓝牙防丢报警器（小程序版）");
  Serial.println("==================================================");
  Serial.printf("芯片：%s｜核心数：%d｜主频：%u MHz\n",
                ESP.getChipModel(), ESP.getChipCores(), ESP.getCpuFreqMHz());
  Serial.printf("Flash：%u MB｜可用内存：%u 字节\n",
                (unsigned)(ESP.getFlashChipSize() / (1024UL * 1024UL)),
                ESP.getFreeHeap());

  // 开机自检：响一声
  digitalWrite(BUZZER_PIN, HIGH);
  delay(150);
  digitalWrite(BUZZER_PIN, LOW);

  // ---- 初始化 BLE ----
  BLEDevice::init(DEVICE_NAME);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  BLEService* pService = pServer->createService(SERVICE_UUID);
  pChar = pService->createCharacteristic(
              CHAR_UUID,
              BLECharacteristic::PROPERTY_READ |
              BLECharacteristic::PROPERTY_NOTIFY |
              BLECharacteristic::PROPERTY_WRITE);      // 新增写权限
  pChar->setCallbacks(charCb);                          // 挂写入回调
  pChar->addDescriptor(new BLE2902());
  pChar->setValue("ESP32 Guard Ready");
  pService->start();

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("BLE 已启动，设备名：iPhone-Guard");
  Serial.println("支持：断开报警 / 按键消警 / 手机写'R'反向寻呼");
  Serial.println("--------------------------------");
}

/* ============================================================
 *  主循环
 * ============================================================ */
void loop() {
  handleButton();
  handleSerial();

  // 1) 断开判定：连过、现在断了、没被静音、超过宽限期 -> 触发报警
  if (!deviceConnected && everConnected && !alarmActive && !alarmMuted) {
    if (millis() - disconnectAt > DISCONNECT_GRACE_MS) {
      alarmActive = true;
      alarmStartAt = millis();
      lastAlarmPrint = millis();
      Serial.println();
      Serial.println("!!!! [报警] 手机已离开范围，蓝牙连接丢失 !!!!");
      Serial.println("     按 BOOT 键 或 串口输入 s 停止报警（5 分钟后自动停止）");
    }
  }

  // 2) 报警期间每 2 秒重复刷状态，日志和蜂鸣器同步
  if (alarmActive && millis() - lastAlarmPrint >= ALARM_PRINT_MS) {
    lastAlarmPrint = millis();
    unsigned long elapsed = (millis() - alarmStartAt) / 1000;
    Serial.printf("!!!! [报警中] 手机仍不在范围内（已持续 %lu 秒 / 上限 300 秒）!!!!\n", elapsed);
  }

  // 2.5) 报警超过 5 分钟则自动停止
  checkAlarmTimeout();

  // 3) 声音优先级：报警 > 寻呼 > 静音
  if (alarmActive) {
    updateBuzzer();
  } else if (ringUntil > 0 && millis() < ringUntil) {
    updateRing();
  } else {
    if (ringUntil > 0) {           // 寻呼刚结束
      ringUntil = 0;
      ringBeepState = false;
      digitalWrite(BUZZER_PIN, LOW);
      Serial.println("[寻呼] 3 秒响铃结束");
    }
    updateBuzzer();                // 非报警状态下顺带清报警音残留
  }

  delay(5);
}