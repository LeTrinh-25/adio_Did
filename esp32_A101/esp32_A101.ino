/*
 * Chung cu thong minh - Lab 1: ESP32 + DHT22 (nhiet do, do am) + quat + den (LED/relay)
 * + Phong bep: den bep + cam bien ga MQ-2 + chuong canh bao
 * Giao tiep MQTT. Canh bao nhiet do cao va ro ri ga. Dung cho Wokwi va ESP32 that.
 */
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <DHT.h>

// ================== CAU HINH ==================
// WiFi: tren Wokwi dung "Wokwi-GUEST" mat khau rong. ESP32 that thi doi lai.
const char* WIFI_SSID = "LT";
const char* WIFI_PASS = "abcdabcd";

// --- CACH A: broker cong cong de test nhanh (khong can tai khoan) ---
const char* MQTT_HOST = "broker.emqx.io";
const int   MQTT_PORT = 1883;               // 8883 = TLS, 1883 = khong ma hoa
const bool  USE_TLS   = false;              // dat true neu dung port 8883
const char* MQTT_USER = "";                 // de rong neu broker khong can dang nhap
const char* MQTT_PASS = "";
// --- CACH B: HiveMQ Cloud / Mosquitto cua ban (ban nop) ---
// MQTT_HOST = "<Cluster URL>", MQTT_PORT = 8883, USE_TLS = true,
// MQTT_USER / MQTT_PASS = credential da tao

// Tien to rieng de khong lan voi nguoi khac tren broker cong cong
#define TOPIC_PREFIX "trinh_ltdd2/"

// Chan ket noi
#define DHT_PIN  4
#define DHT_TYPE DHT11
#define FAN_PIN  26
#define FAN_ACTIVE_LOW false                // relay kich muc thap thi doi thanh true
#define LIGHT_PIN 27
#define LIGHT_ACTIVE_LOW false              // relay den kich muc thap thi doi thanh true

// Phong bep
#define KITCHEN_LIGHT_PIN 14
#define KITCHEN_LIGHT_ACTIVE_LOW false
#define GAS_PIN    34                       // chan AOUT cua MQ-2 (ADC1, dung duoc khi bat WiFi)
#define BUZZER_PIN 25
#define BUZZER_PASSIVE true                 // true: coi thu dong / Wokwi; false: coi chu dong

// Canh bao nhiet do (2 muc de tranh bat tat lien tuc)
const float TEMP_ALERT = 35.0;              // >= muc nay: canh bao HOT
const float TEMP_OK    = 33.0;              // <= muc nay: het canh bao
// Che do tu bat quat khi nong: MAC DINH TAT (nguoi dung bat/tat tu app qua topic config/auto_fan)

// Canh bao ga (gia tri ADC 0-4095). CAN CHINH LAI theo so doc duoc tren Serial
const int GAS_ALERT = 2000;                 // >= muc nay: canh bao ro ri ga
const int GAS_OK    = 1700;                 // <= muc nay: het canh bao
const unsigned long GAS_WARMUP_MS = 30000;  // MQ-2 can lam nong; test tren Wokwi co the dat 0
const unsigned long GAS_INTERVAL  = 500;    // doc ga moi 0.5 giay
const unsigned long BEEP_INTERVAL = 300;    // nhip keu cua chuong

// Topic MQTT
const char* TOPIC_TEMP      = TOPIC_PREFIX "apartment/A101/temperature";
const char* TOPIC_HUM       = TOPIC_PREFIX "apartment/A101/humidity";
const char* TOPIC_FAN_SET   = TOPIC_PREFIX "apartment/A101/fan/set";
const char* TOPIC_FAN_STATE = TOPIC_PREFIX "apartment/A101/fan/state";
const char* TOPIC_LIGHT_SET   = TOPIC_PREFIX "apartment/A101/light/set";    // app -> ESP32: ON/OFF
const char* TOPIC_LIGHT_STATE = TOPIC_PREFIX "apartment/A101/light/state";  // ESP32 -> app
const char* TOPIC_ALERT     = TOPIC_PREFIX "apartment/A101/alert";
const char* TOPIC_AUTO_SET  = TOPIC_PREFIX "apartment/A101/config/auto_fan/set";    // app -> ESP32: ON/OFF
const char* TOPIC_AUTO_STATE= TOPIC_PREFIX "apartment/A101/config/auto_fan/state";  // ESP32 -> app
const char* TOPIC_STATUS    = TOPIC_PREFIX "apartment/A101/status";
// Phong bep
const char* TOPIC_KLIGHT_SET   = TOPIC_PREFIX "apartment/A101/kitchen/light/set";    // app -> ESP32: ON/OFF
const char* TOPIC_KLIGHT_STATE = TOPIC_PREFIX "apartment/A101/kitchen/light/state";
const char* TOPIC_GAS          = TOPIC_PREFIX "apartment/A101/kitchen/gas";          // gia tri 0-4095
const char* TOPIC_GAS_ALERT    = TOPIC_PREFIX "apartment/A101/kitchen/gas/alert";    // GAS / NORMAL
const char* TOPIC_MUTE_SET     = TOPIC_PREFIX "apartment/A101/kitchen/buzzer/mute/set";    // ON = tat tieng
const char* TOPIC_MUTE_STATE   = TOPIC_PREFIX "apartment/A101/kitchen/buzzer/mute/state";

const unsigned long PUBLISH_INTERVAL   = 3000;   // gui du lieu moi 3 giay
const unsigned long RECONNECT_INTERVAL = 5000;   // thu ket noi lai MQTT moi 5 giay
const unsigned long WIFI_RETRY         = 10000;  // thu ket noi lai WiFi moi 10 giay

// ================== BIEN TOAN CUC ==================
DHT dht(DHT_PIN, DHT_TYPE);
WiFiClient       plainClient;
WiFiClientSecure secureClient;
PubSubClient     client;

unsigned long lastPublish   = 0;
unsigned long lastReconnect = 0;
unsigned long lastGasRead   = 0;
unsigned long lastBeep      = 0;
bool fanOn   = false;
bool lightOn = false;
bool alertOn = false;
bool autoFan = false;   // false: chi canh bao, KHONG tu bat quat
bool kitchenLightOn = false;
bool gasAlert   = false;
bool buzzerMute = false;
bool buzzerOn   = false;
int  gasValue   = 0;

// ================== DIEU KHIEN QUAT ==================
void setFan(bool on) {
  fanOn = on;
  digitalWrite(FAN_PIN, (on != FAN_ACTIVE_LOW) ? HIGH : LOW);
  client.publish(TOPIC_FAN_STATE, on ? "ON" : "OFF", true);  // retain
  Serial.printf("[FAN] %s\n", on ? "ON" : "OFF");
}

// ================== DIEU KHIEN DEN ==================
void setLight(bool on) {
  lightOn = on;
  digitalWrite(LIGHT_PIN, (on != LIGHT_ACTIVE_LOW) ? HIGH : LOW);
  client.publish(TOPIC_LIGHT_STATE, on ? "ON" : "OFF", true);  // retain
  Serial.printf("[LIGHT] %s\n", on ? "ON" : "OFF");
}

// ================== DIEU KHIEN DEN BEP ==================
void setKitchenLight(bool on) {
  kitchenLightOn = on;
  digitalWrite(KITCHEN_LIGHT_PIN, (on != KITCHEN_LIGHT_ACTIVE_LOW) ? HIGH : LOW);
  client.publish(TOPIC_KLIGHT_STATE, on ? "ON" : "OFF", true);
  Serial.printf("[KITCHEN LIGHT] %s\n", on ? "ON" : "OFF");
}

// ================== CHUONG CANH BAO ==================
void setBuzzer(bool on) {
  if (on == buzzerOn) return;
  buzzerOn = on;
  if (BUZZER_PASSIVE) {
    if (on) tone(BUZZER_PIN, 2000);
    else    noTone(BUZZER_PIN);
  } else {
    digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
  }
}

void setMute(bool mute) {
  buzzerMute = mute;
  if (mute) setBuzzer(false);
  client.publish(TOPIC_MUTE_STATE, mute ? "ON" : "OFF", true);
}

// ================== CAM BIEN GA (chay ca khi mat mang) ==================
void handleGas() {
  unsigned long now = millis();

  if (now >= GAS_WARMUP_MS && now - lastGasRead >= GAS_INTERVAL) {
    lastGasRead = now;
    long sum = 0;
    for (int i = 0; i < 10; i++) sum += analogRead(GAS_PIN);   // lay trung binh de giam nhieu
    gasValue = sum / 10;

    if (!gasAlert && gasValue >= GAS_ALERT) {
      gasAlert = true;
      client.publish(TOPIC_GAS_ALERT, "GAS", true);
      Serial.printf("[ALERT] RO RI GA! gia tri = %d\n", gasValue);
    } else if (gasAlert && gasValue <= GAS_OK) {
      gasAlert = false;
      setMute(false);   // lan ro ri sau chuong se keu lai
      client.publish(TOPIC_GAS_ALERT, "NORMAL", true);
      Serial.printf("[ALERT] Ga binh thuong (%d)\n", gasValue);
    }
  }

  // Chuong keu ngat quang, khong dung delay
  if (gasAlert && !buzzerMute) {
    if (now - lastBeep >= BEEP_INTERVAL) {
      lastBeep = now;
      setBuzzer(!buzzerOn);
    }
  } else {
    setBuzzer(false);
  }
}

// ================== CANH BAO NHIET DO ==================
void checkAlert(float t) {
  if (!alertOn && t >= TEMP_ALERT) {
    alertOn = true;
    client.publish(TOPIC_ALERT, "HOT", true);   // retain
    Serial.printf("[ALERT] HOT! %.1f C\n", t);
    if (autoFan && !gasAlert) setFan(true);     // dang ro ri ga thi khong dong/ngat relay
  } else if (alertOn && t <= TEMP_OK) {
    alertOn = false;
    client.publish(TOPIC_ALERT, "NORMAL", true);
    Serial.printf("[ALERT] NORMAL (%.1f C)\n", t);
    if (autoFan && !gasAlert) setFan(false);
  }
}

// ================== NHAN LENH TU BROKER ==================
void onMessage(char* topic, byte* payload, unsigned int length) {
  String msg;
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  msg.trim();
  msg.toUpperCase();
  Serial.printf("[MQTT] Nhan %s = %s\n", topic, msg.c_str());

  if (msg != "ON" && msg != "OFF") return;   // gia tri khac: bo qua
  bool on = (msg == "ON");
  String t = String(topic);

  if (t == TOPIC_MUTE_SET) {
    setMute(on && gasAlert);
  } else if (t == TOPIC_AUTO_SET) {
    autoFan = on;
    client.publish(TOPIC_AUTO_STATE, autoFan ? "ON" : "OFF", true);
    Serial.printf("[AUTO] Tu bat quat khi nong: %s\n", autoFan ? "ON" : "OFF");
  } else if (gasAlert) {
    // An toan: dong/ngat dien co the sinh tia lua khi dang ro ri ga
    Serial.println("[SAFETY] Dang ro ri ga, bo qua lenh dieu khien");
    client.publish(TOPIC_FAN_STATE, fanOn ? "ON" : "OFF", true);
    client.publish(TOPIC_LIGHT_STATE, lightOn ? "ON" : "OFF", true);
    client.publish(TOPIC_KLIGHT_STATE, kitchenLightOn ? "ON" : "OFF", true);
  } else if (t == TOPIC_FAN_SET) {
    setFan(on);
  } else if (t == TOPIC_LIGHT_SET) {
    setLight(on);
  } else if (t == TOPIC_KLIGHT_SET) {
    setKitchenLight(on);
  }
}

// ================== KET NOI WIFI ==================
void connectWiFi() {
  Serial.printf("[WiFi] Dang ket noi %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, 6);   // kenh 6 giup Wokwi-GUEST ket noi nhanh (ESP32 that co the bo ", 6")
  unsigned long start = millis();
  unsigned long lastDot = 0;
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    handleGas();                          // van canh bao ga trong luc cho WiFi
    if (millis() - lastDot >= 300) {
      lastDot = millis();
      Serial.print(".");
    }
    delay(20);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] OK, IP: %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("\n[WiFi] That bai, se thu lai");
  }
}

// ================== KET NOI BROKER (co LWT) ==================
bool connectMQTT() {
  String clientId = "esp32-A101-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  const char* user = (MQTT_USER[0] != '\0') ? MQTT_USER : NULL;
  const char* pass = (MQTT_USER[0] != '\0') ? MQTT_PASS : NULL;
  Serial.print("[MQTT] Dang ket noi... ");
  // LWT: neu ESP32 mat ket noi dot ngot, Broker tu gui "offline"
  if (client.connect(clientId.c_str(), user, pass,
                     TOPIC_STATUS, 1, true, "offline")) {
    Serial.println("OK");
    client.publish(TOPIC_STATUS, "online", true);
    // Gui trang thai truoc khi dang ky nhan lenh
    client.publish(TOPIC_FAN_STATE, fanOn ? "ON" : "OFF", true);
    client.publish(TOPIC_LIGHT_STATE, lightOn ? "ON" : "OFF", true);
    client.publish(TOPIC_KLIGHT_STATE, kitchenLightOn ? "ON" : "OFF", true);
    client.publish(TOPIC_ALERT, alertOn ? "HOT" : "NORMAL", true);
    client.publish(TOPIC_GAS_ALERT, gasAlert ? "GAS" : "NORMAL", true);
    client.publish(TOPIC_MUTE_STATE, buzzerMute ? "ON" : "OFF", true);
    client.publish(TOPIC_AUTO_STATE, autoFan ? "ON" : "OFF", true);
    client.subscribe(TOPIC_FAN_SET, 1);
    client.subscribe(TOPIC_LIGHT_SET, 1);
    client.subscribe(TOPIC_KLIGHT_SET, 1);
    client.subscribe(TOPIC_MUTE_SET, 1);
    client.subscribe(TOPIC_AUTO_SET, 1);
    return true;
  }
  Serial.printf("That bai, rc=%d\n", client.state());
  return false;
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, FAN_ACTIVE_LOW ? HIGH : LOW);  // mac dinh tat
  pinMode(LIGHT_PIN, OUTPUT);
  digitalWrite(LIGHT_PIN, LIGHT_ACTIVE_LOW ? HIGH : LOW);  // den mac dinh tat
  pinMode(KITCHEN_LIGHT_PIN, OUTPUT);
  digitalWrite(KITCHEN_LIGHT_PIN, KITCHEN_LIGHT_ACTIVE_LOW ? HIGH : LOW);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(GAS_PIN, INPUT);
  dht.begin();

  if (USE_TLS) {
    secureClient.setInsecure();   // bo qua kiem tra chung chi (du cho do an)
    client.setClient(secureClient);
  } else {
    client.setClient(plainClient);
  }
  client.setServer(MQTT_HOST, MQTT_PORT);
  client.setCallback(onMessage);
  client.setSocketTimeout(3);     // han che bi treo lau khi broker khong phan hoi

  connectWiFi();
}

// ================== LOOP ==================
void loop() {
  handleGas();                    // uu tien an toan, chay truoc moi viec khac
  unsigned long now = millis();

  // Tu ket noi lai (khong dung delay de khong chan chuong trinh)
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastReconnect > WIFI_RETRY) {
      lastReconnect = now;
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASS);
    }
    return;
  }
  if (!client.connected()) {
    if (now - lastReconnect > RECONNECT_INTERVAL) {
      lastReconnect = now;
      connectMQTT();
    }
    return;
  }
  client.loop();

  // Doc cam bien va gui dinh ky
  if (now - lastPublish >= PUBLISH_INTERVAL) {
    lastPublish = now;

    if (now >= GAS_WARMUP_MS) {
      client.publish(TOPIC_GAS, String(gasValue).c_str());
      Serial.printf("[GAS] %d\n", gasValue);
    }

    float t = dht.readTemperature();
    float h = dht.readHumidity();

    if (isnan(t) || isnan(h)) {
      Serial.println("[DHT22] Loi doc cam bien!");
      return;   // bo qua, khong gui du lieu sai
    }

    char tBuf[10], hBuf[10];
    dtostrf(t, 4, 1, tBuf);
    dtostrf(h, 4, 1, hBuf);
    client.publish(TOPIC_TEMP, tBuf);
    client.publish(TOPIC_HUM, hBuf);
    Serial.printf("[SENSOR] Nhiet do: %s C | Do am: %s %%\n", tBuf, hBuf);

    checkAlert(t);   // kiem tra canh bao sau khi gui du lieu
  }
}
