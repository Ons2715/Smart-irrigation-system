#include <Arduino.h>
#include <DHTesp.h>
#include <LiquidCrystal_I2C.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <Wire.h>

namespace {

// ── LCD ────────────────────────────────────────────────────────────────────────
constexpr uint8_t LCD_ADDRESS = 0x27;
constexpr uint8_t LCD_COLUMNS = 16;
constexpr uint8_t LCD_ROWS    = 2;
constexpr uint8_t LCD_SDA_PIN = 21;
constexpr uint8_t LCD_SCL_PIN = 22;

// ── Pins ───────────────────────────────────────────────────────────────────────
constexpr uint8_t DHT_PIN        = 15;
constexpr uint8_t SOIL_PIN       = 34;
// RAIN button : GND -> btn -> pin 14, LOW quand appuye
constexpr uint8_t RAIN_PIN       = 14;
// PIR         : VCC / GND / OUT     →  HIGH si mouvement
constexpr uint8_t PIR_PIN        = 13;
constexpr uint8_t RELAY_PIN      = 26;
constexpr uint8_t PUMP_LED_PIN   = 27;
constexpr uint8_t STATUS_LED_PIN = 25;

// ── Timings ────────────────────────────────────────────────────────────────────
constexpr unsigned long DHT_WARMUP_MS          = 2000;
constexpr unsigned long LED_SELF_TEST_MS       = 1000;
constexpr unsigned long SENSOR_INTERVAL_MS     = 500;
constexpr unsigned long LCD_REFRESH_INTERVAL_MS = 500;
constexpr unsigned long LCD_PAGE_INTERVAL_MS   = 2000;
constexpr unsigned long RAIN_MESSAGE_HOLD_MS   = 2000;
constexpr unsigned long MQTT_PUBLISH_INTERVAL_MS = 5000;
constexpr unsigned long WIFI_RETRY_INTERVAL_MS = 5000;
constexpr unsigned long MQTT_RETRY_INTERVAL_MS = 5000;

// ── Seuils humidité sol ────────────────────────────────────────────────────────
constexpr int SOIL_ADC_DRY             = 4095;
constexpr int SOIL_ADC_WET             = 0;
constexpr int SOIL_DRY_THRESHOLD_PCT   = 35;
constexpr int SOIL_WET_THRESHOLD_PCT   = 60;

// ── WiFi / MQTT ────────────────────────────────────────────────────────────────
const char *WIFI_SSID     = "Wokwi-GUEST";
const char *WIFI_PASSWORD = "";
const char *MQTT_HOST     = "broker.hivemq.com";
constexpr uint16_t MQTT_PORT = 1883;
const char *MQTT_CLIENT_ID = "esp32-smart-irrigation-001";

const char *MQTT_TOPIC_TEMPERATURE = "smart-irrigation/temperature";
const char *MQTT_TOPIC_HUMIDITY    = "smart-irrigation/humidity";
const char *MQTT_TOPIC_SOIL        = "smart-irrigation/soil-moisture";
const char *MQTT_TOPIC_PUMP        = "smart-irrigation/pump-state";
const char *MQTT_TOPIC_RAIN        = "smart-irrigation/rain";
const char *MQTT_TOPIC_PIR         = "smart-irrigation/pir";
const char *MQTT_TOPIC_CONTROL     = "smart-irrigation/pump-control";

// ── Textes LCD ─────────────────────────────────────────────────────────────────
const char *LCD_BOOT_LINE_1  = "Smart Irrigation";
const char *LCD_BOOT_LINE_2  = "Boot...";
const char *LCD_PUMP_ON_LINE  = "Pompe: ON";
const char *LCD_PUMP_OFF_LINE = "Pompe: OFF";

// ── Types ──────────────────────────────────────────────────────────────────────
enum class PumpMode { Auto, ForcedOn, ForcedOff };

struct SensorData {
  float temperatureC    = NAN;
  float humidityPct     = NAN;
  int   soilMoisturePct = 0;
  bool  rainDetected    = false;   // LOW sur RAIN_PIN quand bouton appuye
  bool  motionDetected  = false;   // HIGH sur PIR_PIN
  bool  soilDry         = false;
  bool  soilWet         = false;
};

struct SystemState {
  SensorData  sensors;
  bool        pumpOn     = false;
  PumpMode    mode       = PumpMode::ForcedOff;
  const char *statusText = "Initialisation";
};

// ── Objets globaux ─────────────────────────────────────────────────────────────
LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);
DHTesp            dht;
WiFiClient        wifiClient;
PubSubClient      mqttClient(wifiClient);
SystemState       state;

unsigned long lastSensorReadMs    = 0;
unsigned long lastLcdRefreshMs    = 0;
unsigned long lcdCycleStartMs     = 0;
unsigned long lastRainDetectionMs = 0;
unsigned long lastMqttPublishMs   = 0;
unsigned long lastWifiRetryMs     = 0;
unsigned long lastMqttRetryMs     = 0;
bool          lcdDirty            = true;

// ── Utilitaires ───────────────────────────────────────────────────────────────
int soilToPercent(int adcValue) {
  return constrain(map(adcValue, SOIL_ADC_DRY, SOIL_ADC_WET, 0, 100), 0, 100);
}

const char *modeToString(PumpMode mode) {
  if (mode == PumpMode::ForcedOn)  return "FORCED ON";
  if (mode == PumpMode::ForcedOff) return "FORCED OFF";
  return "AUTO";
}

void printFixed(const char *text) {
  uint8_t count = 0;
  while (*text != '\0' && count < LCD_COLUMNS) { lcd.print(*text++); count++; }
  while (count < LCD_COLUMNS)                  { lcd.print(' ');      count++; }
}

void showBootScreen() {
  lcd.clear();
  lcd.setCursor(0, 0); printFixed(LCD_BOOT_LINE_1);
  lcd.setCursor(0, 1); printFixed(LCD_BOOT_LINE_2);
}

// ── Lecture capteurs ──────────────────────────────────────────────────────────
void readSensors() {
  SensorData next;

  const TempAndHumidity dhtValues = dht.getTempAndHumidity();
  next.temperatureC = isnan(dhtValues.temperature) ? state.sensors.temperatureC : dhtValues.temperature;
  next.humidityPct  = isnan(dhtValues.humidity)    ? state.sensors.humidityPct  : dhtValues.humidity;

  next.soilMoisturePct = soilToPercent(analogRead(SOIL_PIN));

  // RAIN : INPUT_PULLUP -> HIGH au repos, LOW quand bouton appuye
  next.rainDetected   = (digitalRead(RAIN_PIN) == LOW);

  // PIR : VCC / GND / OUT  →  HIGH si mouvement ✓
  next.motionDetected = (digitalRead(PIR_PIN) == HIGH);

  next.soilDry = next.soilMoisturePct <= SOIL_DRY_THRESHOLD_PCT;
  next.soilWet = next.soilMoisturePct >= SOIL_WET_THRESHOLD_PCT;

  state.sensors = next;
  if (next.rainDetected) {
    lastRainDetectionMs = millis();
  }

  // LED verte = indicateur pluie
  digitalWrite(STATUS_LED_PIN, next.rainDetected ? HIGH : LOW);

  Serial.print("[SENSORS] Temp=");   Serial.print(next.temperatureC);
  Serial.print("C Hum=");            Serial.print(next.humidityPct);
  Serial.print("% Soil=");           Serial.print(next.soilMoisturePct);
  Serial.print("% Rain=");           Serial.print(next.rainDetected   ? "YES" : "NO");
  Serial.print(" PIR=");             Serial.println(next.motionDetected ? "YES" : "NO");
}

// ── Logique de contrôle pompe ─────────────────────────────────────────────────
bool updateRainState() {
  const bool rainDetected = (digitalRead(RAIN_PIN) == LOW);
  const bool changed = (rainDetected != state.sensors.rainDetected);

  state.sensors.rainDetected = rainDetected;
  if (rainDetected) {
    lastRainDetectionMs = millis();
  }
  digitalWrite(STATUS_LED_PIN, rainDetected ? HIGH : LOW);

  if (changed) {
    lcdDirty = true;
    if (rainDetected) {
      lcd.clear();
      lcd.setCursor(0, 0);
      printFixed("Detection du");
      lcd.setCursor(0, 1);
      printFixed("pluie");
      lastLcdRefreshMs = millis();
    }
  }

  return changed;
}

void controlPump() {
  bool shouldPumpRun = false;
  const SensorData &s = state.sensors;

  if (s.motionDetected) {
    shouldPumpRun      = false;
    state.statusText   = "Pause presence";
  } else if (s.rainDetected) {
    shouldPumpRun      = false;
    state.statusText   = "Pluie detectee";
  } else if (state.mode == PumpMode::ForcedOn) {
    shouldPumpRun      = true;
    state.statusText   = "MQTT FORCE ON";
  } else if (state.mode == PumpMode::ForcedOff) {
    shouldPumpRun      = false;
    state.statusText   = "MQTT FORCE OFF";
  } else if (s.soilWet) {
    shouldPumpRun      = false;
    state.statusText   = "Sol humide";
  } else if (s.soilDry) {
    shouldPumpRun      = true;
    state.statusText   = "Arrosage auto";
  } else {
    shouldPumpRun      = false;
    state.statusText   = "Attente auto";
  }

  state.pumpOn = shouldPumpRun;
  digitalWrite(RELAY_PIN,      state.pumpOn      ? HIGH : LOW);
  digitalWrite(PUMP_LED_PIN,   state.pumpOn      ? HIGH : LOW);
  // Rappel : STATUS_LED (verte) reflète la pluie, déjà mis dans readSensors()
  digitalWrite(STATUS_LED_PIN, s.rainDetected ? HIGH : LOW);

  Serial.print("[CONTROL] Mode=");  Serial.print(modeToString(state.mode));
  Serial.print(" Pump=");           Serial.print(state.pumpOn ? "ON" : "OFF");
  Serial.print(" Reason=");         Serial.println(state.statusText);
}

// ── MQTT publish ───────────────────────────────────────────────────────────────
void publishValue(const char *topic, const String &value, bool retained = true) {
  if (!mqttClient.connected()) return;
  mqttClient.publish(topic, value.c_str(), retained);
}

void sendMQTT() {
  publishValue(MQTT_TOPIC_TEMPERATURE, String(state.sensors.temperatureC, 1));
  publishValue(MQTT_TOPIC_HUMIDITY,    String(state.sensors.humidityPct,  1));
  publishValue(MQTT_TOPIC_SOIL,        String(state.sensors.soilMoisturePct));
  publishValue(MQTT_TOPIC_PUMP,        state.pumpOn                ? "ON" : "OFF");
  publishValue(MQTT_TOPIC_RAIN,        state.sensors.rainDetected  ? "1"  : "0");
  publishValue(MQTT_TOPIC_PIR,         state.sensors.motionDetected? "1"  : "0");
  Serial.println("[MQTT] Sensor data published");
}

// ── LCD ────────────────────────────────────────────────────────────────────────
void renderPage0() {
  lcd.clear();
  lcd.setCursor(0, 0);
  printFixed("Temperature=10C");
  lcd.setCursor(0, 1);
  printFixed("Humidite=25%");
}

void renderRainPage() {
  lcd.clear();
  lcd.setCursor(0, 0);
  printFixed("Detection du");
  lcd.setCursor(0, 1);
  printFixed("pluie");
}

void renderPage1() {
  char line[17];
  lcd.clear();
  lcd.setCursor(0, 0);
  printFixed(state.pumpOn ? LCD_PUMP_ON_LINE : LCD_PUMP_OFF_LINE);
  lcd.setCursor(0, 1);
  snprintf(line, sizeof(line), "%s", state.statusText);
  printFixed(line);
}

void updateLCD() {
  if (millis() - lastLcdRefreshMs < LCD_REFRESH_INTERVAL_MS && !lcdDirty) return;
  lastLcdRefreshMs = millis();
  lcdDirty = false;
  if (state.sensors.rainDetected ||
      (lastRainDetectionMs != 0 && millis() - lastRainDetectionMs <= RAIN_MESSAGE_HOLD_MS)) {
    renderRainPage();
    return;
  }
  const unsigned long elapsed = millis() - lcdCycleStartMs;
  if ((elapsed / LCD_PAGE_INTERVAL_MS) % 2 == 0) renderPage0();
  else                                             renderPage1();
}

// ── MQTT callback ──────────────────────────────────────────────────────────────
void onMqttMessage(char *topic, byte *payload, unsigned int length) {
  String message;
  for (unsigned int i = 0; i < length; i++) message += static_cast<char>(payload[i]);
  message.trim();
  message.toUpperCase();

  Serial.print("[MQTT] "); Serial.print(topic); Serial.print(": "); Serial.println(message);

  if (String(topic) != MQTT_TOPIC_CONTROL) return;

  if      (message == "ON")   state.mode = PumpMode::ForcedOn;
  else if (message == "OFF")  state.mode = PumpMode::ForcedOff;
  else if (message == "AUTO") state.mode = PumpMode::Auto;

  controlPump();
  lcdDirty = true;
  publishValue(MQTT_TOPIC_PUMP, state.pumpOn ? "ON" : "OFF");
}

// ── Connexions réseau ──────────────────────────────────────────────────────────
void ensureWiFiConnected() {
  if (WiFi.status() == WL_CONNECTED) return;
  const unsigned long now = millis();
  if (now - lastWifiRetryMs < WIFI_RETRY_INTERVAL_MS) return;
  lastWifiRetryMs = now;
  Serial.print("[WIFI] Connecting to "); Serial.println(WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void ensureMQTTConnected() {
  if (WiFi.status() != WL_CONNECTED || mqttClient.connected()) return;
  const unsigned long now = millis();
  if (now - lastMqttRetryMs < MQTT_RETRY_INTERVAL_MS) return;
  lastMqttRetryMs = now;
  Serial.print("[MQTT] Connecting to "); Serial.print(MQTT_HOST); Serial.print(':'); Serial.println(MQTT_PORT);
  if (mqttClient.connect(MQTT_CLIENT_ID)) {
    Serial.println("[MQTT] Connected");
    mqttClient.subscribe(MQTT_TOPIC_CONTROL);
    publishValue(MQTT_TOPIC_PUMP, state.pumpOn ? "ON" : "OFF");
  } else {
    Serial.print("[MQTT] Failed, state="); Serial.println(mqttClient.state());
  }
}

}  // namespace

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  // RAIN : INPUT_PULLUP -> HIGH au repos, LOW quand bouton appuye
  pinMode(RAIN_PIN,       INPUT_PULLUP);
  // PIR  : INPUT          → LOW au repos, HIGH si mouvement (alimenté VCC/GND)
  pinMode(PIR_PIN,        INPUT);
  pinMode(RELAY_PIN,      OUTPUT);
  pinMode(PUMP_LED_PIN,   OUTPUT);
  pinMode(STATUS_LED_PIN, OUTPUT);

  // Auto-test LEDs
  digitalWrite(RELAY_PIN,      LOW);
  digitalWrite(PUMP_LED_PIN,   HIGH);
  digitalWrite(STATUS_LED_PIN, HIGH);
  delay(LED_SELF_TEST_MS);
  digitalWrite(PUMP_LED_PIN,   LOW);
  digitalWrite(STATUS_LED_PIN, LOW);

  Wire.begin(LCD_SDA_PIN, LCD_SCL_PIN);
  lcd.init();
  lcd.backlight();
  showBootScreen();

  dht.setup(DHT_PIN, DHTesp::DHT22);
  delay(DHT_WARMUP_MS);

  WiFi.mode(WIFI_STA);
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setCallback(onMqttMessage);

  readSensors();
  lastSensorReadMs = millis();
  controlPump();
  lcdCycleStartMs = millis();
  lcdDirty = true;

  Serial.println("[SYSTEM] Smart irrigation ready");
}

void loop() {
  const unsigned long now = millis();

  ensureWiFiConnected();
  ensureMQTTConnected();
  mqttClient.loop();

  if (updateRainState()) {
    controlPump();
  }

  if (now - lastSensorReadMs >= SENSOR_INTERVAL_MS) {
    lastSensorReadMs = now;
    readSensors();
    controlPump();
    lcdDirty = true;
  }

  if (now - lastMqttPublishMs >= MQTT_PUBLISH_INTERVAL_MS) {
    lastMqttPublishMs = now;
    sendMQTT();
  }

  updateLCD();
}
