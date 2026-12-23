/*********
  Rui Santos
  Complete project details at https://RandomNerdTutorials.com/vs-code-platformio-ide-esp32-esp8266-arduino/
*********/

#include <Arduino.h>
#include <EspMultiLogger.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <WiFiManager.h> // https://github.com/tzapu/WiFiManager
#include <time.h>
#include <EEPROM.h>
#include <stdlib.h>
#include <HealthMonitor.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <WiFiUdp.h>
#include <math.h>

/*
Configuration
*/
const char* versionStr = "20261222v2.00";

#define MQTT_PASS_LEN 80

#define ONBOARD_LED_PIN 2

char mqtt_server[40] = "192.168.2.127";
char mqtt_port[6] = "1883";

char mqtt_user[32] = "";
char mqtt_pass[MQTT_PASS_LEN] = "";

#define MQTT_RETRY_INTERVAL 5000 // ms
unsigned long lastMqttAttempt = 0;
#define WIFI_RECONNECT_INTERVAL_MS 5000UL
#define MQTT_HEALTH_EXPIRE_AFTER_SECONDS 300U
#define LOOP_WATCHDOG_TIMEOUT_MS 300000UL
#define MQTT_WATCHDOG_TIMEOUT_MS 600000UL
#define WATCHDOG_REBOOT_LIMIT 3U
#define WATCHDOG_REBOOT_WINDOW_SECONDS 1800U
#define WLED_AUDIO_SYNC_PORT 11988
#define WLED_AUDIO_SYNC_TIMEOUT_MS 2500UL
#define WLED_AUDIO_SYNC_FULL_SCALE 220.0f

const IPAddress WLED_AUDIO_SYNC_MULTICAST_IP(239, 0, 0, 1);
WiFiUDP wledAudioSyncUdp;

static portMUX_TYPE loopWatchdogMux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t lastCompletedLoopMillis = 0;
static uint32_t mqttOutageStartMillis = 0;
RTC_DATA_ATTR static uint32_t watchdogRebootCount = 0;
RTC_DATA_ATTR static time_t watchdogRebootWindowStart = 0;
static bool watchdogRestartPending = false;

static bool requestGuardedRestart(const char* reason) {
  if (watchdogRestartPending) {
    return false;
  }

  time_t now = time(nullptr);
  const bool validTime = now > 8 * 3600 * 2;

  if (validTime) {
    if (watchdogRebootWindowStart == 0 ||
        now - watchdogRebootWindowStart >= WATCHDOG_REBOOT_WINDOW_SECONDS) {
      watchdogRebootCount = 0;
      watchdogRebootWindowStart = now;
    }
  }

  if (watchdogRebootCount >= WATCHDOG_REBOOT_LIMIT) {
    Serial.printf("%s; reboot blocked because watchdog limit was reached (%u reboots)\n",
                  reason, static_cast<unsigned int>(WATCHDOG_REBOOT_LIMIT));
    return false;
  }

  watchdogRebootCount++;
  Serial.printf("%s; restarting ESP (watchdog reboot %u/%u)\n",
                reason,
                static_cast<unsigned int>(watchdogRebootCount),
                static_cast<unsigned int>(WATCHDOG_REBOOT_LIMIT));
  watchdogRestartPending = true;
  ESP.restart();
  return true;
}

void loopWatchdogTask(void* parameter) {
  (void)parameter;
  for (;;) {
    uint32_t lastCompleted;
    portENTER_CRITICAL(&loopWatchdogMux);
    lastCompleted = lastCompletedLoopMillis;
    portEXIT_CRITICAL(&loopWatchdogMux);

    if (static_cast<uint32_t>(millis() - lastCompleted) >= LOOP_WATCHDOG_TIMEOUT_MS) {
      requestGuardedRestart("Loop watchdog timeout");
    }

    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

// Health monitoring topics
char MQTT_TOPIC_HEALTH_STATUS[60];
char MQTT_TOPIC_HEALTH_RSSI[60];
char MQTT_TOPIC_HEALTH_HEAP[60];
char MQTT_TOPIC_HEALTH_MIN_HEAP[60];
char MQTT_TOPIC_HEALTH_MAX_ALLOC_HEAP[60];
char MQTT_TOPIC_HEALTH_UPTIME[60];
char MQTT_TOPIC_HEALTH_LOOP_RATE[60];
char MQTT_TOPIC_HEALTH_LOOP_AVG_US[60];
char MQTT_TOPIC_HEALTH_LOOP_MAX_US[60];
char MQTT_TOPIC_HEALTH_WIFI[60];
char MQTT_TOPIC_HEALTH_MQTT[60];
char MQTT_TOPIC_HEALTH_MQTT_FAILS[60];
char MQTT_TOPIC_AVAILABILITY[60];  // LWT topic for device availability

// Logical D0-D14 outputs; UART, strapping, flash, and input-only pins are excluded.
const uint8_t GPIO_OUTPUT_PINS[] = {
  4, 13, 14, 16, 17, 18, 19, 21, 22,
  23, 25, 26, 27, 32, 33
};
const size_t GPIO_OUTPUT_COUNT = sizeof(GPIO_OUTPUT_PINS) / sizeof(GPIO_OUTPUT_PINS[0]);
enum GpioPattern {
  GPIO_PATTERN_CHASE,
  GPIO_PATTERN_ALTERNATE,
  GPIO_PATTERN_WAVE,
  GPIO_PATTERN_TWINKLE,
  GPIO_PATTERN_TWINKLE_FAST,
  GPIO_PATTERN_ON,
  GPIO_PATTERN_OFF,
  GPIO_PATTERN_MANUAL,
  GPIO_PATTERN_AUDIO_SYNC,
  GPIO_PATTERN_AUDIO_SYNC_ALL
};
GpioPattern activeGpioPattern = GPIO_PATTERN_CHASE;
GpioPattern localGpioPattern = GPIO_PATTERN_CHASE;
bool gpioOutputStates[GPIO_OUTPUT_COUNT] = {};
bool individualOutputStates[GPIO_OUTPUT_COUNT] = {};
bool individualOutputStateKnown[GPIO_OUTPUT_COUNT] = {};
uint8_t gpioOutputBrightnessPercent[GPIO_OUTPUT_COUNT] = {};
uint8_t gpioBrightnessPercent = 100;
uint8_t audioSyncBrightnessPercent = 0;
uint32_t lastAudioSyncPacketMillis = 0;
bool audioSyncPeakPending = false;
size_t gpioPatternStep = 0;
unsigned long lastGpioPatternUpdate = 0;
bool gpioPatternNeedsUpdate = false;
bool gpioTopicsSubscribed = false;
bool gpioBrightnessTopicsSubscribed = false;
bool globalPatternTopicSubscribed = false;
bool onboardLedState = false;
WiFiClient espClient;
PubSubClient mqttClient(espClient);
bool otaInProgress = false;

bool tzApplied = false;      // true if POSIX TZ was applied by system
bool tzFallbackActive = false; // true if we forced CET fallback

// Calculate whether given UTC time is in German DST (CEST)
// Uses civil date algorithms to be portable without timegm/timezone.
static long days_from_civil(long y, unsigned m, unsigned d) {
  y -= m <= 2;
  const long era = (y >= 0 ? y : y-399) / 400;
  const unsigned yoe = (unsigned)(y - era * 400);
  const unsigned doy = (153*(m + (m > 2 ? -3 : 9)) + 2)/5 + d - 1;
  const unsigned doe = yoe * 365 + yoe/4 - yoe/100 + doy;
  return era * 146097 + (long)doe - 719468; // days since 1970-01-01
}

static int weekday_sakamoto(int y, int m, int d) {
  static int t[] = {0,3,2,5,0,3,5,1,4,6,2,4};
  if (m < 3) y -= 1;
  return (y + y/4 - y/100 + y/400 + t[m-1] + d) % 7; // 0 = Sunday
}

bool isGermanDST(time_t utc) {
  struct tm gm;
  gmtime_r(&utc, &gm);
  int year = gm.tm_year + 1900;

  auto last_day_of_month = [&](int y, int month) {
    // days per month, account for leap year in Feb
    if (month == 2) {
      bool leap = ( (y%4==0 && y%100!=0) || (y%400==0) );
      return leap ? 29 : 28;
    }
    const int mdays[] = {0,31,28,31,30,31,30,31,31,30,31,30,31};
    return mdays[month];
  };

  int lastMar = last_day_of_month(year, 3);
  int wdLastMar = weekday_sakamoto(year, 3, lastMar); // 0=Sun
  int lastSundayMar = lastMar - wdLastMar;
  int lastOct = last_day_of_month(year, 10);
  int wdLastOct = weekday_sakamoto(year, 10, lastOct);
  int lastSundayOct = lastOct - wdLastOct;

  // DST start at last Sunday March 01:00 UTC
  long start_days = days_from_civil(year, 3, lastSundayMar);
  time_t start = start_days * 86400 + 1*3600;
  // DST end at last Sunday October 01:00 UTC
  long end_days = days_from_civil(year, 10, lastSundayOct);
  time_t end = end_days * 86400 + 1*3600;

  return (utc >= start && utc < end);
}

// Compute displayed local time (seconds) when TZ not applied: base + DST
time_t displayedLocalTimeSec(time_t nowUtc) {
  const time_t base = 3600; // CET offset
  time_t dst = isGermanDST(nowUtc) ? 3600 : 0;
  return nowUtc + base + dst;
}

// Format local time into buffer. Handles tzApplied case and fallback case.
void formatLocalTime(time_t nowUtc, char* buf, size_t len) {
  if (tzApplied) {
    struct tm lt;
    localtime_r(&nowUtc, &lt);
    strftime(buf, len, "%Y-%m-%d %H:%M:%S %Z", &lt);
  } else {
    time_t dt = displayedLocalTimeSec(nowUtc);
    struct tm t;
    gmtime_r(&dt, &t);
    bool dst = isGermanDST(nowUtc);
    char suffix[8];
    snprintf(suffix, sizeof(suffix), dst ? " CEST" : " CET");
    strftime(buf, len, "%Y-%m-%d %H:%M:%S", &t);
    // append suffix if space
    strncat(buf, suffix, len - strlen(buf) - 1);
  }
}

EspMultiLogger* InfoLogger;
EspMultiLogger* DebugLogger;
bool on = true;

// Health Monitor instance
HealthMonitor healthMonitor;
#define DEFAULT_DEVICE_PREFIX "ESP_Default"
char device_prefix[16] = DEFAULT_DEVICE_PREFIX ; // Default prefix
const char* MQTT_TOPIC_GLOBAL_PATTERN = "MyLED/gpio/pattern";

// Auto-discovery platform selection
enum DiscoveryPlatform { DISCOVERY_NONE = 0, DISCOVERY_HOMEASSISTANT = 1 };
DiscoveryPlatform discoveryPlatform = DISCOVERY_NONE; // Default to Home Assistant

// Persistent config stored in EEPROM
#define CONFIG_MAGIC "CFG2"
struct DeviceConfig {
  char magic[4];
  char device_prefix[16];
  char mqtt_server[40];
  char mqtt_port[6];
  char mqtt_user[32];
  char mqtt_pass[MQTT_PASS_LEN];
  uint8_t discovery_platform;
};

void loadConfig() {
  EEPROM.begin(512);
  DeviceConfig cfg;
  EEPROM.get(0, cfg);
  if (memcmp(cfg.magic, CONFIG_MAGIC, 4) == 0) {
    // copy values into globals, ensure NUL termination
    memcpy(device_prefix, cfg.device_prefix, sizeof(device_prefix));
    device_prefix[sizeof(device_prefix)-1] = '\0';
    memcpy(mqtt_server, cfg.mqtt_server, sizeof(mqtt_server));
    mqtt_server[sizeof(mqtt_server)-1] = '\0';
    memcpy(mqtt_port, cfg.mqtt_port, sizeof(mqtt_port));
    mqtt_port[sizeof(mqtt_port)-1] = '\0';
    memcpy(mqtt_user, cfg.mqtt_user, sizeof(mqtt_user));
    mqtt_user[sizeof(mqtt_user)-1] = '\0';
    memcpy(mqtt_pass, cfg.mqtt_pass, sizeof(mqtt_pass));
    mqtt_pass[sizeof(mqtt_pass)-1] = '\0';
    discoveryPlatform = (DiscoveryPlatform)cfg.discovery_platform;
    Serial.println("Loaded config from EEPROM");
  } else {
    Serial.println("No valid config in EEPROM, using defaults");
  }
}

void saveConfig() {
  DeviceConfig cfg;
  memcpy(cfg.magic, CONFIG_MAGIC, 4);
  memset(cfg.device_prefix, 0, sizeof(cfg.device_prefix));
  memset(cfg.mqtt_server, 0, sizeof(cfg.mqtt_server));
  memset(cfg.mqtt_port, 0, sizeof(cfg.mqtt_port));
  strncpy(cfg.device_prefix, device_prefix, sizeof(cfg.device_prefix)-1);
  strncpy(cfg.mqtt_server, mqtt_server, sizeof(cfg.mqtt_server)-1);
  strncpy(cfg.mqtt_port, mqtt_port, sizeof(cfg.mqtt_port)-1);
  strncpy(cfg.mqtt_user, mqtt_user, sizeof(cfg.mqtt_user)-1);
  strncpy(cfg.mqtt_pass, mqtt_pass, sizeof(cfg.mqtt_pass)-1);
  cfg.discovery_platform = (uint8_t)discoveryPlatform;

  DeviceConfig existing;
  EEPROM.get(0, existing);
  if (memcmp(&existing, &cfg, sizeof(cfg)) == 0) {
    Serial.println("EEPROM: no change, skipping write");
    return;
  }

  EEPROM.put(0, cfg);
  EEPROM.commit();
  Serial.println("Saved config to EEPROM");
}

// NTP / TZ configuration
const char* ntpServer = "pool.ntp.org";
// TZ string for Germany: CET (UTC+1) / CEST (UTC+2), handles DST automatically
// Format: std time name offset dst name,rule
const char* tzGermany = "CET-1CEST,M3.5.0/02:00,M10.5.0/03:00";

void setupTime() {
  // set TZ for Germany (CET/CEST)
  setenv("TZ", tzGermany, 1);
  tzset();

  // ask NTP to sync (use 0,0 because TZ should handle offsets)
  configTime(0, 0, ntpServer);
  InfoLogger->println("Waiting for NTP time sync...");

  time_t now;
  int attempts = 0;
  while ((now = time(nullptr)) < 8 * 3600 * 2 && attempts < 20) {
    delay(1000);
    InfoLogger->print(".");
    attempts++;
  }

  if (now > 8 * 3600 * 2) {
    // re-apply tz rules after sync and show both UTC and local for diagnosis
    tzset();
    struct tm tm_utc, tm_local;
    gmtime_r(&now, &tm_utc);
    localtime_r(&now, &tm_local);

    char buf[64];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S UTC", &tm_utc);
    InfoLogger->printf("\nUTC time: %s\n", buf);
    // Use formatLocalTime to show either system localtime or computed fallback
    char localBuf[80];
    formatLocalTime(now, localBuf, sizeof(localBuf));
    InfoLogger->printf("Local time: %s\n", localBuf);
    // Diagnostic: print TZ env and DST flag/name
    const char* tz = getenv("TZ");
    InfoLogger->printf("TZ env: %s\n", tz ? tz : "(null)");
    InfoLogger->printf("local isdst=%d\n", tm_local.tm_isdst);
    // tm_zone is not portable; use TZ env and tm_local.tm_isdst diagnostics above

    // If local == UTC, TZ didn't apply — fallback to forcing CET
      if (tm_local.tm_hour == tm_utc.tm_hour) {
        InfoLogger->println("TZ not applied — falling back to forced CET (UTC+1)");
        // Force CET (UTC+1) if the core does not apply the POSIX timezone.
        // so fall back to a fixed offset to ensure correct winter time. DST handled in software.
        configTime(3600, 0, ntpServer);
        tzFallbackActive = true;
        delay(500); // allow time to re-sync small
        now = time(nullptr);
        char localBuf2[80];
        formatLocalTime(now, localBuf2, sizeof(localBuf2));
        InfoLogger->printf("After fallback local time: %s\n", localBuf2);
      } else {
        tzApplied = true;
      }

    InfoLogger->println("\nTime synchronized!");
    InfoLogger->printf("Current time: %s", ctime(&now));
  } else {
    InfoLogger->println("\nFailed to sync time, using millis() fallback");
  }
}

// Publish Home Assistant MQTT Discovery messages
void publishHomeAssistantDiscovery() {
  char topic[128];
  char payload[512];

  InfoLogger->println("Publishing Home Assistant discovery messages...");

  // Health Status Sensor
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_health/config", device_prefix);
  snprintf(payload, sizeof(payload), 
    "{\"name\":\"Health %s\",\"state_topic\":\"%s\",\"value_template\":\"{{ value_json.status }}\","
    "\"expire_after\":%u,"
    "\"json_attributes_topic\":\"%s\",\"unique_id\":\"%s_health\","
    "\"entity_category\":\"diagnostic\",\"icon\":\"mdi:heart-pulse\","
    "\"availability_topic\":\"%s\","
    "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\"}}",
    device_prefix, MQTT_TOPIC_HEALTH_STATUS, MQTT_HEALTH_EXPIRE_AFTER_SECONDS,
    MQTT_TOPIC_HEALTH_STATUS, device_prefix,
    MQTT_TOPIC_AVAILABILITY, device_prefix, device_prefix);
  mqttClient.publish(topic, payload);
  InfoLogger->println("  Health status discovery published");

  // WiFi RSSI Sensor
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_rssi/config", device_prefix);
  snprintf(payload, sizeof(payload), 
    "{\"name\":\"WiFi Signal %s\",\"device_class\":\"signal_strength\","
    "\"state_topic\":\"%s\",\"unit_of_measurement\":\"dBm\",\"unique_id\":\"%s_rssi\","
    "\"entity_category\":\"diagnostic\",\"availability_topic\":\"%s\","
    "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\"}}",
    device_prefix, MQTT_TOPIC_HEALTH_RSSI, device_prefix, MQTT_TOPIC_AVAILABILITY,
    device_prefix, device_prefix);
  mqttClient.publish(topic, payload);
  InfoLogger->println("  RSSI discovery published");

  // Free Heap Sensor
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_heap/config", device_prefix);
  snprintf(payload, sizeof(payload), 
    "{\"name\":\"Free Memory %s\",\"state_topic\":\"%s\",\"unit_of_measurement\":\"B\","
    "\"unique_id\":\"%s_heap\",\"entity_category\":\"diagnostic\",\"icon\":\"mdi:memory\","
    "\"availability_topic\":\"%s\","
    "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\"}}",
    device_prefix, MQTT_TOPIC_HEALTH_HEAP, device_prefix, MQTT_TOPIC_AVAILABILITY,
    device_prefix, device_prefix);
  mqttClient.publish(topic, payload);
  InfoLogger->println("  Heap discovery published");

  // Uptime Sensor
  snprintf(topic, sizeof(topic), "homeassistant/sensor/%s_uptime/config", device_prefix);
  snprintf(payload, sizeof(payload), 
    "{\"name\":\"Uptime %s\",\"device_class\":\"duration\","
    "\"state_topic\":\"%s\",\"unit_of_measurement\":\"s\",\"unique_id\":\"%s_uptime\","
    "\"entity_category\":\"diagnostic\",\"availability_topic\":\"%s\","
    "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\"}}",
    device_prefix, MQTT_TOPIC_HEALTH_UPTIME, device_prefix, MQTT_TOPIC_AVAILABILITY,
    device_prefix, device_prefix);
  mqttClient.publish(topic, payload);
  InfoLogger->println("  Uptime discovery published");
}

// Publish discovery messages based on configured platform
void publishDiscoveryMessages() {
  if (discoveryPlatform == DISCOVERY_HOMEASSISTANT) {
    publishHomeAssistantDiscovery();
  }
}

// Track if discovery has been published
bool discoveryPublished = false;

void publishHealthMetrics() {
  if (!mqttClient.connected()) {
    healthMonitor.setMQTTConnected(false);
    return;
  }
  
  healthMonitor.setMQTTConnected(true);
  
  // Update health data
  healthMonitor.update();
  
  // Get health data
  HealthMonitor::HealthData health = healthMonitor.getData();
  
  // Publish JSON status (retained)
  String jsonStatus = healthMonitor.getStatusJSON();
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_STATUS, jsonStatus.c_str(), true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop(); // Flush buffer
  yield();
  
  // Publish individual metrics
  char buffer[16];
  
  // RSSI
  snprintf(buffer, sizeof(buffer), "%d", health.wifi.rssi);
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_RSSI, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();
  
  // Heap
  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.system.freeHeap));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_HEAP, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();

  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.system.minFreeHeap));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_MIN_HEAP, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();

  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.system.maxAllocHeap));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_MAX_ALLOC_HEAP, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();

  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.loop.iterationsPerSecond));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_LOOP_RATE, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();

  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.loop.averageDurationUs));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_LOOP_AVG_US, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();

  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.loop.maxDurationUs));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_LOOP_MAX_US, buffer, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();
  
  // Uptime
  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.system.uptime));
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_UPTIME, buffer, false)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();
  
  // WiFi Status
  const char* wifiStatus = health.wifi.connected ? "online" : "offline";
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_WIFI, wifiStatus, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();
  
  // MQTT Status
  const char* mqttStatus = health.mqtt.connected ? "online" : "offline";
  if (!mqttClient.publish(MQTT_TOPIC_HEALTH_MQTT, mqttStatus, true)) {
    healthMonitor.recordMQTTFailure();
  }
  mqttClient.loop();
  
  // MQTT Failures - DON'T record failure here to avoid feedback loop!
  snprintf(buffer, sizeof(buffer), "%lu", static_cast<unsigned long>(health.mqtt.failures));
  mqttClient.publish(MQTT_TOPIC_HEALTH_MQTT_FAILS, buffer, false);
  // Note: Intentionally not checking return value to prevent self-reinforcing failure count
  
  InfoLogger->printf("Health published: %s\n", healthMonitor.getStatusString().c_str());
}

const char* gpioPatternName(GpioPattern pattern) {
  switch (pattern) {
    case GPIO_PATTERN_CHASE: return "chase";
    case GPIO_PATTERN_ALTERNATE: return "alternate";
    case GPIO_PATTERN_WAVE: return "wave";
    case GPIO_PATTERN_TWINKLE: return "twinkle";
    case GPIO_PATTERN_TWINKLE_FAST: return "twinkle_fast";
    case GPIO_PATTERN_ON: return "on";
    case GPIO_PATTERN_OFF: return "off";
    case GPIO_PATTERN_MANUAL: return "individual";
    case GPIO_PATTERN_AUDIO_SYNC: return "audio_sync";
    case GPIO_PATTERN_AUDIO_SYNC_ALL: return "audio_sync_all";
  }
  return "unknown";
}

bool isAudioSyncPattern(GpioPattern pattern) {
  return pattern == GPIO_PATTERN_AUDIO_SYNC ||
         pattern == GPIO_PATTERN_AUDIO_SYNC_ALL;
}

void setGpioOutput(size_t outputIndex, bool high, bool logChange = true, bool forceUpdate = false) {
  bool stateChanged = gpioOutputStates[outputIndex] != high;
  if (!stateChanged && !forceUpdate) return;

  gpioOutputStates[outputIndex] = high;
  uint16_t brightnessPercent = gpioOutputBrightnessPercent[outputIndex];
  if (isAudioSyncPattern(activeGpioPattern)) {
    brightnessPercent = (brightnessPercent * audioSyncBrightnessPercent) / 100U;
  }
  uint8_t pwmValue = high ? static_cast<uint8_t>((brightnessPercent * 255U) / 100U) : 0;
  analogWrite(GPIO_OUTPUT_PINS[outputIndex], pwmValue);
  if (logChange && stateChanged) {
    InfoLogger->printf("GPIO output D%u (GPIO %u) set %s\n",
                       static_cast<unsigned int>(outputIndex),
                       static_cast<unsigned int>(GPIO_OUTPUT_PINS[outputIndex]),
                       high ? "ON" : "OFF");
  }
}

void setAllGpioOutputs(bool high) {
  for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
    setGpioOutput(i, high);
  }
  onboardLedState = high;
  analogWrite(ONBOARD_LED_PIN, high
    ? static_cast<uint8_t>((gpioBrightnessPercent * 255U) / 100U)
    : 0);
}

bool payloadEquals(const byte* payload, unsigned int length, const char* expected) {
  size_t expectedLength = strlen(expected);
  return length == expectedLength && memcmp(payload, expected, expectedLength) == 0;
}

bool parseBrightness(const byte* payload, unsigned int length, uint8_t& brightness) {
  if (length == 0 || length > 3) return false;

  unsigned int value = 0;
  for (unsigned int i = 0; i < length; i++) {
    if (payload[i] < '0' || payload[i] > '9') return false;
    value = value * 10 + payload[i] - '0';
  }
  if (value > 100) return false;

  brightness = static_cast<uint8_t>(value);
  return true;
}

void selectGpioPattern(GpioPattern pattern) {
  setAllGpioOutputs(false);
  activeGpioPattern = pattern;
  gpioPatternStep = 0;
  gpioPatternNeedsUpdate = pattern != GPIO_PATTERN_OFF && pattern != GPIO_PATTERN_MANUAL;
  if (pattern == GPIO_PATTERN_MANUAL) {
    for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
      if (individualOutputStateKnown[i]) {
        setGpioOutput(i, individualOutputStates[i]);
      }
    }
  }
  if (isAudioSyncPattern(pattern)) {
    audioSyncBrightnessPercent = 0;
    audioSyncPeakPending = false;
    lastAudioSyncPacketMillis = millis();
    lastGpioPatternUpdate = lastAudioSyncPacketMillis;
  }
  if (pattern == GPIO_PATTERN_ON) {
    setAllGpioOutputs(true);
  }
  InfoLogger->printf("GPIO pattern selected: %s\n", gpioPatternName(pattern));
}

void maintainWledAudioSyncListener() {
  static bool listening = false;
  static uint32_t lastStartAttempt = 0;

  if (WiFi.status() != WL_CONNECTED) {
    if (listening) {
      wledAudioSyncUdp.stop();
      listening = false;
    }
    return;
  }

  if (listening || millis() - lastStartAttempt < 5000UL) return;
  lastStartAttempt = millis();
  listening = wledAudioSyncUdp.beginMulticast(
    WLED_AUDIO_SYNC_MULTICAST_IP, WLED_AUDIO_SYNC_PORT);
  if (listening) {
    InfoLogger->printf("WLED Audio Sync listening on 239.0.0.1:%u\n",
                       static_cast<unsigned int>(WLED_AUDIO_SYNC_PORT));
  } else {
    InfoLogger->println("Failed to join WLED Audio Sync multicast group");
  }
}

void maintainWifiConnection() {
  if (otaInProgress) return;

  static uint32_t lastReconnectAttempt = 0;
  static bool wasDisconnected = false;

  const int wifiStatus = static_cast<int>(WiFi.status());
  if (wifiStatus == WL_CONNECTED) {
    if (wasDisconnected) {
      Serial.println("Wi-Fi connection restored");
      wasDisconnected = false;
    }
    return;
  }

  const uint32_t now = millis();
  if (!wasDisconnected) {
    Serial.printf("Wi-Fi disconnected (status %d)\n", wifiStatus);
    wasDisconnected = true;
    lastReconnectAttempt = now - WIFI_RECONNECT_INTERVAL_MS;
  }

  if (static_cast<uint32_t>(now - lastReconnectAttempt) < WIFI_RECONNECT_INTERVAL_MS) return;

  lastReconnectAttempt = now;
  if (WiFi.reconnect()) {
    Serial.println("Wi-Fi reconnect requested");
  } else {
    Serial.println("Wi-Fi reconnect request failed");
  }
}

void receiveWledAudioSync() {
  const int packetSize = wledAudioSyncUdp.parsePacket();
  if (packetSize <= 0) return;

  if (!isAudioSyncPattern(activeGpioPattern)) {
    while (wledAudioSyncUdp.available()) wledAudioSyncUdp.read();
    return;
  }

  const bool isV2 = packetSize == 44;
  const bool isV1 = packetSize == 88;
  if (!isV1 && !isV2) {
    while (wledAudioSyncUdp.available()) wledAudioSyncUdp.read();
    return;
  }

  uint8_t packet[88] = {};
  const int bytesRead = wledAudioSyncUdp.read(packet, packetSize);
  if (bytesRead != packetSize || packet[5] != '\0') return;

  float sampleSmoothed;
  bool samplePeak;
  if (isV2 && memcmp(packet, "00002", 5) == 0) {
    memcpy(&sampleSmoothed, packet + 12, sizeof(sampleSmoothed));
    samplePeak = packet[16] != 0;
  } else if (isV1 && memcmp(packet, "00001", 5) == 0) {
    int32_t sampleAgc;
    memcpy(&sampleAgc, packet + 40, sizeof(sampleAgc));
    sampleSmoothed = static_cast<float>(sampleAgc);
    samplePeak = packet[52] != 0;
  } else {
    return;
  }

  if (!isfinite(sampleSmoothed) || sampleSmoothed < 0.0f || sampleSmoothed > 255.0f) return;

  float normalizedLevel = sampleSmoothed / WLED_AUDIO_SYNC_FULL_SCALE;
  if (normalizedLevel > 1.0f) normalizedLevel = 1.0f;
  audioSyncBrightnessPercent = static_cast<uint8_t>(normalizedLevel * 100.0f);
  audioSyncPeakPending = audioSyncPeakPending || samplePeak;
  lastAudioSyncPacketMillis = millis();
  gpioPatternNeedsUpdate = true;
}

void handleGpioMqttMessage(char* topic, byte* payload, unsigned int length) {
  char payloadText[24];
  unsigned int loggedLength = length < sizeof(payloadText) - 1 ? length : sizeof(payloadText) - 1;
  if (loggedLength > 0) memcpy(payloadText, payload, loggedLength);
  payloadText[loggedLength] = '\0';
  InfoLogger->printf("MQTT GPIO message: topic=%s payload=%s%s\n",
                     topic, payloadText, length > loggedLength ? "..." : "");

  char brightnessTopic[64];
  snprintf(brightnessTopic, sizeof(brightnessTopic), "%s/gpio/brightness/set", device_prefix);
  if (strcmp(topic, brightnessTopic) == 0) {
    uint8_t brightness;
    if (!parseBrightness(payload, length, brightness)) {
      InfoLogger->println("Invalid GPIO brightness; expected a value from 0 to 100");
      return;
    }

    gpioBrightnessPercent = brightness;
    for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
      gpioOutputBrightnessPercent[i] = brightness;
      setGpioOutput(i, gpioOutputStates[i], false, true);
    }
    analogWrite(ONBOARD_LED_PIN, onboardLedState
      ? static_cast<uint8_t>((gpioBrightnessPercent * 255U) / 100U)
      : 0);
    InfoLogger->printf("GPIO brightness set to %u%% (PWM %u/255)\n",
                       static_cast<unsigned int>(gpioBrightnessPercent),
                       static_cast<unsigned int>((gpioBrightnessPercent * 255U) / 100U));
    return;
  }

  for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
    char individualBrightnessTopic[64];
    snprintf(individualBrightnessTopic, sizeof(individualBrightnessTopic),
             "%s/gpio/D%u/brightness/set", device_prefix, static_cast<unsigned int>(i));
    if (strcmp(topic, individualBrightnessTopic) != 0) continue;

    uint8_t brightness;
    if (!parseBrightness(payload, length, brightness)) {
      InfoLogger->printf("Invalid brightness for D%u; expected a value from 0 to 100\n",
                         static_cast<unsigned int>(i));
      return;
    }

    gpioOutputBrightnessPercent[i] = brightness;
    setGpioOutput(i, gpioOutputStates[i], false, true);
    InfoLogger->printf("GPIO D%u brightness set to %u%% (PWM %u/255)\n",
                       static_cast<unsigned int>(i),
                       static_cast<unsigned int>(brightness),
                       static_cast<unsigned int>((brightness * 255U) / 100U));
    return;
  }

  char patternTopic[64];
  snprintf(patternTopic, sizeof(patternTopic), "%s/gpio/pattern/set", device_prefix);
  const bool isLocalPatternTopic = strcmp(topic, patternTopic) == 0;
  const bool isGlobalPatternTopic = strcmp(topic, MQTT_TOPIC_GLOBAL_PATTERN) == 0;
  if (isLocalPatternTopic || isGlobalPatternTopic) {
    if (isGlobalPatternTopic && payloadEquals(payload, length, "local")) {
      selectGpioPattern(localGpioPattern);
      return;
    }

    GpioPattern requestedPattern = GPIO_PATTERN_CHASE;
    bool validPattern = true;
    if (payloadEquals(payload, length, "chase") || payloadEquals(payload, length, "test")) {
      requestedPattern = GPIO_PATTERN_CHASE;
    } else if (payloadEquals(payload, length, "alternate")) {
      requestedPattern = GPIO_PATTERN_ALTERNATE;
    } else if (payloadEquals(payload, length, "wave")) {
      requestedPattern = GPIO_PATTERN_WAVE;
    } else if (payloadEquals(payload, length, "twinkle")) {
      requestedPattern = GPIO_PATTERN_TWINKLE;
    } else if (payloadEquals(payload, length, "twinkle_fast")) {
      requestedPattern = GPIO_PATTERN_TWINKLE_FAST;
    } else if (payloadEquals(payload, length, "audio_sync")) {
      requestedPattern = GPIO_PATTERN_AUDIO_SYNC;
    } else if (payloadEquals(payload, length, "audio_sync_all")) {
      requestedPattern = GPIO_PATTERN_AUDIO_SYNC_ALL;
    } else if (payloadEquals(payload, length, "on")) {
      requestedPattern = GPIO_PATTERN_ON;
    } else if (payloadEquals(payload, length, "off")) {
      requestedPattern = GPIO_PATTERN_OFF;
    } else if (payloadEquals(payload, length, "individual")) {
      requestedPattern = GPIO_PATTERN_MANUAL;
    } else {
      validPattern = false;
    }

    if (!validPattern) {
      InfoLogger->println("Unknown GPIO pattern; use chase, alternate, wave, twinkle, twinkle_fast, audio_sync, audio_sync_all, on, off, or individual");
      return;
    }

    if (isLocalPatternTopic) localGpioPattern = requestedPattern;
    selectGpioPattern(requestedPattern);
    return;
  }

  for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
    char expectedTopic[64];
    snprintf(expectedTopic, sizeof(expectedTopic), "%s/gpio/D%u/set", device_prefix, static_cast<unsigned int>(i));
    if (strcmp(topic, expectedTopic) != 0) continue;

    uint8_t pin = GPIO_OUTPUT_PINS[i];
    bool outputHigh;
    if ((length == 2 && memcmp(payload, "ON", 2) == 0) ||
        (length == 1 && payload[0] == '1')) {
      outputHigh = true;
    } else if ((length == 3 && memcmp(payload, "OFF", 3) == 0) ||
               (length == 1 && payload[0] == '0')) {
      outputHigh = false;
    } else {
      InfoLogger->printf("Invalid payload for D%u (GPIO %u)\n",
                         static_cast<unsigned int>(i), static_cast<unsigned int>(pin));
      return;
    }

    individualOutputStates[i] = outputHigh;
    individualOutputStateKnown[i] = true;
    localGpioPattern = GPIO_PATTERN_MANUAL;
    if (activeGpioPattern != GPIO_PATTERN_MANUAL) {
      setAllGpioOutputs(false);
      activeGpioPattern = GPIO_PATTERN_MANUAL;
      InfoLogger->println("GPIO pattern stopped by manual command");
    }
    setGpioOutput(i, outputHigh);
    return;
  }

  InfoLogger->printf("Ignoring unknown GPIO topic: %s\n", topic);
}

void updateGpioPattern() {
  unsigned long now = millis();
  if (isAudioSyncPattern(activeGpioPattern)) {
    if (now - lastAudioSyncPacketMillis >= WLED_AUDIO_SYNC_TIMEOUT_MS) {
      setAllGpioOutputs(false);
      audioSyncBrightnessPercent = 0;
      audioSyncPeakPending = false;
      activeGpioPattern = GPIO_PATTERN_CHASE;
      gpioPatternStep = 0;
      gpioPatternNeedsUpdate = true;
      lastGpioPatternUpdate = 0;
      InfoLogger->println("WLED Audio Sync timed out; returning to chase pattern");
    } else {
      if (activeGpioPattern == GPIO_PATTERN_AUDIO_SYNC_ALL) {
        if (gpioPatternNeedsUpdate) {
          gpioPatternNeedsUpdate = false;
          for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
            setGpioOutput(i, true, false, true);
          }
        }
        return;
      }

      unsigned long interval = 500UL - (audioSyncBrightnessPercent * 4UL);
      bool advanceForPeak = audioSyncPeakPending &&
                            now - lastGpioPatternUpdate >= 80UL;
      bool advanceForInterval = now - lastGpioPatternUpdate >= interval;
      if (advanceForPeak || advanceForInterval) {
        gpioPatternStep = (gpioPatternStep + 1) % GPIO_OUTPUT_COUNT;
        lastGpioPatternUpdate = now;
        audioSyncPeakPending = false;
      }

      if (gpioPatternNeedsUpdate || advanceForPeak || advanceForInterval) {
        gpioPatternNeedsUpdate = false;
        for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
          setGpioOutput(i, i == gpioPatternStep, false, i == gpioPatternStep);
        }
      }
      return;
    }
  }

  if (activeGpioPattern == GPIO_PATTERN_OFF || activeGpioPattern == GPIO_PATTERN_MANUAL) return;

  unsigned long interval = 250;
  if (activeGpioPattern == GPIO_PATTERN_CHASE) interval = 1000;
  else if (activeGpioPattern == GPIO_PATTERN_ALTERNATE) interval = 500;
  bool fastTwinkle = activeGpioPattern == GPIO_PATTERN_TWINKLE_FAST;
  if (!fastTwinkle && !gpioPatternNeedsUpdate && now - lastGpioPatternUpdate < interval) return;
  gpioPatternNeedsUpdate = false;
  lastGpioPatternUpdate = now;

  switch (activeGpioPattern) {
    case GPIO_PATTERN_CHASE:
      setAllGpioOutputs(false);
      setGpioOutput(gpioPatternStep, true);
      gpioPatternStep = (gpioPatternStep + 1) % GPIO_OUTPUT_COUNT;
      break;

    case GPIO_PATTERN_ALTERNATE:
      for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
        setGpioOutput(i, i % 2 == gpioPatternStep);
      }
      gpioPatternStep = 1 - gpioPatternStep;
      break;

    case GPIO_PATTERN_WAVE:
      setAllGpioOutputs(false);
      for (size_t i = 0; i < 3; i++) {
        setGpioOutput((gpioPatternStep + i) % GPIO_OUTPUT_COUNT, true);
      }
      gpioPatternStep = (gpioPatternStep + 1) % GPIO_OUTPUT_COUNT;
      break;

    case GPIO_PATTERN_TWINKLE: {
      unsigned int randomPattern = static_cast<unsigned int>(random(0, 1 << GPIO_OUTPUT_COUNT));
      for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
        setGpioOutput(i, (randomPattern & (1U << i)) != 0);
      }
      break;
    }

    case GPIO_PATTERN_TWINKLE_FAST: {
      unsigned int randomPattern = static_cast<unsigned int>(random(0, 1 << GPIO_OUTPUT_COUNT));
      for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
        setGpioOutput(i, (randomPattern & (1U << i)) != 0, false);
      }
      break;
    }

    case GPIO_PATTERN_ON:
      setAllGpioOutputs(true);
      break;

    case GPIO_PATTERN_OFF:
    case GPIO_PATTERN_MANUAL:
    case GPIO_PATTERN_AUDIO_SYNC:
    case GPIO_PATTERN_AUDIO_SYNC_ALL:
      break;
  }
}

void handleMqttConnection() {
  if (otaInProgress) return;

  if (mqttClient.connected()){
    mqttOutageStartMillis = millis();
    mqttClient.loop();
    if (!gpioTopicsSubscribed) {
      char gpioCommandTopic[48];
      snprintf(gpioCommandTopic, sizeof(gpioCommandTopic), "%s/gpio/+/set", device_prefix);
      if (mqttClient.subscribe(gpioCommandTopic)) {
        gpioTopicsSubscribed = true;
        InfoLogger->println("Subscribed to GPIO command topics");
      } else {
        InfoLogger->println("Failed to subscribe to GPIO command topics");
      }
    }
    if (!gpioBrightnessTopicsSubscribed) {
      char gpioBrightnessTopic[64];
      snprintf(gpioBrightnessTopic, sizeof(gpioBrightnessTopic),
               "%s/gpio/+/brightness/set", device_prefix);
      if (mqttClient.subscribe(gpioBrightnessTopic)) {
        gpioBrightnessTopicsSubscribed = true;
        InfoLogger->println("Subscribed to individual GPIO brightness topics");
      } else {
        InfoLogger->println("Failed to subscribe to individual GPIO brightness topics");
      }
    }
    if (!globalPatternTopicSubscribed) {
      if (mqttClient.subscribe(MQTT_TOPIC_GLOBAL_PATTERN)) {
        globalPatternTopicSubscribed = true;
        InfoLogger->printf("Subscribed to global GPIO pattern topic: %s\n",
                           MQTT_TOPIC_GLOBAL_PATTERN);
      } else {
        InfoLogger->printf("Failed to subscribe to global GPIO pattern topic: %s\n",
                           MQTT_TOPIC_GLOBAL_PATTERN);
      }
    }
    // Publish discovery messages on first connection
    if (!discoveryPublished && discoveryPlatform != DISCOVERY_NONE) {
      publishDiscoveryMessages();
      discoveryPublished = true;
      // Publish initial health status
      publishHealthMetrics();
    }
  } else{
    healthMonitor.setMQTTConnected(false);
    gpioTopicsSubscribed = false;
    gpioBrightnessTopicsSubscribed = false;
    globalPatternTopicSubscribed = false;
    discoveryPublished = false; // Reset on disconnect
    unsigned long now = millis();
    if (mqttOutageStartMillis == 0) {
      mqttOutageStartMillis = now;
    } else if (now - mqttOutageStartMillis >= MQTT_WATCHDOG_TIMEOUT_MS) {
      requestGuardedRestart("MQTT watchdog timeout");
    }
    if (now - lastMqttAttempt < MQTT_RETRY_INTERVAL) return;
    lastMqttAttempt = now;

    InfoLogger->println("Attempting MQTT connection...");
    char mqttClientName[32];
    snprintf(mqttClientName, sizeof(mqttClientName), "%s_MultiSensor", device_prefix);
    bool connected = false;
    
    // Connect with Last Will and Testament (LWT)
    // If device disconnects unexpectedly, broker will publish "offline" to availability topic
    if (mqtt_user[0] == '\0') {
      connected = mqttClient.connect(mqttClientName, MQTT_TOPIC_AVAILABILITY, 1, true, "offline");
    } else {
      connected = mqttClient.connect(mqttClientName, mqtt_user, mqtt_pass, MQTT_TOPIC_AVAILABILITY, 1, true, "offline");
    }
    if (connected) {
      InfoLogger->println("MQTT connected");
      healthMonitor.recordMQTTReconnect();
      healthMonitor.setMQTTConnected(true);
      
      // Publish birth message - device is online
      mqttClient.publish(MQTT_TOPIC_AVAILABILITY, "online", true);
      InfoLogger->println("Published availability: online");
    } else {
      InfoLogger->printf("MQTT failed, rc=%d\n", mqttClient.state());
      healthMonitor.recordMQTTFailure();
    }
  }
}

void myTelnetWelcome(WiFiClient& client) {
    client.println("=== ESP Multi Sensor Configuration ===\r\n");
    
    // Show current time (NTP sync status)
    time_t now = time(nullptr);
    if (now > 8 * 3600 * 2) {
        client.print("Current time: "); client.print(ctime(&now));
    } else {
        client.print("NTP: Not synchronized\r\n");
    }
    
    client.print("Firmware: "); client.print(versionStr); client.print("\r\n");
    client.print("Device Prefix: "); client.print(device_prefix); client.print("\r\n");
    
    // MQTT Configuration
    client.print("\r\n--- MQTT Configuration ---\r\n");
    client.print("Server: "); client.print(mqtt_server); client.print(":"); client.print(mqtt_port); client.print("\r\n");
    client.print("User: ");
    if (mqtt_user[0] == '\0') {
      client.print("(anonymous)\r\n");
    } else {
      client.print(mqtt_user); client.print("\r\n");
    }
    char mqttClientName[32];
    snprintf(mqttClientName, sizeof(mqttClientName), "%s_MultiSensor", device_prefix);
    client.print("Client ID: "); client.print(mqttClientName); client.print("\r\n");
    
    // MQTT Topics
    client.print("Topics:\r\n");
    // Health Status (non-redundant information only)
    client.print("\r\n--- Health Status ---\r\n");
    HealthMonitor::HealthData health = healthMonitor.getData();
    
    // Overall health
    client.print("Overall: ");
    if (health.status == HealthMonitor::HEALTHY) {
      client.print("[OK] Healthy");
    } else if (health.status == HealthMonitor::DEGRADED) {
      client.print("[WARN] Degraded");
    } else if (health.status == HealthMonitor::CRITICAL) {
      client.print("[CRIT] Critical");
    } else {
      client.print("Unknown");
    }
    client.print("\r\n");
    
    // WiFi health (unique info: RSSI)
    client.print("WiFi: ");
    if (health.wifi.connected) {
      client.print("Connected ("); client.print(health.wifi.rssi); client.print(" dBm)");
      if (health.wifi.rssi > -50) client.print(" [Excellent]");
      else if (health.wifi.rssi > -70) client.print(" [Good]");
      else if (health.wifi.rssi > -80) client.print(" [Fair]");
      else client.print(" [Weak]");
      client.print("\r\n");
    } else {
      client.print("Disconnected\r\n");
    }
    
    // MQTT health (unique info: connection state and failures)
    client.print("MQTT: ");
    if (health.mqtt.connected) {
      client.print("Connected");
      if (health.mqtt.reconnects > 0) {
        client.print(" ("); client.print(health.mqtt.reconnects); client.print(" reconnects)");
      }
    } else {
      client.print("Disconnected ("); client.print(health.mqtt.failures); client.print(" failures)");
    }
    client.print("\r\n");
    
    client.print("======================================\r\n");
}

void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
  Serial.print("\n Starting Version:");
  Serial.println(versionStr);
  Serial.printf("Reset reason: %d; watchdog reboot count: %u\n",
                static_cast<int>(esp_reset_reason()),
                static_cast<unsigned int>(watchdogRebootCount));
#if defined(ESP8266)
  analogWriteRange(255);
#endif
  pinMode(ONBOARD_LED_PIN, OUTPUT);
  analogWrite(ONBOARD_LED_PIN, 0);
  for (size_t i = 0; i < GPIO_OUTPUT_COUNT; i++) {
    pinMode(GPIO_OUTPUT_PINS[i], OUTPUT);
    gpioOutputBrightnessPercent[i] = gpioBrightnessPercent;
    analogWrite(GPIO_OUTPUT_PINS[i], 0);
  }
  gpioOutputStates[0] = true;
  analogWrite(GPIO_OUTPUT_PINS[0], 255);
  lastGpioPatternUpdate = millis();
  Serial.printf("GPIO pattern chase: D0 (GPIO %u) ON\n",
                static_cast<unsigned int>(GPIO_OUTPUT_PINS[0]));

  // Load persisted config (if any) before creating WiFiManager parameters
  loadConfig();

  // W-Lan Activating
  WiFi.mode(WIFI_STA);
  WiFiManager wifiManager;

  // --- Add custom parameters for MQTT and device prefix ---
  WiFiManagerParameter custom_device_prefix("prefix", "Device Prefix", device_prefix, 16);
  WiFiManagerParameter custom_mqtt_server("server", "MQTT Server", mqtt_server, 40);
  WiFiManagerParameter custom_mqtt_port("port", "MQTT Port", mqtt_port, 6);
  WiFiManagerParameter custom_mqtt_user("muser", "MQTT User", mqtt_user, 32);
  WiFiManagerParameter custom_mqtt_pass("mpass", "MQTT Pass", mqtt_pass, MQTT_PASS_LEN);

  wifiManager.addParameter(&custom_device_prefix);
  wifiManager.addParameter(&custom_mqtt_server);
  wifiManager.addParameter(&custom_mqtt_port);
  wifiManager.addParameter(&custom_mqtt_user);
  wifiManager.addParameter(&custom_mqtt_pass);
  // --- Read updated config from WiFiManager ---
  // Use prefix as part of AP name
  char apName[32];
  snprintf(apName, sizeof(apName), "%s_AccessPoint", device_prefix);

  wifiManager.setConfigPortalTimeout(60); // timeout in seconds (e.g., 60 seconds = 1 minute)
  analogWrite(ONBOARD_LED_PIN, 255);
  onboardLedState = true;
  wifiManager.startConfigPortal(apName);
  analogWrite(ONBOARD_LED_PIN, 0);
  onboardLedState = false;

  if (!wifiManager.autoConnect(apName)) {
    Serial.println("Failed to connect and hit timeout");
    ESP.restart();
  }

  Serial.println("WiFi connected: " + WiFi.localIP().toString());

  // --- Read updated config from WiFiManager ---
  // Read device prefix first and validate
  const char* newPrefix = custom_device_prefix.getValue();
  if (newPrefix != NULL && newPrefix[0] != '\0') {
    strncpy(device_prefix, newPrefix, sizeof(device_prefix) - 1);
    device_prefix[sizeof(device_prefix) - 1] = '\0'; // Ensure null termination
  } else {
    strcpy(device_prefix, DEFAULT_DEVICE_PREFIX); // fallback to default if empty
  }
  
  strcpy(mqtt_server, custom_mqtt_server.getValue());
  strcpy(mqtt_port, custom_mqtt_port.getValue());
  strcpy(mqtt_user, custom_mqtt_user.getValue());
  strcpy(mqtt_pass, custom_mqtt_pass.getValue());

  // Debug output to verify prefix
  Serial.print("Using device_prefix: '");
  Serial.print(device_prefix);
  Serial.println("'");

  // Persist updated configuration
  saveConfig();

  // Use prefix in logger initialisation
  InfoLogger = new EspMultiLogger(Info);
  DebugLogger = new EspMultiLogger(Debug);
  EspMultiLogger::setLogLevel(Debug);
  EspMultiLogger::initLogger();

  // Combine version string and device prefix for logger
  //int lenOfVersionWithPrefix = sizeof(versionStr) + sizeof(device_prefix) + 4; // 4 for " @ "
  char versionWithPrefix[48];
  snprintf(versionWithPrefix, sizeof(versionWithPrefix), "%s%s", versionStr, device_prefix);
  EspMultiLogger::setUserVersionString(versionWithPrefix);

  // OTA setup
  char otaHostname[32];
  snprintf(otaHostname, sizeof(otaHostname), "%s_Generic", device_prefix);
  ArduinoOTA.setHostname(otaHostname);
  // Setup NTP time synchronization
  setupTime();
  // No authentication by default
  // ArduinoOTA.setPassword("admin");

  // Password can be set with it's md5 value as well
  // MD5(admin) = 21232f297a57a5a743894a0e4a801fc3
  // ArduinoOTA.setPasswordHash("21232f297a57a5a743894a0e4a801fc3");

  ArduinoOTA.onStart([]() {
    otaInProgress = true;
    mqttOutageStartMillis = millis();
    mqttClient.disconnect();

    String type;
    if (ArduinoOTA.getCommand() == U_FLASH) {
      type = "sketch";
    } else { // U_FS
      type = "filesystem";
    }

    // NOTE: if updating FS this would be the place to unmount FS using FS.end()
    InfoLogger->println("Start updating " + type);
  });
  ArduinoOTA.onEnd([]() {
    InfoLogger->println("\nEnd");
    otaInProgress = false;
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    InfoLogger->printf("Progress: %u%%\r", (progress / (total / 100)));
  });
  ArduinoOTA.onError([](ota_error_t error) {
    otaInProgress = false;
    mqttOutageStartMillis = millis();

    InfoLogger->printf("Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) {
      InfoLogger->println("Auth Failed");
    } else if (error == OTA_BEGIN_ERROR) {
      InfoLogger->println("Begin Failed");
    } else if (error == OTA_CONNECT_ERROR) {
      InfoLogger->println("Connect Failed");
    } else if (error == OTA_RECEIVE_ERROR) {
      InfoLogger->println("Receive Failed");
    } else if (error == OTA_END_ERROR) {
      InfoLogger->println("End Failed");
    }
  });
  ArduinoOTA.begin();
  // --- MQTT setup with dynamic server/port and client name ---
  char mqttClientName[32];
  snprintf(mqttClientName, sizeof(mqttClientName), "%s_MultiSensor", device_prefix);
  mqttClient.setServer(mqtt_server, atoi(mqtt_port));
  mqttClient.setCallback(handleGpioMqttMessage);
  // Store client name for use in mqttReconnect
  mqttClient.setBufferSize(768); // Includes extended health JSON metrics

  // Set health monitoring topics
  snprintf(MQTT_TOPIC_HEALTH_STATUS, sizeof(MQTT_TOPIC_HEALTH_STATUS), "%s/health/status", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_RSSI, sizeof(MQTT_TOPIC_HEALTH_RSSI), "%s/health/rssi", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_HEAP, sizeof(MQTT_TOPIC_HEALTH_HEAP), "%s/health/heap", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_MIN_HEAP, sizeof(MQTT_TOPIC_HEALTH_MIN_HEAP), "%s/health/min_heap", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_MAX_ALLOC_HEAP, sizeof(MQTT_TOPIC_HEALTH_MAX_ALLOC_HEAP), "%s/health/max_alloc_heap", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_UPTIME, sizeof(MQTT_TOPIC_HEALTH_UPTIME), "%s/health/uptime", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_LOOP_RATE, sizeof(MQTT_TOPIC_HEALTH_LOOP_RATE), "%s/health/loop_iterations_per_second", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_LOOP_AVG_US, sizeof(MQTT_TOPIC_HEALTH_LOOP_AVG_US), "%s/health/loop_average_duration_us", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_LOOP_MAX_US, sizeof(MQTT_TOPIC_HEALTH_LOOP_MAX_US), "%s/health/loop_max_duration_us", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_WIFI, sizeof(MQTT_TOPIC_HEALTH_WIFI), "%s/health/wifi", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_MQTT, sizeof(MQTT_TOPIC_HEALTH_MQTT), "%s/health/mqtt", device_prefix);
  snprintf(MQTT_TOPIC_HEALTH_MQTT_FAILS, sizeof(MQTT_TOPIC_HEALTH_MQTT_FAILS), "%s/health/mqtt_fails", device_prefix);
  snprintf(MQTT_TOPIC_AVAILABILITY, sizeof(MQTT_TOPIC_AVAILABILITY), "%s/availability", device_prefix);

  // Debug: Verify topic initialization
  InfoLogger->print("Health topics initialized with prefix: ");
  InfoLogger->println(device_prefix);
  InfoLogger->print("  Status topic: ");
  InfoLogger->println(MQTT_TOPIC_HEALTH_STATUS);

  // Initialize Health Monitor
  healthMonitor.begin(versionStr);

  InfoLogger->println("Health monitoring initialized");

  EspMultiLogger::setTelnetWelcomeCallback(myTelnetWelcome);

  lastCompletedLoopMillis = millis();
  if (xTaskCreatePinnedToCore(loopWatchdogTask, "loopWatchdog", 3072, NULL, 1, NULL, 0) != pdPASS) {
    Serial.println("Failed to start loop watchdog; restarting ESP");
    ESP.restart();
  }
}

void loop() {
  unsigned long loopStartMicros = micros();
  // Begin Generic loop
  maintainWifiConnection();
  ArduinoOTA.handle();
  if (otaInProgress) {
    portENTER_CRITICAL(&loopWatchdogMux);
    lastCompletedLoopMillis = millis();
    portEXIT_CRITICAL(&loopWatchdogMux);
    return;
  }

  EspMultiLogger::loopLogger();

  maintainWledAudioSyncListener();
  receiveWledAudioSync();
  handleMqttConnection();
  updateGpioPattern();

  // Health monitoring check
  if (healthMonitor.shouldUpdate()) {
    publishHealthMetrics();
  }

  healthMonitor.recordLoopIteration(micros() - loopStartMicros);
  portENTER_CRITICAL(&loopWatchdogMux);
  lastCompletedLoopMillis = millis();
  portEXIT_CRITICAL(&loopWatchdogMux);
  
}

