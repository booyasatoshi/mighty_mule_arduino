/*
  Mighty Mule Driveway Alarm with added Nano 33 IoT (SAMD21) for smart home integration
  SINGLE-BEEP MODE + ALWAYS-ON WEB CONFIG + MQTT + NTP
  Persistent config via FlashStorage_SAMD

  Web (always on port 80):
    GET  /        -> config form
    POST /save    -> save/apply settings
    GET  /status  -> JSON status

  NOTE: No AP/config mode. If you save wrong Wi-Fi creds, you lose access until fixed.

  IMPORTANT DETECTION NOTE:
  Many receivers drive their "buzzer" with a bursty waveform. On the Arduino input
  this can look like rapid LOW/HIGH toggling during one audible beep.
  This sketch intentionally triggers on the FIRST valid falling-edge pulse, then
  applies LOCKOUT to avoid multiple events per chime burst.
*/

#include <SPI.h>
#include <WiFiNINA.h>
#include <WiFiUdp.h>
#include <PubSubClient.h>

#include <FlashStorage_SAMD.h>   // persistent config storage on SAMD boards

// ------------------------- DEFAULTS -------------------------
// These are written to flash on first boot (or if flash config is invalid),
// then edited via the web UI.
static const char* DEFAULT_WIFI_SSID = "Your WiFi SSID";
static const char* DEFAULT_WIFI_PASS = "Your WiFi Password";

static const char* DEFAULT_NTP_SERVER = "pool.ntp.org";

static const char* DEFAULT_MQTT_HOST  = "192.168.1.200";
static const uint16_t DEFAULT_MQTT_PORT = 1883;
static const char* DEFAULT_MQTT_USER  = "driveway_alarm";
static const char* DEFAULT_MQTT_PASS  = "somepassword";
static const char* DEFAULT_MQTT_TOPIC = "driveway/car_event";
static const char* DEFAULT_MQTT_CLIENT_ID = "nano33-driveway-1";

// Input shaping / event suppression:
// - pulseDebounceMs filters out extremely fast edges so ISR isn't flooded
// - lockoutMs suppresses repeat triggers while the chime is still "active"
static const uint16_t DEFAULT_PULSE_DEBOUNCE_MS = 15;
static const uint16_t DEFAULT_LOCKOUT_MS = 8000;

// NTP resync interval (seconds). A minimum of 60s is enforced later.
static const uint16_t DEFAULT_NTP_SYNC_INTERVAL_S = 6 * 3600;

// ------------------------- DEBUG -------------------------
// 0=min, 1=normal (HB + event + wifi/mqtt/ntp), 2=verbose (RAW pin transitions too)
static const uint8_t  DEBUG_LEVEL = 1;
static const uint32_t HB_MS       = 2000;

// ------------------------- CONFIG STRUCT (flash) -------------------------
// Config is stored in flash using FlashStorage_SAMD.
// We include a magic, version, and CRC32 so we can detect corrupted/old config.
static const uint32_t CFG_MAGIC   = 0xDADACAFE;
static const uint16_t CFG_VERSION = 1;

struct Config {
  uint32_t magic;
  uint16_t version;
  uint16_t reserved;

  char wifiSsid[33];
  char wifiPass[65];

  char ntpServer[64];
  uint16_t ntpSyncIntervalS;

  char mqttHost[64];
  uint16_t mqttPort;
  char mqttUser[32];
  char mqttPass[64];
  char mqttTopic[96];
  char mqttClientId[40];

  uint16_t pulseDebounceMs;
  uint16_t lockoutMs;

  uint32_t crc32;
};

FlashStorage(cfg_store, Config);
static Config cfg;

// Runtime knobs (volatile because ISR reads g_pulseDebounceMs)
// These are updated any time config is applied.
static volatile uint16_t g_pulseDebounceMs = DEFAULT_PULSE_DEBOUNCE_MS;
static volatile uint16_t g_lockoutMs       = DEFAULT_LOCKOUT_MS;

// ------------------------- WIFI / MQTT / HTTP -------------------------
// WiFiNINA client used for MQTT and any other outbound TCP.
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

// Always-on HTTP server (no AP mode) so you can configure from your LAN.
WiFiServer httpServer(80);                // fixed port 80 (reliable on WiFiNINA)

static const uint16_t WIFI_CONNECT_TIMEOUT_MS = 15000;
static const uint16_t WIFI_RETRY_DELAY_MS     = 1500;
static const uint32_t MQTT_RETRY_MS           = 2000;

// ------------------------- NTP -------------------------
WiFiUDP udp;
static const uint16_t NTP_PORT_LOCAL = 2390;
static const uint16_t NTP_PORT_REMOTE = 123;
static uint32_t lastNtpAttemptMs = 0;
static uint32_t lastNtpSyncMs = 0;

// Time base:
// baseEpoch/baseMillis let us build a "current epoch" using millis() after sync.
static bool timeSynced = false;
static uint32_t baseEpoch = 0;
static uint32_t baseMillis = 0;

// ------------------------- INPUT -------------------------
// D2 is driven by the PC817 output transistor (active LOW when opto conducts)
static const uint8_t CHIME_PIN = 2;

// ISR pulse capture (single-beep mode: any pulse can be the "first pulse")
volatile uint32_t isrLastPulseMs = 0;
volatile bool     isrPulseFlag   = false;
volatile uint32_t isrPulseMs     = 0;
volatile uint32_t isrPulseSeq    = 0;

// Event lockout state: until this time, ignore pulses (suppresses repeats)
static uint32_t lockoutUntilMs = 0;

// ------------------------- CRC32 -------------------------
// Used to validate that flash config isn't corrupt.
static uint32_t crc32_update(uint32_t crc, uint8_t data) {
  crc ^= data;
  for (int i = 0; i < 8; i++) crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320UL : (crc >> 1);
  return crc;
}
static uint32_t crc32_compute(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < len; i++) crc = crc32_update(crc, data[i]);
  return ~crc;
}
static uint32_t configCrc(const Config& c) {
  const uint8_t* p = (const uint8_t*)&c;
  size_t len = sizeof(Config) - sizeof(uint32_t);
  return crc32_compute(p, len);
}

// ------------------------- helpers -------------------------
// Safe bounded copy into fixed-size char arrays.
static void safeCopy(char* dst, size_t dstSize, const char* src) {
  if (!dst || dstSize == 0) return;
  if (!src) { dst[0] = 0; return; }
  strncpy(dst, src, dstSize - 1);
  dst[dstSize - 1] = 0;
}

// Populate defaults and compute CRC.
static void loadDefaults(Config& c) {
  memset(&c, 0, sizeof(c));
  c.magic = CFG_MAGIC;
  c.version = CFG_VERSION;

  safeCopy(c.wifiSsid, sizeof(c.wifiSsid), DEFAULT_WIFI_SSID);
  safeCopy(c.wifiPass, sizeof(c.wifiPass), DEFAULT_WIFI_PASS);

  safeCopy(c.ntpServer, sizeof(c.ntpServer), DEFAULT_NTP_SERVER);
  c.ntpSyncIntervalS = DEFAULT_NTP_SYNC_INTERVAL_S;

  safeCopy(c.mqttHost, sizeof(c.mqttHost), DEFAULT_MQTT_HOST);
  c.mqttPort = DEFAULT_MQTT_PORT;
  safeCopy(c.mqttUser, sizeof(c.mqttUser), DEFAULT_MQTT_USER);
  safeCopy(c.mqttPass, sizeof(c.mqttPass), DEFAULT_MQTT_PASS);
  safeCopy(c.mqttTopic, sizeof(c.mqttTopic), DEFAULT_MQTT_TOPIC);
  safeCopy(c.mqttClientId, sizeof(c.mqttClientId), DEFAULT_MQTT_CLIENT_ID);

  c.pulseDebounceMs = DEFAULT_PULSE_DEBOUNCE_MS;
  c.lockoutMs = DEFAULT_LOCKOUT_MS;

  c.crc32 = configCrc(c);
}

static bool validateConfig(const Config& c) {
  if (c.magic != CFG_MAGIC) return false;
  if (c.version != CFG_VERSION) return false;
  return (configCrc(c) == c.crc32);
}

// Persist config to flash (includes CRC update).
static void saveConfig(Config& c) {
  c.magic = CFG_MAGIC;
  c.version = CFG_VERSION;
  c.crc32 = configCrc(c);
  cfg_store.write(c);
}

// Apply config values to runtime globals and MQTT client.
static void applyConfigRuntime() {
  g_pulseDebounceMs = cfg.pulseDebounceMs;
  g_lockoutMs       = cfg.lockoutMs;
  mqttClient.setServer(cfg.mqttHost, cfg.mqttPort);
}

// ------------------------- WIFI -------------------------
static void printWifiStatus() {
  Serial.print("[WIFI] status=");
  Serial.print(WiFi.status());
  Serial.print(" ip=");
  Serial.print(WiFi.localIP());
  Serial.print(" rssi=");
  Serial.print(WiFi.RSSI());
  Serial.println(" dBm");
}

static bool wifiEnsureConnected() {
  if (WiFi.status() == WL_CONNECTED) return true;

  if (DEBUG_LEVEL >= 1) {
    Serial.print("[WIFI] Connecting: ");
    Serial.println(cfg.wifiSsid);
  }

  WiFi.begin(cfg.wifiSsid, cfg.wifiPass);

  uint32_t start = millis();
  while (millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
    if (WiFi.status() == WL_CONNECTED) {
      if (DEBUG_LEVEL >= 1) {
        Serial.println("[WIFI] OK");
        printWifiStatus();
      }
      return true;
    }
    delay(250);
  }

  if (DEBUG_LEVEL >= 1) Serial.println("[WIFI] connect timeout.");
  return false;
}

// ------------------------- MQTT -------------------------
static uint32_t lastMqttAttemptMs = 0;

// MQTT connect loop with simple backoff.
static bool mqttEnsureConnected() {
  if (mqttClient.connected()) return true;
  if (WiFi.status() != WL_CONNECTED) return false;

  uint32_t now = millis();
  if (now - lastMqttAttemptMs < MQTT_RETRY_MS) return false;
  lastMqttAttemptMs = now;

  if (DEBUG_LEVEL >= 1) {
    Serial.print("[MQTT] Connecting ");
    Serial.print(cfg.mqttHost);
    Serial.print(":");
    Serial.println(cfg.mqttPort);
  }

  bool ok = mqttClient.connect(cfg.mqttClientId, cfg.mqttUser, cfg.mqttPass);

  if (DEBUG_LEVEL >= 1) {
    if (ok) Serial.println("[MQTT] OK");
    else {
      Serial.print("[MQTT] connect failed state=");
      Serial.println(mqttClient.state());
    }
  }
  return ok;
}

// ------------------------- NTP -------------------------
// Return current epoch seconds (0 if not synced yet).
static uint32_t currentEpoch() {
  if (!timeSynced) return 0;
  return baseEpoch + ((millis() - baseMillis) / 1000UL);
}

static bool ntpSyncOnce() {
  if (WiFi.status() != WL_CONNECTED) return false;

  IPAddress ntpIP;
  if (!WiFi.hostByName(cfg.ntpServer, ntpIP)) {
    if (DEBUG_LEVEL >= 1) {
      Serial.print("[NTP] DNS failed for ");
      Serial.println(cfg.ntpServer);
    }
    return false;
  }

  uint8_t packet[48];
  memset(packet, 0, sizeof(packet));
  packet[0] = 0b11100011;

  udp.begin(NTP_PORT_LOCAL);
  udp.beginPacket(ntpIP, NTP_PORT_REMOTE);
  udp.write(packet, sizeof(packet));
  udp.endPacket();

  uint32_t start = millis();
  while (millis() - start < 1500) {
    int len = udp.parsePacket();
    if (len >= 48) {
      uint8_t buf[48];
      udp.read(buf, 48);

      uint32_t secs1900 =
        ((uint32_t)buf[40] << 24) |
        ((uint32_t)buf[41] << 16) |
        ((uint32_t)buf[42] << 8)  |
        ((uint32_t)buf[43]);

      const uint32_t seventyYears = 2208988800UL;
      if (secs1900 > seventyYears) {
        baseEpoch = secs1900 - seventyYears;
        baseMillis = millis();
        timeSynced = true;
        lastNtpSyncMs = millis();
        if (DEBUG_LEVEL >= 1) {
          Serial.print("[NTP] synced epoch=");
          Serial.println(baseEpoch);
        }
        return true;
      }
      break;
    }
    delay(10);
  }

  if (DEBUG_LEVEL >= 1) Serial.println("[NTP] no response");
  return false;
}

// Periodic resync: tries quickly until first sync, then every interval.
static void ntpMaybeResync() {
  if (WiFi.status() != WL_CONNECTED) return;

  uint32_t now = millis();
  uint32_t intervalMs = (uint32_t)cfg.ntpSyncIntervalS * 1000UL;
  if (intervalMs < 60000UL) intervalMs = 60000UL;

  if (!timeSynced) {
    if (now - lastNtpAttemptMs > 5000) {
      lastNtpAttemptMs = now;
      ntpSyncOnce();
    }
    return;
  }

  if (now - lastNtpSyncMs >= intervalMs) {
    lastNtpAttemptMs = now;
    ntpSyncOnce();
  }
}

// ------------------------- EVENT PUBLISH -------------------------
// Publish JSON to MQTT. If NTP isn't synced yet, "ts" will be 0.
static void mqttPublishCarEvent(uint32_t eventMs) {
  if (!mqttEnsureConnected()) {
    if (DEBUG_LEVEL >= 1) Serial.println("[MQTT] publish skipped (not connected)");
    return;
  }

  uint32_t ts = currentEpoch(); // 0 if not synced yet
  int rssi = (WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0;

  char payload[160];
  snprintf(payload, sizeof(payload),
           "{\"event\":\"car\",\"ts\":%lu,\"uptime_ms\":%lu,\"rssi\":%d}",
           (unsigned long)ts,
           (unsigned long)eventMs,
           rssi);

  bool ok = mqttClient.publish(cfg.mqttTopic, payload, false);

  if (DEBUG_LEVEL >= 1) {
    Serial.print("[MQTT] publish ");
    Serial.print(ok ? "OK " : "FAIL ");
    Serial.print(cfg.mqttTopic);
    Serial.print(" ");
    Serial.println(payload);
  }
}

static void onCarEvent(uint32_t tMs) {
  if (DEBUG_LEVEL >= 1) {
    Serial.print("[EVENT] Car detected @");
    Serial.print(tMs);
    Serial.println(" ms.");
  }
  mqttPublishCarEvent(tMs);
}

// ------------------------- ISR -------------------------
// Interrupt on D2 falling edge (active LOW).
// Debounce time is read from volatile g_pulseDebounceMs (updated via web UI).
void onPulseISR() {
  uint32_t now = millis();
  uint16_t deb = g_pulseDebounceMs;
  if ((uint32_t)(now - isrLastPulseMs) < deb) return;

  isrLastPulseMs = now;
  isrPulseMs = now;
  isrPulseFlag = true;
  isrPulseSeq++;
}

// ------------------------- LOCKOUT -------------------------
// Returns true if we're currently in lockout (ignoring chime bursts).
static bool inLockout(uint32_t now) {
  if (lockoutUntilMs == 0) return false;
  if ((int32_t)(lockoutUntilMs - now) > 0) return true;
  lockoutUntilMs = 0;
  return false;
}

// ------------------------- HTTP helpers -------------------------
static int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
  if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
  return -1;
}
static String urlDecode(const String& s) {
  String out; out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '+') out += ' ';
    else if (c == '%' && i + 2 < s.length()) {
      int hi = hexVal(s[i + 1]);
      int lo = hexVal(s[i + 2]);
      if (hi >= 0 && lo >= 0) { out += (char)((hi << 4) | lo); i += 2; }
      else out += c;
    } else out += c;
  }
  return out;
}
static String getFormValue(const String& body, const char* key) {
  String k = String(key) + "=";
  int start = body.indexOf(k);
  if (start < 0) return "";
  start += k.length();
  int end = body.indexOf('&', start);
  if (end < 0) end = body.length();
  return urlDecode(body.substring(start, end));
}
static void httpSend(WiFiClient& c, const char* status, const char* contentType, const String& body) {
  c.print("HTTP/1.1 "); c.println(status);
  c.println("Connection: close");
  c.print("Content-Type: "); c.println(contentType);
  c.print("Content-Length: "); c.println(body.length());
  c.println();
  c.print(body);
}
static String htmlEscape(const char* s) {
  String out;
  if (!s) return out;
  for (const char* p = s; *p; p++) {
    switch (*p) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default: out += *p; break;
    }
  }
  return out;
}

// ------------------------- HTTP handlers -------------------------
static void handleRoot(WiFiClient& c) {
  uint32_t ts = currentEpoch();

  String body; body.reserve(2400);
  body += "<!doctype html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
  body += "<title>Driveway Alarm Config</title></head><body style='font-family:Arial;max-width:900px;margin:20px;'>";
  body += "<h2>Driveway Alarm Config</h2>";
  body += "<p><b>IP:</b> " + WiFi.localIP().toString();
  body += " &nbsp; <b>RSSI:</b> " + String(WiFi.RSSI()) + " dBm";
  body += " &nbsp; <b>Epoch:</b> " + String(ts) + (timeSynced ? " (synced)" : " (NOT synced)");
  body += "</p>";

  body += "<form method='POST' action='/save'>";

  body += "<h3>Wi-Fi</h3>";
  body += "SSID<br><input name='wifi_ssid' style='width:100%' value='" + htmlEscape(cfg.wifiSsid) + "'><br><br>";
  body += "Password<br><input name='wifi_pass' type='password' style='width:100%' value='" + htmlEscape(cfg.wifiPass) + "'><br><br>";

  body += "<h3>Time (NTP)</h3>";
  body += "NTP server<br><input name='ntp_server' style='width:100%' value='" + htmlEscape(cfg.ntpServer) + "'><br><br>";
  body += "Resync interval (seconds)<br><input name='ntp_interval' style='width:100%' value='" + String(cfg.ntpSyncIntervalS) + "'><br><br>";

  body += "<h3>MQTT</h3>";
  body += "Host<br><input name='mqtt_host' style='width:100%' value='" + htmlEscape(cfg.mqttHost) + "'><br><br>";
  body += "Port<br><input name='mqtt_port' style='width:100%' value='" + String(cfg.mqttPort) + "'><br><br>";
  body += "Username<br><input name='mqtt_user' style='width:100%' value='" + htmlEscape(cfg.mqttUser) + "'><br><br>";
  body += "Password<br><input name='mqtt_pass' type='password' style='width:100%' value='" + htmlEscape(cfg.mqttPass) + "'><br><br>";
  body += "Topic<br><input name='mqtt_topic' style='width:100%' value='" + htmlEscape(cfg.mqttTopic) + "'><br><br>";
  body += "Client ID<br><input name='mqtt_client_id' style='width:100%' value='" + htmlEscape(cfg.mqttClientId) + "'><br><br>";

  body += "<h3>Detection</h3>";
  body += "Pulse debounce (ms)<br><input name='pulse_debounce' style='width:100%' value='" + String(cfg.pulseDebounceMs) + "'><br><br>";
  body += "Lockout (ms)<br><input name='lockout_ms' style='width:100%' value='" + String(cfg.lockoutMs) + "'><br><br>";

  body += "<button type='submit' style='font-size:18px;padding:10px 16px;'>Save & Apply</button>";
  body += "</form>";

  body += "<p style='margin-top:20px;'><a href='/status'>/status</a></p>";
  body += "</body></html>";

  httpSend(c, "200 OK", "text/html; charset=utf-8", body);
}

static void handleStatus(WiFiClient& c) {
  String body; body.reserve(700);
  uint32_t ts = currentEpoch();

  body += "{";
  body += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  body += "\"wifi_status\":" + String(WiFi.status()) + ",";
  body += "\"rssi\":" + String(WiFi.RSSI()) + ",";
  body += "\"mqtt_connected\":" + String(mqttClient.connected() ? "true" : "false") + ",";
  body += "\"epoch\":" + String(ts) + ",";
  body += "\"time_synced\":" + String(timeSynced ? "true" : "false") + ",";
  body += "\"uptime_ms\":" + String(millis()) + ",";
  body += "\"lockout\":" + String(inLockout(millis()) ? "true" : "false");
  body += "}";

  httpSend(c, "200 OK", "application/json", body);
}

static void handleSave(WiFiClient& c, const String& body) {
  String v;

  v = getFormValue(body, "wifi_ssid");      if (v.length()) safeCopy(cfg.wifiSsid, sizeof(cfg.wifiSsid), v.c_str());
  v = getFormValue(body, "wifi_pass");      if (v.length()) safeCopy(cfg.wifiPass, sizeof(cfg.wifiPass), v.c_str());

  v = getFormValue(body, "ntp_server");     if (v.length()) safeCopy(cfg.ntpServer, sizeof(cfg.ntpServer), v.c_str());
  v = getFormValue(body, "ntp_interval");   if (v.length()) cfg.ntpSyncIntervalS = (uint16_t)constrain(v.toInt(), 60, 86400);

  v = getFormValue(body, "mqtt_host");      if (v.length()) safeCopy(cfg.mqttHost, sizeof(cfg.mqttHost), v.c_str());
  v = getFormValue(body, "mqtt_port");      if (v.length()) cfg.mqttPort = (uint16_t)constrain(v.toInt(), 1, 65535);
  v = getFormValue(body, "mqtt_user");      if (v.length()) safeCopy(cfg.mqttUser, sizeof(cfg.mqttUser), v.c_str());
  v = getFormValue(body, "mqtt_pass");      if (v.length()) safeCopy(cfg.mqttPass, sizeof(cfg.mqttPass), v.c_str());
  v = getFormValue(body, "mqtt_topic");     if (v.length()) safeCopy(cfg.mqttTopic, sizeof(cfg.mqttTopic), v.c_str());
  v = getFormValue(body, "mqtt_client_id"); if (v.length()) safeCopy(cfg.mqttClientId, sizeof(cfg.mqttClientId), v.c_str());

  v = getFormValue(body, "pulse_debounce"); if (v.length()) cfg.pulseDebounceMs = (uint16_t)constrain(v.toInt(), 1, 500);
  v = getFormValue(body, "lockout_ms");     if (v.length()) cfg.lockoutMs = (uint16_t)constrain(v.toInt(), 0, 60000);

  // Save to flash and apply to runtime.
  saveConfig(cfg);
  applyConfigRuntime();

  // Force reconnect so changes take effect immediately.
  mqttClient.disconnect();
  WiFi.disconnect();
  delay(200);
  wifiEnsureConnected();
  mqttEnsureConnected();

  // Force NTP to resync on new settings.
  timeSynced = false;
  lastNtpAttemptMs = 0;

  String resp;
  resp.reserve(900);
  resp += "<!doctype html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
  resp += "<title>Saved</title></head><body style='font-family:Arial;max-width:900px;margin:20px;'>";
  resp += "<h2>Saved</h2>";
  resp += "<p>Settings saved to flash and applied.</p>";
  resp += "<p><a href='/'>Back</a> &nbsp; <a href='/status'>Status</a></p>";
  resp += "<p><b>IP:</b> " + WiFi.localIP().toString() + "</p>";
  resp += "</body></html>";

  httpSend(c, "200 OK", "text/html; charset=utf-8", resp);
}

// Tiny HTTP parser/dispatcher (good enough for LAN config UI)
static void handleHttpOnce() {
  WiFiClient c = httpServer.available();
  if (!c) return;

  String reqLine = c.readStringUntil('\n');
  reqLine.trim();
  if (!reqLine.length()) { c.stop(); return; }

  int contentLength = 0;
  String method, path;

  int sp1 = reqLine.indexOf(' ');
  int sp2 = reqLine.indexOf(' ', sp1 + 1);
  if (sp1 > 0 && sp2 > sp1) {
    method = reqLine.substring(0, sp1);
    path = reqLine.substring(sp1 + 1, sp2);
  }

  while (c.connected()) {
    String h = c.readStringUntil('\n');
    if (h == "\r" || h.length() == 0) break;
    h.trim();
    if (h.startsWith("Content-Length:")) contentLength = h.substring(strlen("Content-Length:")).toInt();
  }

  if (method == "GET") {
    if (path == "/" || path.startsWith("/?")) handleRoot(c);
    else if (path.startsWith("/status")) handleStatus(c);
    else httpSend(c, "404 Not Found", "text/plain", "Not found\n");
    c.stop();
    return;
  }

  if (method == "POST") {
    String body;
    if (contentLength > 0) {
      body.reserve((size_t)contentLength + 8);
      uint32_t start = millis();
      while ((int)body.length() < contentLength && millis() - start < 2000) {
        while (c.available() && (int)body.length() < contentLength) body += (char)c.read();
        delay(1);
      }
    }
    if (path == "/save") handleSave(c, body);
    else httpSend(c, "404 Not Found", "text/plain", "Not found\n");
    c.stop();
    return;
  }

  httpSend(c, "405 Method Not Allowed", "text/plain", "Method not allowed\n");
  c.stop();
}

// ------------------------- DEBUG heartbeat/raw -------------------------
static bool lastRaw = false;
static uint32_t lastHb = 0;

static void debugRawAndHeartbeat() {
  if (DEBUG_LEVEL >= 2) {
    bool rawNow = (digitalRead(CHIME_PIN) == LOW);
    if (rawNow != lastRaw) {
      lastRaw = rawNow;
      Serial.print("[RAW] CHIME_PIN=");
      Serial.print(rawNow ? "ACTIVE(LOW)" : "IDLE(HIGH)");
      Serial.print(" ms=");
      Serial.println(millis());
    }
  }

  uint32_t now = millis();
  if (DEBUG_LEVEL >= 1 && now - lastHb >= HB_MS) {
    lastHb = now;
    Serial.print("[HB] wifi=");
    Serial.print(WiFi.status() == WL_CONNECTED ? "OK" : "DOWN");
    Serial.print(" mqtt=");
    Serial.print(mqttClient.connected() ? "OK" : "DOWN");
    Serial.print(" epoch=");
    Serial.print(currentEpoch());
    Serial.print(timeSynced ? " synced" : " nosync");
    Serial.print(" lockout=");
    Serial.println(inLockout(now) ? "ON" : "OFF");
  }
}

// ---------------------------- SETUP ---------------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  Serial.println();
  Serial.println("=== Driveway Alarm: SINGLE-BEEP + WEB CONFIG + MQTT + NTP ===");

  // FlashStorage_SAMD read usage for SAMD:
  //   cfg_store.read(outStruct);
  // (Not cfg_store.read() returning a value.)
  Config saved;
  cfg_store.read(saved);

  if (!validateConfig(saved)) {
    if (DEBUG_LEVEL >= 1) Serial.println("[CFG] No valid saved config. Using defaults.");
    loadDefaults(cfg);
    saveConfig(cfg);
  } else {
    cfg = saved;
    if (DEBUG_LEVEL >= 1) Serial.println("[CFG] Loaded config from flash.");
  }

  // D2 is pulled up internally; we ALSO recommend an external 10k pull-up to 3.3V
  // for extra stability when using an optocoupler.
  pinMode(CHIME_PIN, INPUT_PULLUP);

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("[ERROR] WiFi module not found (NINA).");
  } else if (DEBUG_LEVEL >= 1) {
    Serial.print("[WIFI] WiFiNINA firmware: ");
    Serial.println(WiFi.firmwareVersion());
  }

  applyConfigRuntime();

  wifiEnsureConnected();
  mqttEnsureConnected();

  httpServer.begin();
  Serial.println("[HTTP] Listening on port 80");
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[HTTP] Open http://");
    Serial.print(WiFi.localIP());
    Serial.println("/");
  }

  lastNtpAttemptMs = 0;
  timeSynced = false;

  // Interrupt on falling edge because PC817 output pulls D2 LOW during chime activity.
  attachInterrupt(digitalPinToInterrupt(CHIME_PIN), onPulseISR, FALLING);

  lockoutUntilMs = 0;
  Serial.println("[BOOT] Ready.");
}

// ----------------------------- LOOP ----------------------------
void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    wifiEnsureConnected();
    delay(WIFI_RETRY_DELAY_MS);
  }

  // Always-on config UI
  handleHttpOnce();

  // Keep MQTT alive
  if (!mqttClient.connected()) mqttEnsureConnected();
  mqttClient.loop();

  // Timekeeping
  ntpMaybeResync();

  // Debug output
  debugRawAndHeartbeat();

  // Consume ISR flag (single event per loop iteration)
  bool havePulse = false;
  uint32_t pulseMs = 0;

  noInterrupts();
  if (isrPulseFlag) {
    isrPulseFlag = false;
    pulseMs = isrPulseMs;
    havePulse = true;
  }
  interrupts();

  // Single-beep mode:
  // - The first valid pulse triggers a car event
  // - Lockout suppresses subsequent pulses in the same chime burst
  if (havePulse) {
    if (inLockout(pulseMs)) {
      if (DEBUG_LEVEL >= 1) Serial.println("[INFO] Pulse ignored (lockout).");
    } else {
      onCarEvent(pulseMs);
      lockoutUntilMs = pulseMs + (uint32_t)g_lockoutMs;
    }
  }

  delay(1);
}
