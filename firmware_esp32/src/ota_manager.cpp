#include "ota_manager.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <WiFi.h>
#include <string.h>

#ifdef ESP32
#include <esp_ota_ops.h>
#endif

// Load private credentials from gitignored ota_secrets.h when present;
// otherwise fall back to safe repository defaults so CI/fresh clones build cleanly.
#if defined(__has_include) && __has_include("ota_secrets.h")
#include "ota_secrets.h"
#else
struct WifiProfile {
  const char* ssid;
  const char* pass;
};

#ifndef OTA_WIFI_SSID
#define OTA_WIFI_SSID "RobotHarvester_AP"
#endif

#ifndef OTA_WIFI_PASS
#define OTA_WIFI_PASS "harvester2026"
#endif

#ifndef OTA_HOSTNAME
#define OTA_HOSTNAME "esp32-harvester"
#endif

static constexpr WifiProfile OTA_WIFI_PROFILES[] = {
    {OTA_WIFI_SSID, OTA_WIFI_PASS},
};
static constexpr uint16_t    OTA_PORT               = 3232;
static constexpr const char* OTA_PASSWORD           = "";
static constexpr bool        OTA_ENABLE_AP_FALLBACK = true;
static constexpr const char* OTA_AP_SSID            = "ESP32-Harvester-OTA";
static constexpr const char* OTA_AP_PASS            = "harvester2026";
#endif

namespace {

constexpr size_t   kProfileCount          = sizeof(OTA_WIFI_PROFILES) / sizeof(OTA_WIFI_PROFILES[0]);
constexpr uint32_t kStaAttemptTimeoutMs   = 8000UL;
constexpr uint32_t kStaRetryCooldownMs    = 5000UL;
constexpr uint32_t kApBackgroundRetryMs   = 30000UL;
constexpr uint32_t kOtaValidConfirmMs     = 5000UL;

enum class NetPhase : uint8_t {
  IDLE_OFF = 0,
  STA_TRYING,
  STA_CONNECTED,
  AP_FALLBACK
};

OtaStartCallback g_onOtaStart = nullptr;

NetPhase g_phase               = NetPhase::IDLE_OFF;
size_t   g_nextProfileIdx      = 0;
int8_t   g_activeProfileIdx    = -1;
size_t   g_failedSinceApCount  = 0;

uint32_t g_bootMs              = 0;
uint32_t g_attemptStartMs      = 0;
uint32_t g_lastRetryMs         = 0;
uint32_t g_lastBgStaAttemptMs  = 0;

bool     g_otaInitialized      = false;
bool     g_otaUpdating         = false;
bool     g_apActive            = false;
bool     g_matchActiveCached   = false;
bool     g_appMarkedValid      = false;
bool     g_authEnabled         = false;

EspNetStatusPayload g_lastReported{};
bool                g_hasLastReported = false;

size_t countValidProfiles() {
  size_t count = 0;
  for (size_t i = 0; i < kProfileCount; ++i) {
    if (OTA_WIFI_PROFILES[i].ssid != nullptr && strlen(OTA_WIFI_PROFILES[i].ssid) > 0) {
      ++count;
    }
  }
  return count;
}

int findNextValidProfile(size_t startIdx) {
  if (kProfileCount == 0) {
    return -1;
  }
  for (size_t step = 0; step < kProfileCount; ++step) {
    const size_t idx = (startIdx + step) % kProfileCount;
    if (OTA_WIFI_PROFILES[idx].ssid != nullptr && strlen(OTA_WIFI_PROFILES[idx].ssid) > 0) {
      return static_cast<int>(idx);
    }
  }
  return -1;
}

void ensureArduinoOtaStarted() {
  if (g_otaInitialized) {
    return;
  }
  ArduinoOTA.begin();
  g_otaInitialized = true;
  Serial.printf("[OTA] ArduinoOTA ready (host=%s.local, port=%u, auth=%s)\n",
                OTA_HOSTNAME,
                static_cast<unsigned>(OTA_PORT),
                g_authEnabled ? "ON" : "OFF");
}

void stopApIfActive() {
  if (!g_apActive) {
    return;
  }
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  g_apActive = false;
  if (g_phase == NetPhase::AP_FALLBACK) {
    g_phase              = NetPhase::IDLE_OFF;
    g_failedSinceApCount = 0;
  }
  Serial.println(F("[OTA] SoftAP rescue stopped."));
}

void startNextStaAttempt(uint32_t nowMs, bool keepAp) {
  const int idx = findNextValidProfile(g_nextProfileIdx);
  if (idx < 0) {
    return;
  }
  g_activeProfileIdx = static_cast<int8_t>(idx);
  g_nextProfileIdx   = (static_cast<size_t>(idx) + 1U) % kProfileCount;
  g_attemptStartMs   = nowMs;
  g_lastRetryMs      = nowMs;

  if (keepAp) {
    WiFi.mode(WIFI_AP_STA);
    g_lastBgStaAttemptMs = nowMs;
  } else {
    WiFi.mode(WIFI_STA);
    g_phase = NetPhase::STA_TRYING;
  }

  const WifiProfile& prof = OTA_WIFI_PROFILES[idx];
  WiFi.disconnect(false, false);
  WiFi.begin(prof.ssid, prof.pass);
  Serial.printf("[OTA] Connecting Wi-Fi profile #%d: %s\n", idx, prof.ssid);
}

void enterApFallback(uint32_t nowMs) {
  if (!OTA_ENABLE_AP_FALLBACK || g_apActive) {
    return;
  }
  WiFi.mode(WIFI_AP_STA);
  const bool ok = WiFi.softAP(OTA_AP_SSID, OTA_AP_PASS);
  if (ok) {
    g_apActive           = true;
    g_phase              = NetPhase::AP_FALLBACK;
    g_activeProfileIdx   = -1;
    g_lastBgStaAttemptMs = nowMs;
    WiFi.setSleep(false);
    ensureArduinoOtaStarted();
    const IPAddress apIp = WiFi.softAPIP();
    Serial.printf("[OTA] SoftAP rescue active: SSID=%s IP=%s\n",
                  OTA_AP_SSID,
                  apIp.toString().c_str());
  }
}

void copyIpToBytes(const IPAddress& ip, uint8_t out[4]) {
  out[0] = ip[0];
  out[1] = ip[1];
  out[2] = ip[2];
  out[3] = ip[3];
}

bool netStatusEquals(const EspNetStatusPayload& a, const EspNetStatusPayload& b) {
  return a.wifi_state == b.wifi_state &&
         a.ota_flags == b.ota_flags &&
         a.ip_v4[0] == b.ip_v4[0] &&
         a.ip_v4[1] == b.ip_v4[1] &&
         a.ip_v4[2] == b.ip_v4[2] &&
         a.ip_v4[3] == b.ip_v4[3] &&
         a.wifi_profile_idx == b.wifi_profile_idx &&
         a.ota_port == b.ota_port;
}

void confirmOtaImageIfStable(uint32_t nowMs) {
  if (g_appMarkedValid) {
    return;
  }
  if (nowMs - g_bootMs < kOtaValidConfirmMs) {
    return;
  }
  g_appMarkedValid = true;
#ifdef ESP32
  const esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
  if (err == ESP_OK) {
    Serial.println(F("[OTA] Firmware confirmed valid (rollback cancelled)."));
  }
#endif
}

}  // namespace

void otaManagerInit(OtaStartCallback onOtaStart) {
  g_onOtaStart     = onOtaStart;
  g_bootMs         = millis();
  g_authEnabled    = (OTA_PASSWORD != nullptr && strlen(OTA_PASSWORD) > 0);
  g_otaInitialized = false;
  g_otaUpdating    = false;
  g_apActive       = false;
  g_appMarkedValid = false;
  g_failedSinceApCount = 0;

  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setHostname(OTA_HOSTNAME);
  WiFi.mode(WIFI_STA);

  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPort(OTA_PORT);
  ArduinoOTA.setMdnsEnabled(true);
  if (g_authEnabled) {
    ArduinoOTA.setPassword(OTA_PASSWORD);
  }

  ArduinoOTA.onStart([]() {
    if (g_matchActiveCached) {
      Update.abort();
      if (g_otaInitialized) {
        ArduinoOTA.end();
        g_otaInitialized = false;
      }
      return;
    }
    g_otaUpdating = true;
    if (g_onOtaStart != nullptr) {
      g_onOtaStart();
    }
    Serial.println(F("[OTA] Update started..."));
  });

  ArduinoOTA.onEnd([]() {
    g_otaUpdating = false;
    Serial.println(F("[OTA] Update finished. Rebooting..."));
  });

  ArduinoOTA.onError([](ota_error_t error) {
    g_otaUpdating = false;
    Serial.printf("[OTA] Error[%u]\n", static_cast<unsigned>(error));
  });

  if (countValidProfiles() > 0) {
    startNextStaAttempt(g_bootMs, false);
  } else {
    g_phase = NetPhase::IDLE_OFF;
    if (OTA_ENABLE_AP_FALLBACK) {
      enterApFallback(g_bootMs);
    }
  }
}

bool otaManagerUpdate(uint32_t nowMs, bool matchActive) {
  confirmOtaImageIfStable(nowMs);

  const bool matchJustLocked = (matchActive && !g_matchActiveCached);
  g_matchActiveCached = matchActive;

  if (matchActive) {
    // Hard-lock OTA and disable SoftAP rescue immediately when match starts.
    if (matchJustLocked) {
      g_otaUpdating = false;
      if (g_otaInitialized) {
        ArduinoOTA.end();
        g_otaInitialized = false;
      }
      stopApIfActive();
    }
    const EspNetStatusPayload cur = otaManagerGetNetStatus(true);
    const bool changed = (!g_hasLastReported || !netStatusEquals(cur, g_lastReported));
    g_lastReported    = cur;
    g_hasLastReported = true;
    return changed;
  }

  const bool staConnected = (WiFi.status() == WL_CONNECTED);

  if (staConnected) {
    if (g_phase != NetPhase::STA_CONNECTED) {
      g_phase              = NetPhase::STA_CONNECTED;
      g_failedSinceApCount = 0;
      stopApIfActive();
      WiFi.setSleep(false);
      Serial.printf("[OTA] WiFi OK: profile #%d IP=%s RSSI=%ddBm\n",
                    static_cast<int>(g_activeProfileIdx),
                    WiFi.localIP().toString().c_str(),
                    static_cast<int>(WiFi.RSSI()));
    }
    ensureArduinoOtaStarted();
    ArduinoOTA.handle();
  } else {
    // STA is not connected right now.
    if (g_phase == NetPhase::STA_CONNECTED) {
      Serial.println(F("[OTA] WiFi disconnected. Rotating profiles..."));
      g_phase              = NetPhase::IDLE_OFF;
      g_lastRetryMs        = nowMs;
      g_failedSinceApCount = 0;
    }

    const size_t validCount = countValidProfiles();

    if (g_phase == NetPhase::AP_FALLBACK) {
      // Serve OTA over SoftAP rescue while periodically retrying STA in background.
      ensureArduinoOtaStarted();
      ArduinoOTA.handle();
      if (validCount > 0 && (nowMs - g_lastBgStaAttemptMs >= kApBackgroundRetryMs)) {
        startNextStaAttempt(nowMs, true);
      }
    } else if (g_phase == NetPhase::STA_TRYING) {
      if (nowMs - g_attemptStartMs >= kStaAttemptTimeoutMs) {
        ++g_failedSinceApCount;
        if (validCount > 0 && g_failedSinceApCount >= validCount && OTA_ENABLE_AP_FALLBACK) {
          enterApFallback(nowMs);
        } else {
          g_phase       = NetPhase::IDLE_OFF;
          g_lastRetryMs = nowMs;
        }
      }
    } else {
      // IDLE_OFF: start next STA attempt after short cooldown, or enter SoftAP if none configured.
      if (validCount == 0) {
        if (OTA_ENABLE_AP_FALLBACK) {
          enterApFallback(nowMs);
        }
      } else if (nowMs - g_lastRetryMs >= kStaRetryCooldownMs) {
        startNextStaAttempt(nowMs, false);
      }
    }
  }

  const EspNetStatusPayload cur = otaManagerGetNetStatus(false);
  const bool changed = (!g_hasLastReported || !netStatusEquals(cur, g_lastReported));
  g_lastReported    = cur;
  g_hasLastReported = true;
  return changed;
}

EspNetStatusPayload otaManagerGetNetStatus(bool matchActive) {
  static uint32_t s_lastPollMs = 0;
  static bool     s_cacheValid = false;
  static EspNetStatusPayload s_cached{};
  const uint32_t nowMs = millis();

  if (s_cacheValid && static_cast<int32_t>(nowMs - s_lastPollMs) >= 0 &&
      (nowMs - s_lastPollMs) < 500UL) {
    EspNetStatusPayload out = s_cached;
    if (matchActive) {
      out.ota_flags = static_cast<uint8_t>((out.ota_flags & ~OTA_FLAG_READY & ~OTA_FLAG_AP_RESCUE) | OTA_FLAG_LOCKED_MATCH);
      if (out.wifi_state == NET_OTA_IN_PROGRESS || out.wifi_state == NET_WIFI_AP_FALLBACK) {
        out.wifi_state = NET_WIFI_OFF;
      }
    } else {
      out.ota_flags = static_cast<uint8_t>(out.ota_flags & ~OTA_FLAG_LOCKED_MATCH);
    }
    return out;
  }

  EspNetStatusPayload s{};
  s.wifi_state       = NET_WIFI_OFF;
  s.ota_flags        = OTA_FLAG_NONE;
  s.ip_v4[0]         = 0;
  s.ip_v4[1]         = 0;
  s.ip_v4[2]         = 0;
  s.ip_v4[3]         = 0;
  s.rssi_dbm         = 0;
  s.wifi_profile_idx = -1;
  s.ota_port         = OTA_PORT;

  if (g_authEnabled) {
    s.ota_flags |= OTA_FLAG_AUTH_ENABLED;
  }

  const bool staConnected = (WiFi.status() == WL_CONNECTED);
  if (staConnected) {
    s.wifi_state = NET_WIFI_STA_CONNECTED;
    copyIpToBytes(WiFi.localIP(), s.ip_v4);
    long rssi = WiFi.RSSI();
    if (rssi < -127) rssi = -127;
    if (rssi > 0) rssi = 0;
    s.rssi_dbm         = static_cast<int8_t>(rssi);
    s.wifi_profile_idx = g_activeProfileIdx;
  } else if (g_apActive && !matchActive) {
    s.wifi_state = NET_WIFI_AP_FALLBACK;
    copyIpToBytes(WiFi.softAPIP(), s.ip_v4);
    s.ota_flags |= OTA_FLAG_AP_RESCUE;
  } else if (!matchActive && g_phase == NetPhase::STA_TRYING) {
    s.wifi_state = NET_WIFI_CONNECTING;
    s.wifi_profile_idx = g_activeProfileIdx;
  }

  if (matchActive) {
    s.ota_flags |= OTA_FLAG_LOCKED_MATCH;
  } else {
    if (g_otaUpdating) {
      s.wifi_state = NET_OTA_IN_PROGRESS;
    }
    if (g_otaInitialized && (staConnected || g_apActive)) {
      s.ota_flags |= OTA_FLAG_READY;
    }
  }

  s_cached     = s;
  s_lastPollMs = nowMs;
  s_cacheValid = true;
  return s;
}

void otaManagerPrintStatus(Print& out, bool matchActive) {
  const EspNetStatusPayload s = otaManagerGetNetStatus(matchActive);
  out.printf(
      "[NET] state=%u flags=0x%02X ip=%u.%u.%u.%u rssi=%ddBm profile=%d port=%u host=%s.local\n",
      static_cast<unsigned>(s.wifi_state),
      static_cast<unsigned>(s.ota_flags),
      static_cast<unsigned>(s.ip_v4[0]),
      static_cast<unsigned>(s.ip_v4[1]),
      static_cast<unsigned>(s.ip_v4[2]),
      static_cast<unsigned>(s.ip_v4[3]),
      static_cast<int>(s.rssi_dbm),
      static_cast<int>(s.wifi_profile_idx),
      static_cast<unsigned>(s.ota_port),
      OTA_HOSTNAME);
}

bool otaManagerIsUpdating() {
  return g_otaUpdating;
}
