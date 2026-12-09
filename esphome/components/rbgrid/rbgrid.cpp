// SPDX-FileCopyrightText: 2025-2026 Zhuhai RobotDyn Technology Co., Ltd.
// SPDX-License-Identifier: MIT
#include "rbgrid.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include "esp_random.h"
#include <cstdio>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_task_wdt.h"
#include "esp_ota_ops.h"

extern "C" {
#include "rbgrid_app.h"
#include "rbgrid_core.h"
#include "rbhome_types.h"   // rbpower_home_lock / unlock
#include "littlefs_raw.h"   // the slot map lives in the core's config store
#include "cJSON.h"
#include "esp_now_hub.h"
#include "rbamp_bridge.h"   // module counts
#include "rbevlog.h"    // event lines → HA events
#include "rbdynprice.h"  // dynamic prices: HA is a provider here
}
#include "freertos/queue.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_partition.h"
#include "esp_flash.h"
#include "esp_rom_crc.h"
#ifdef USE_WIFI
#include "esphome/components/wifi/wifi_component.h"
#endif
#ifdef USE_API
#include "esphome/components/api/api_server.h"
#endif

namespace esphome {
namespace rbgrid {

static const char *const TAG = "rbgrid";
// Read by the standalone RBgrid firmware (1.3.1+) before it accepts this image for a switch to ESPHome: only images that
// carry the standalone hub's flash layout may replace it over the air. Printed in dump_config, so it stays linked.
extern "C" const char RBGRID_ESPHOME_LAYOUT_TAG[] = "RBGRID-ESPHOME-LAYOUT:standalone-v1";
static constexpr uint32_t CONFIRM_AFTER_MS = 60000;   // same grace as the standalone firmware
static constexpr int MAX_POINTS = 64;
static const char *const SLOT_MAP_FILE = "/esphome_slots.json";

std::atomic<bool> RBgridComponent::frame_ready{false};
char RBgridComponent::version_buf[9] = {0};
std::atomic<bool> RBgridComponent::version_ready{false};
static std::atomic<bool> s_core_up{false};
static TaskHandle_t s_version_task = nullptr;

// Event log lines → HA events: copied into a queue in the caller's task, fired from loop().
struct EvItem {
  char msg[160];
  bool fail;
  uint32_t seq;   // event-log sequence (same as `get events` lines): HA's replay cursor
};
static QueueHandle_t s_ev_q = nullptr;
static void on_event_line(const char *msg, bool fail, uint32_t seq) {
  if (s_ev_q == nullptr) return;
  EvItem it;
  strncpy(it.msg, msg, sizeof(it.msg) - 1);
  it.msg[sizeof(it.msg) - 1] = '\0';
  it.fail = fail;
  it.seq = seq;
  if (xQueueSend(s_ev_q, &it, 0) == pdTRUE) App.wake_loop_threadsafe();
}

/// Stable event kinds for automations (blueprints), from the event text. Unknown lines: "fail" / "event".
static const char *event_kind(const char *m, bool fail) {
  struct K {
    const char *needle;
    const char *kind;
  };
  static const K KINDS[] = {
      {"reverse flow", "reverse_flow"},          {"not found at boot", "module_absent"},
      {"ABSENT", "module_absent"},               {"no rbAmp modules", "module_absent"},
      {"joined late", "module_restored"},        {"poll restored", "module_restored"},
      {" poll:", "module_poll_fail"},            {"held low", "bus_stuck"},
      {"(node disabled)", "node_disabled"},      {"espnow: node", "node"},                  {"boot: reset", "boot"},
      {"tariff", "tariff"},                      {"OTA", "firmware"},
  };
  // dynamic prices: "price: …" / "FAIL price: …" at the line start
  if (!strncmp(m, "price:", 6) || !strncmp(m, "FAIL price:", 11)) return "price";
  // reboot-gap / period reconciliation lines ("m0 gap …", "QTR m0 … anchor=…", "cnt=+nanWh"): diagnostics, not news
  if (strstr(m, "anchor=") || strstr(m, " cnt=+") || strstr(m, " cnt=-") || strstr(m, "QTR m")) return "diag";
  for (const char *g = strstr(m, " gap "); g != nullptr; g = strstr(g + 1, " gap ")) {   // "m<N> gap …"
    const char *d = g;
    while (d > m && d[-1] >= '0' && d[-1] <= '9') d--;
    if (d < g && d > m && d[-1] == 'm') return "diag";
  }
  {   // "ota: …" at the start or after a space ("total:" must not match)
    const char *o = strstr(m, "ota:");
    if (o != nullptr && (o == m || o[-1] == ' ')) return "firmware";
  }
  for (const auto &k : KINDS) {
    if (strstr(m, k.needle) != nullptr) {
      if (!strcmp(k.kind, "node")) return strstr(m, " offline") ? "node_offline" : "node_online";
      return k.kind;
    }
  }
  return fail ? "fail" : "event";
}
static constexpr size_t REPLY_INLINE_MAX = 4000;   // ESPHome's JSON builder caps a response at 5119 bytes
static constexpr size_t PART_RAW = 3072;           // → 4096 base64 characters per part

void RBgridComponent::version_kick() {
  if (s_version_task != nullptr) xTaskNotifyGive(s_version_task);
}

static std::string b64(const char *p, size_t n) {
  static const char *const T = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string o;
  o.reserve((n + 2) / 3 * 4);
  for (size_t i = 0; i < n; i += 3) {
    uint32_t v = (uint8_t) p[i] << 16;
    if (i + 1 < n) v |= (uint8_t) p[i + 1] << 8;
    if (i + 2 < n) v |= (uint8_t) p[i + 2];
    o += T[(v >> 18) & 63];
    o += T[(v >> 12) & 63];
    o += i + 1 < n ? T[(v >> 6) & 63] : '=';
    o += i + 2 < n ? T[v & 63] : '=';
  }
  return o;
}

// Config version off the loop task: the core builds the points + tariff JSON for it (a few KB, tens of ms).
static void version_task(void *) {
  for (;;) {
    if (s_core_up.load()) {
      char v[9];
      rbgrid_core_config_version(v);
      memcpy(RBgridComponent::version_buf, v, sizeof(v));
      RBgridComponent::version_ready.store(true);
    }
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(30000));   // every 30 s, or at once after a changing command
  }
}

static void on_3s(uint64_t) {
  RBgridComponent::frame_ready.store(true);
  App.wake_loop_threadsafe();
}

// The core start takes seconds (storage, statistics, flash): run it off the ESPHome loop task.
static void start_task(void *) {
  esp_err_t e = rbgrid_host_start();
  ESP_LOGI(TAG, "RBgrid core start: %s", esp_err_to_name(e));
  if (e == ESP_OK) {
    rbgrid_core_register_3s_cb(on_3s);
    s_core_up.store(true);
  }
  if (s_ev_q != nullptr) rbevlog_set_listener(on_event_line);
  vTaskDelete(nullptr);
}

#ifdef RBGRID_IMPORT_OLD_RBNVS
// ESPHome 1.2.0 kept RBgrid's NVS in its own partition at 0xA20000 (0x20000). From 1.3.1 this build uses the standalone
// hub's layout (that region is `storage` now) and the default NVS. A hub reflashed from 1.2.0 over USB still has the old
// NVS pages there: copy their entries into the default NVS once, before the core starts. Pages are recognised by
// their header CRC, so a standalone hub's web-app files or an erased region are left alone.
static constexpr uint32_t OLD_RBNVS_ADDR = 0xA20000, OLD_RBNVS_SIZE = 0x20000;

static bool old_rbnvs_has_pages() {
  for (uint32_t off = 0; off < OLD_RBNVS_SIZE; off += 0x1000) {
    uint8_t h[32];
    if (esp_flash_read(esp_flash_default_chip, h, OLD_RBNVS_ADDR + off, sizeof(h)) != ESP_OK) return false;
    uint32_t state, crc;
    memcpy(&state, h, 4);
    memcpy(&crc, h + 28, 4);
    if (state != 0xFFFFFFFEu && state != 0xFFFFFFFCu && state != 0xFFFFFFF8u) continue;   // active / full / freeing
    if (esp_rom_crc32_le(0xffffffff, h + 4, 24) == crc) return true;
  }
  return false;
}

static int copy_nvs_entry(const char *src, const nvs_entry_info_t &e) {
  nvs_handle_t hs, hd;
  if (nvs_open_from_partition(src, e.namespace_name, NVS_READONLY, &hs) != ESP_OK) return 0;
  if (nvs_open_from_partition(NVS_DEFAULT_PART_NAME, e.namespace_name, NVS_READWRITE, &hd) != ESP_OK) {
    nvs_close(hs);
    return 0;
  }
  esp_err_t r = ESP_FAIL;
  switch (e.type) {
    case NVS_TYPE_U8: { uint8_t v; if (nvs_get_u8(hs, e.key, &v) == ESP_OK) r = nvs_set_u8(hd, e.key, v); break; }
    case NVS_TYPE_I8: { int8_t v; if (nvs_get_i8(hs, e.key, &v) == ESP_OK) r = nvs_set_i8(hd, e.key, v); break; }
    case NVS_TYPE_U16: { uint16_t v; if (nvs_get_u16(hs, e.key, &v) == ESP_OK) r = nvs_set_u16(hd, e.key, v); break; }
    case NVS_TYPE_I16: { int16_t v; if (nvs_get_i16(hs, e.key, &v) == ESP_OK) r = nvs_set_i16(hd, e.key, v); break; }
    case NVS_TYPE_U32: { uint32_t v; if (nvs_get_u32(hs, e.key, &v) == ESP_OK) r = nvs_set_u32(hd, e.key, v); break; }
    case NVS_TYPE_I32: { int32_t v; if (nvs_get_i32(hs, e.key, &v) == ESP_OK) r = nvs_set_i32(hd, e.key, v); break; }
    case NVS_TYPE_U64: { uint64_t v; if (nvs_get_u64(hs, e.key, &v) == ESP_OK) r = nvs_set_u64(hd, e.key, v); break; }
    case NVS_TYPE_I64: { int64_t v; if (nvs_get_i64(hs, e.key, &v) == ESP_OK) r = nvs_set_i64(hd, e.key, v); break; }
    case NVS_TYPE_STR:
    case NVS_TYPE_BLOB: {
      size_t len = 0;
      bool str = e.type == NVS_TYPE_STR;
      if ((str ? nvs_get_str(hs, e.key, nullptr, &len) : nvs_get_blob(hs, e.key, nullptr, &len)) != ESP_OK) break;
      void *buf = malloc(len ? len : 1);
      if (buf == nullptr) break;
      if ((str ? nvs_get_str(hs, e.key, (char *) buf, &len) : nvs_get_blob(hs, e.key, buf, &len)) == ESP_OK)
        r = str ? nvs_set_str(hd, e.key, (const char *) buf) : nvs_set_blob(hd, e.key, buf, len);
      free(buf);
      break;
    }
    default:
      break;
  }
  if (r == ESP_OK) nvs_commit(hd);
  nvs_close(hd);
  nvs_close(hs);
  return r == ESP_OK ? 1 : 0;
}

static void import_old_rbnvs() {
  nvs_handle_t m;
  if (nvs_open("rbesph", NVS_READWRITE, &m) != ESP_OK) return;
  uint8_t done = 0;
  if (nvs_get_u8(m, "rbnvs_imp", &done) == ESP_OK && done) {
    nvs_close(m);
    return;
  }
  int copied = 0, total = 0;
  if (old_rbnvs_has_pages()) {
    // The region lies inside `storage`, and IDF refuses to register an overlapping partition: describe it with a
    // partition record of our own (NVS reads through esp_partition_read, which takes any record).
    const esp_partition_t *st = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "storage");
    static esp_partition_t old{};
    if (st != nullptr && st->address == OLD_RBNVS_ADDR && st->size >= OLD_RBNVS_SIZE) {
      old = *st;
      old.size = OLD_RBNVS_SIZE;
      old.subtype = ESP_PARTITION_SUBTYPE_DATA_NVS;
      strlcpy(old.label, "rbnvs_old", sizeof(old.label));
      esp_err_t ie = nvs_flash_init_partition_ptr(&old);
      if (ie != ESP_OK) ESP_LOGW(TAG, "NVS from ESPHome 1.2.0: init %s", esp_err_to_name(ie));
      if (ie == ESP_OK) {
        nvs_iterator_t it = nullptr;
        esp_err_t r = nvs_entry_find("rbnvs_old", nullptr, NVS_TYPE_ANY, &it);
        while (r == ESP_OK) {
          nvs_entry_info_t e;
          nvs_entry_info(it, &e);
          total++;
          copied += copy_nvs_entry("rbnvs_old", e);
          r = nvs_entry_next(&it);
        }
        nvs_release_iterator(it);
        nvs_flash_deinit_partition("rbnvs_old");
      }
    } else {
      ESP_LOGW(TAG, "NVS from ESPHome 1.2.0: no 'storage' partition at 0x%06x", (unsigned) OLD_RBNVS_ADDR);
    }
    ESP_LOGI(TAG, "NVS from ESPHome 1.2.0 (0xA20000): %d of %d entries copied to the default NVS", copied, total);
  }
  nvs_set_u8(m, "rbnvs_imp", 1);
  nvs_commit(m);
  nvs_close(m);
}
#endif

#ifdef USE_WIFI
// A hub switched over the air from the standalone RBgrid firmware keeps that firmware's NVS: take its saved network
// once, so the hub comes back on the same Wi-Fi instead of raising the setup access point. A YAML or saved ESPHome
// network wins (has_sta()).
static void import_standalone_wifi() {
  wifi::WiFiComponent *w = wifi::global_wifi_component;
  if (w == nullptr || w->has_sta()) return;
  nvs_handle_t h;
  if (nvs_open("rbwifi", NVS_READONLY, &h) != ESP_OK) return;
  char ssid[33] = {0}, pass[65] = {0};
  size_t l1 = sizeof(ssid), l2 = sizeof(pass);
  bool ok = nvs_get_str(h, "ssid", ssid, &l1) == ESP_OK && ssid[0] != 0;
  if (ok && nvs_get_str(h, "pass", pass, &l2) != ESP_OK) pass[0] = 0;
  nvs_close(h);
  if (!ok) return;
  ESP_LOGI(TAG, "Wi-Fi: taking over the network saved by the standalone RBgrid firmware");
  w->save_wifi_sta(ssid, pass);
  memset(pass, 0, sizeof(pass));
}
#endif

void RBgridComponent::setup() {
  this->started_ms_ = millis();
#ifdef RBGRID_IMPORT_OLD_RBNVS
  import_old_rbnvs();
#endif
#ifdef USE_WIFI
  import_standalone_wifi();
#endif
  rbdynprice_set_ha_present(true);   // this build talks to Home Assistant: offer it as a price provider
  if (this->events_) s_ev_q = xQueueCreate(16, sizeof(EvItem));
  if (xTaskCreatePinnedToCore(start_task, "rbgrid_start", 12288, nullptr, 2, nullptr, 0) != pdPASS) {
    ESP_LOGE(TAG, "could not create the start task");
    this->mark_failed();
    return;
  }
  if (this->config_version_ != nullptr)
    xTaskCreatePinnedToCore(version_task, "rbgrid_ver", 6144, nullptr, 1, &s_version_task, 0);
#ifdef USE_OTA_STATE_LISTENER
  ota::get_global_ota_callback()->add_global_state_listener(this);
#endif
#ifdef RBGRID_HA_TZ
  if (this->ha_time_ != nullptr) {
    this->tz_pref_ = global_preferences->make_preference<uint8_t>(0x52425A31UL);   // "RBZ1": HA zone handled once
    // HA sends the epoch first and the zone right after it in the same reply: look a moment later
    this->ha_time_->add_on_time_sync_callback(
        [this]() { this->set_timeout("rb_ha_tz", 1500, [this]() { this->adopt_ha_tz_(); }); });
  }
#endif
}

#ifdef RBGRID_HA_TZ
// POSIX TZ offset text: hours west of UTC, "[-]h[:mm[:ss]]"
static void posix_offset(std::string &out, int32_t s) {
  char b[16];
  if (s < 0) { out += '-'; s = -s; }
  int h = s / 3600, m = (s % 3600) / 60, sec = s % 60;
  if (sec) snprintf(b, sizeof(b), "%d:%02d:%02d", h, m, sec);
  else if (m) snprintf(b, sizeof(b), "%d:%02d", h, m);
  else snprintf(b, sizeof(b), "%d", h);
  out += b;
}
static void posix_name(std::string &out, int32_t s) {   // "<+0100>" for UTC+1 (offsets are positive west)
  int32_t e = -s;
  char b[16];
  snprintf(b, sizeof(b), "<%c%02d%02d>", e < 0 ? '-' : '+', std::abs(e) / 3600, (std::abs(e) % 3600) / 60);
  out += b;
}
static bool posix_rule(std::string &out, const time::DSTRule &r) {
  char b[24];
  switch (r.type) {
    case time::DSTRuleType::MONTH_WEEK_DAY: snprintf(b, sizeof(b), ",M%u.%u.%u", r.month, r.week, r.day_of_week); break;
    case time::DSTRuleType::JULIAN_NO_LEAP: snprintf(b, sizeof(b), ",J%u", r.day); break;
    case time::DSTRuleType::DAY_OF_YEAR: snprintf(b, sizeof(b), ",%u", r.day); break;
    default: return false;
  }
  out += b;
  if (r.time_seconds != 7200) { out += '/'; posix_offset(out, r.time_seconds); }
  return true;
}

// The hub's time zone decides local days, tariff zones and cheap windows. A new hub runs on UTC until a zone is set;
// in this build Home Assistant already knows the home's zone, so the hub takes it, once, while its own is the default.
// A zone set on the hub (panel, command) is never replaced: after the first decision the hub doesn't look again.
void RBgridComponent::adopt_ha_tz_() {
  uint8_t done = 0;
  if (this->tz_pref_.load(&done) && done) return;
  if (!s_core_up.load()) { this->set_timeout("rb_ha_tz", 10000, [this]() { this->adopt_ha_tz_(); }); return; }
  const time::ParsedTimezone &tz = time::get_global_tz();
  if (tz.std_offset_seconds == 0 && !tz.has_dst()) return;   // HA on UTC, or no zone sent yet: nothing to take
  std::string cur;
  {
    cJSON *r = cJSON_Parse(this->command("{\"cmd\":\"get\",\"section\":\"time\"}").c_str());
    const cJSON *d = r ? cJSON_GetObjectItem(r, "data") : nullptr;
    const char *z = cJSON_GetStringValue(cJSON_GetObjectItem(cJSON_IsObject(d) ? d : r, "timezone"));
    if (z) cur = z;
    cJSON_Delete(r);
  }
  done = 1;
  if (!cur.empty() && cur != "UTC0" && cur != "UTC") {
    ESP_LOGI(TAG, "time zone: the hub's own zone '%s' is kept (Home Assistant's is not taken)", cur.c_str());
    this->tz_pref_.save(&done);
    return;
  }
  std::string p;
  posix_name(p, tz.std_offset_seconds);
  posix_offset(p, tz.std_offset_seconds);
  if (tz.has_dst()) {
    posix_name(p, tz.dst_offset_seconds);
    if (tz.dst_offset_seconds != tz.std_offset_seconds - 3600) posix_offset(p, tz.dst_offset_seconds);
    if (!posix_rule(p, tz.dst_start) || !posix_rule(p, tz.dst_end)) {
      ESP_LOGW(TAG, "time zone: Home Assistant's summer-time rule could not be written as POSIX; the hub stays on UTC");
      return;
    }
  }
  cJSON *q = cJSON_CreateObject();
  cJSON_AddStringToObject(q, "cmd", "set");
  cJSON_AddStringToObject(q, "section", "time");
  cJSON_AddStringToObject(cJSON_AddObjectToObject(q, "data"), "timezone", p.c_str());
  char *qs = cJSON_PrintUnformatted(q);
  cJSON_Delete(q);
  std::string reply = qs ? this->command(qs) : std::string();
  free(qs);
  if (reply.find("\"error\"") != std::string::npos || reply.empty()) {
    ESP_LOGW(TAG, "time zone: the hub refused Home Assistant's zone '%s': %s", p.c_str(), reply.c_str());
    return;   // not marked: the next sync tries again
  }
  this->tz_pref_.save(&done);
  ESP_LOGI(TAG, "time zone: taken from Home Assistant: %s", p.c_str());
  char line[96];
  snprintf(line, sizeof(line), "time zone taken from Home Assistant: %s", p.c_str());
  rbevlog_add(line);
  version_kick();
}
#endif

#ifdef USE_OTA_STATE_LISTENER
void RBgridComponent::on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) {
  if (state == ota::OTA_STARTED) {
    esp_now_hub_hub_ota_state(true);
  } else if (state == ota::OTA_ERROR || state == ota::OTA_ABORT) {
    esp_now_hub_hub_ota_state(false);
  }
}
#endif

// ESPHome restarts the chip itself (OTA, restart button/action): leave the same state behind as a planned restart.
void RBgridComponent::on_shutdown() {
  if (s_core_up.load()) rbgrid_core_prepare_restart();
}

void RBgridComponent::loop() {
  // A deferred stats migration is released only once the image can no longer roll back: ESPHome confirms the
  // OTA image itself (safe_mode), so wait for that, checked every 5 s after the grace period.
  if (!this->confirmed_ && millis() - this->started_ms_ > CONFIRM_AFTER_MS && millis() - this->confirm_check_ms_ > 5000) {
    this->confirm_check_ms_ = millis();
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run == nullptr || esp_ota_get_state_partition(run, &st) != ESP_OK || st != ESP_OTA_IMG_PENDING_VERIFY) {
      this->confirmed_ = true;
      rbgrid_core_image_confirmed();
    }
  }
  if (frame_ready.exchange(false)) this->publish_frame_();
  if (s_ev_q != nullptr) {
    EvItem it;
    for (int i = 0; i < 4 && xQueueReceive(s_ev_q, &it, 0) == pdTRUE; i++) this->fire_event_(it.msg, it.fail, it.seq);
  }
  if (version_ready.load()) {
    std::string v(version_buf);
    version_ready.store(false);
    if (this->config_version_ != nullptr && v != this->version_) {
      this->version_ = v;
      this->config_version_->publish_state(v);
    }
  }
}

// Slot map file. Version 2: {"v":2,"s":[[unit,state],...],"x":[unit,...]} — per slot the unit and its state,
// and the points whose entity was taken off. Version 1 (up to 1.3.1): "[unit,unit,0,...]", 0 = free.
void RBgridComponent::load_map_() {
  this->map_loaded_ = true;
  static char buf[2048];
  size_t n = 0;
  if (littlefs_raw_read(SLOT_MAP_FILE, buf, sizeof(buf) - 1, &n) != ESP_OK || n == 0) return;
  buf[n] = '\0';
  cJSON *j = cJSON_Parse(buf);
  if (cJSON_IsArray(j)) {   // version 1: a held slot keeps its point, a free one counts as never used
    for (size_t i = 0; i < this->slots_.size() && i < (size_t) cJSON_GetArraySize(j); i++) {
      const cJSON *v = cJSON_GetArrayItem(j, i);
      uint16_t u = cJSON_IsNumber(v) ? (uint16_t) v->valuedouble : 0;
      this->slots_[i].unit = u;
      this->slots_[i].state = u ? SLOT_HELD : SLOT_NEW;
    }
  } else if (cJSON_IsObject(j)) {
    const cJSON *sa = cJSON_GetObjectItem(j, "s"), *xa = cJSON_GetObjectItem(j, "x");
    for (size_t i = 0; cJSON_IsArray(sa) && i < this->slots_.size() && i < (size_t) cJSON_GetArraySize(sa); i++) {
      const cJSON *e = cJSON_GetArrayItem(sa, i);
      const cJSON *u = cJSON_GetArrayItem(e, 0), *st = cJSON_GetArrayItem(e, 1);
      this->slots_[i].unit = cJSON_IsNumber(u) ? (uint16_t) u->valuedouble : 0;
      this->slots_[i].state = cJSON_IsNumber(st) && st->valueint <= SLOT_WAITING ? (uint8_t) st->valueint : SLOT_NEW;
      if (this->slots_[i].unit == 0 && this->slots_[i].state == SLOT_HELD) this->slots_[i].state = SLOT_NEW;
    }
    const cJSON *x;
    if (cJSON_IsArray(xa)) cJSON_ArrayForEach(x, xa) if (cJSON_IsNumber(x) && this->no_entity_.size() < MAX_POINTS)
      this->no_entity_.push_back((uint16_t) x->valuedouble);
  }
  cJSON_Delete(j);
}

void RBgridComponent::save_map_() {
  std::string s = "{\"v\":2,\"s\":[";
  for (size_t i = 0; i < this->slots_.size(); i++) {
    if (i) s += ",";
    s += "[" + std::to_string(this->slots_[i].unit) + "," + std::to_string(this->slots_[i].state) + "]";
  }
  s += "],\"x\":[";
  for (size_t i = 0; i < this->no_entity_.size(); i++) {
    if (i) s += ",";
    s += std::to_string(this->no_entity_[i]);
  }
  s += "]}";
  esp_err_t e = littlefs_raw_write(SLOT_MAP_FILE, s.c_str(), s.size());
  if (e != ESP_OK) ESP_LOGW(TAG, "slot map not saved: %s", esp_err_to_name(e));
}

// The point still exists on the hub (switched off or without its source included); only a deleted one is gone.
bool RBgridComponent::slot_unit_exists_(uint16_t unit) {
  rbpower_home_lock();
  bool ok = rbpower_home_get_unit_definition(unit) != nullptr;
  rbpower_home_unlock();
  return ok;
}

// The point is one the slots publish (the points snapshot: active, not the voltage bus).
bool RBgridComponent::slot_point_(uint16_t unit) {
  static rbgrid_point_snap_t pts[MAX_POINTS];
  rbpower_home_lock();
  int n = rbgrid_core_points_snapshot(pts, MAX_POINTS);
  rbpower_home_unlock();
  for (int k = 0; k < n; k++) if (pts[k].unit_id == unit) return true;
  return false;
}

static void unit_hex(char *out, uint16_t u) { snprintf(out, 8, "%04X", (unsigned) u); }

static bool parse_unit(const cJSON *j, uint16_t *out) {
  if (cJSON_IsNumber(j) && j->valuedouble >= 1 && j->valuedouble <= 0xFFFF) { *out = (uint16_t) j->valuedouble; return true; }
  const char *s = cJSON_GetStringValue(j);
  if (s == nullptr || !s[0] || strlen(s) > 4) return false;
  char *end = nullptr;
  unsigned long v = strtoul(s, &end, 16);
  if (*end || v == 0) return false;
  *out = (uint16_t) v;
  return true;
}

// {"cmd":"get","section":"ha_slots"}: every slot with its point and state, and the points without a slot and why.
std::string RBgridComponent::slots_json_() {
  if (!this->map_loaded_) this->load_map_();
  static rbgrid_point_snap_t pts[MAX_POINTS];
  rbpower_home_lock();
  int n = rbgrid_core_points_snapshot(pts, MAX_POINTS);
  rbpower_home_unlock();
  cJSON *o = cJSON_CreateObject();
  cJSON_AddStringToObject(o, "status", "ok");
  cJSON *sa = cJSON_AddArrayToObject(o, "slots");
  static const char *const ST[] = {"new", "held", "waiting"};
  char hx[8];
  for (size_t i = 0; i < this->slots_.size(); i++) {
    const Slot &sl = this->slots_[i];
    cJSON *e = cJSON_CreateObject();
    cJSON_AddNumberToObject(e, "slot", (double) (i + 1));
    cJSON_AddStringToObject(e, "state", ST[sl.state <= SLOT_WAITING ? sl.state : 0]);
    if (sl.unit) {
      unit_hex(hx, sl.unit);
      cJSON_AddStringToObject(e, sl.state == SLOT_HELD ? "unit" : "last_unit", hx);
    }
    for (int k = 0; k < n; k++) if (pts[k].unit_id == sl.unit && sl.unit) {
      cJSON_AddStringToObject(e, "name", pts[k].name[0] ? pts[k].name : pts[k].point);
      break;
    }
    if (sl.state == SLOT_HELD) cJSON_AddBoolToObject(e, "switched_off", esp_now_hub_unit_switched_off(sl.unit));
    cJSON_AddItemToArray(sa, e);
  }
  cJSON *ua = cJSON_AddArrayToObject(o, "unslotted");
  for (int k = 0; k < n; k++) {
    bool held = false;
    for (auto &sl : this->slots_) if (sl.state == SLOT_HELD && sl.unit == pts[k].unit_id) { held = true; break; }
    if (held) continue;
    cJSON *e = cJSON_CreateObject();
    unit_hex(hx, pts[k].unit_id);
    cJSON_AddStringToObject(e, "unit", hx);
    cJSON_AddStringToObject(e, "name", pts[k].name[0] ? pts[k].name : pts[k].point);
    bool x = std::find(this->no_entity_.begin(), this->no_entity_.end(), pts[k].unit_id) != this->no_entity_.end();
    cJSON_AddStringToObject(e, "reason", x ? "entity_off" : esp_now_hub_unit_switched_off(pts[k].unit_id) ? "switched_off"
                                                                                                      : "no_free_slot");
    cJSON_AddItemToArray(ua, e);
  }
  char *r = cJSON_PrintUnformatted(o);
  cJSON_Delete(o);
  std::string out(r ? r : "{\"status\":\"error\",\"message\":\"no memory\"}");
  free(r);
  return out;
}

// {"cmd":"set","section":"ha_slot", ...}:
//   "unit":U,"slot":N     give slot N (new or waiting) to point U; a slot U held before waits
//   "unit":U,"slot":null  take point U's entity off: its slot waits, U takes no slot by itself
//   "slot":N,"unit":null  a waiting slot becomes new again (new points may take it by themselves)
std::string RBgridComponent::slot_set_(const char *json) {
  if (!this->map_loaded_) this->load_map_();
  cJSON *q = cJSON_Parse(json);
  const cJSON *ju = cJSON_GetObjectItem(q, "unit"), *js = cJSON_GetObjectItem(q, "slot");
  std::string err;
  char msg[160] = "";
  uint16_t u = 0;
  int sn = cJSON_IsNumber(js) ? js->valueint : 0;
  const int ns = (int) this->slots_.size();
  auto fail = [&](const char *code, const char *m) {
    err = std::string("{\"status\":\"error\",\"code\":\"") + code + "\",\"message\":\"" + m + "\"}";
  };
  if (ju == nullptr || js == nullptr) {
    fail("BAD_ARGS", "need unit and slot (slot null takes the entity off; unit null frees a waiting slot)");
  } else if (cJSON_IsNull(ju)) {
    if (sn < 1 || sn > ns) fail("BAD_SLOT", "no such slot");
    else if (this->slots_[sn - 1].state == SLOT_HELD) fail("SLOT_HELD", "the slot holds a point: take its entity off first");
    else {
      this->slots_[sn - 1].state = SLOT_NEW;
      this->slots_[sn - 1].unit = 0;
      snprintf(msg, sizeof(msg), "HA slot %d: free for new points", sn);
    }
  } else if (!parse_unit(ju, &u) || !this->slot_unit_exists_(u)) {
    fail("NO_POINT", "no such point");
  } else if (cJSON_IsNull(js)) {
    for (int i = 0; i < ns; i++) if (this->slots_[i].state == SLOT_HELD && this->slots_[i].unit == u) {
      this->slots_[i].state = SLOT_WAITING;
      this->slots_[i].published_empty = false;
    }
    if (std::find(this->no_entity_.begin(), this->no_entity_.end(), u) == this->no_entity_.end()) {
      if (this->no_entity_.size() >= (size_t) MAX_POINTS) this->no_entity_.erase(this->no_entity_.begin());
      this->no_entity_.push_back(u);
    }
    snprintf(msg, sizeof(msg), "HA slot: point %04X has no entity now", (unsigned) u);
  } else if (sn < 1 || sn > ns) {
    fail("BAD_SLOT", "no such slot");
  } else if (!this->slot_point_(u)) {
    fail("NOT_SLOT_POINT", "this point is not published through slots (the voltage bus, or an inactive point)");
  } else if (this->slots_[sn - 1].state == SLOT_HELD && this->slots_[sn - 1].unit != u) {
    fail("SLOT_HELD", "the slot holds another point: take its entity off first");
  } else {
    for (int i = 0; i < ns; i++) if (i != sn - 1 && this->slots_[i].state == SLOT_HELD && this->slots_[i].unit == u) {
      this->slots_[i].state = SLOT_WAITING;
      this->slots_[i].published_empty = false;
    }
    this->slots_[sn - 1].unit = u;
    this->slots_[sn - 1].state = SLOT_HELD;
    this->slots_[sn - 1].published_empty = false;
    this->no_entity_.erase(std::remove(this->no_entity_.begin(), this->no_entity_.end(), u), this->no_entity_.end());
    snprintf(msg, sizeof(msg), "HA slot %d: point %04X", sn, (unsigned) u);
  }
  cJSON_Delete(q);
  if (!err.empty()) return err;
  this->save_map_();
  ESP_LOGI(TAG, "%s", msg);
  rbevlog_add(msg);
  frame_ready.store(true);   // publish the change on the next loop, not on the next 3 s tick
  return std::string("{\"status\":\"ok\",\"message\":\"") + msg + "\"}";
}

void RBgridComponent::publish_frame_() {
  // Copy under the core's lock, publish without it (never hold the home lock across publish_state()).
  static rbgrid_point_snap_t pts[MAX_POINTS];
  rbgrid_system_totals_t st;
  rbpower_home_lock();
  rbgrid_core_system_totals(&st, true);
  int n = rbgrid_core_points_snapshot(pts, MAX_POINTS);
  rbpower_home_unlock();
  rbgrid_tariff_now_t tn;
  rbgrid_core_tariff_now(&tn);

  pub_(this->power_, st.p_w);
  // energy in kWh (HA Energy convention); the core counts Wh
  pub_(this->energy_in_, (float) (st.e_in_wh / 1000.0));
  pub_(this->energy_out_, (float) (st.e_out_wh / 1000.0));
  pub_(this->energy_day_in_, (float) (st.e_day_in_wh / 1000.0));
  pub_(this->energy_day_out_, (float) (st.e_day_out_wh / 1000.0));
  pub_(this->cost_total_, (float) st.cost_total);
  pub_(this->revenue_total_, (float) st.rev_total);
  pub_(this->cost_day_, (float) st.cost_day);
  pub_(this->revenue_day_, (float) st.rev_day);
  // prices rounded to 5 decimals (the float32 transport still shows ~1e-8 noise beyond that)
  pub_(this->buy_price_, (float) (std::round(tn.buy_rate_all_in * 1e5) / 1e5));   // basis of the cost figures (fees + VAT)
  pub_(this->sell_price_, (float) (std::round((double) tn.sell_rate * 1e5) / 1e5));
  if (this->tariff_zone_ != nullptr && this->tariff_zone_->state != tn.zone) this->tariff_zone_->publish_state(tn.zone);
  if (this->time_valid_ != nullptr) this->time_valid_->publish_state(tn.time_valid);
  if (this->tariff_placeholder_ != nullptr) this->tariff_placeholder_->publish_state(tn.placeholder);
  if (this->external_price_ != nullptr) this->external_price_->publish_state(tn.external);
  if (this->price_state_ != nullptr && this->price_state_->state != tn.price_state)
    this->price_state_->publish_state(tn.price_state);
  if (this->price_source_ != nullptr && this->price_source_->state != tn.price_source)
    this->price_source_->publish_state(tn.price_source);
  if (this->price_valid_until_ != nullptr) {
    char iso[24] = "";
    if (tn.price_valid_until) {
      time_t vu = (time_t) tn.price_valid_until;
      struct tm g;
      gmtime_r(&vu, &g);
      strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &g);
    }
    if (this->price_valid_until_->state != iso) this->price_valid_until_->publish_state(iso);
  }
  if (this->provider_price_ != nullptr) {
    if (tn.external) pub_(this->provider_price_, (float) (std::round((double) tn.buy_rate * 1e5) / 1e5));
    else if (!std::isnan(this->provider_price_->state)) this->provider_price_->publish_state(NAN);
  }
  if (!this->currency_warned_ && tn.currency[0] && this->currency_ != tn.currency) {
    this->currency_warned_ = true;   // the money unit is fixed at build time; HA only labels it
    ESP_LOGW(TAG, "tariff currency is %s but the money entities are labelled %s (set `currency:` in YAML)", tn.currency,
             this->currency_.c_str());
  }
  if (this->modules_total_ || this->modules_online_ || this->module_missing_) {
    int on = 0, tot = rbamp_bridge_module_counts(&on);
    if (this->module_missing_) this->module_missing_->publish_state(on < tot);
    if (this->modules_total_ && this->modules_total_->state != tot) this->modules_total_->publish_state(tot);
    if (this->modules_online_ && this->modules_online_->state != on) this->modules_online_->publish_state(on);
  }
  if (this->nodes_total_ || this->nodes_online_ || this->node_offline_) {
    int tot = 0, on = 0;
    esp_now_hub_node_counts(&tot, &on);
    if (this->node_offline_) this->node_offline_->publish_state(on < tot);
    if (this->nodes_total_ && this->nodes_total_->state != tot) this->nodes_total_->publish_state(tot);
    if (this->nodes_online_ && this->nodes_online_->state != on) this->nodes_online_->publish_state(on);
  }
  if (this->slots_.empty()) return;

  if (!this->map_loaded_) this->load_map_();
  bool changed = false;
  // A deleted point's slot waits (it keeps the id, so the same point id coming back — a node input — takes it
  // again). A point switched off keeps its slot. Neither goes to another point by itself.
  for (auto &sl : this->slots_) {
    if (sl.state != SLOT_HELD) continue;
    bool live = false;
    for (int k = 0; k < n && !live; k++) live = pts[k].unit_id == sl.unit;
    if (!live && !this->slot_unit_exists_(sl.unit)) { sl.state = SLOT_WAITING; sl.published_empty = false; changed = true; }
  }
  // "Entity off" is the point's own setting: a deleted point loses it (a node input paired again starts fresh).
  for (size_t i = 0; i < this->no_entity_.size();) {
    bool live = false;
    for (int k = 0; k < n && !live; k++) live = pts[k].unit_id == this->no_entity_[i];
    if (!live && !this->slot_unit_exists_(this->no_entity_[i])) { this->no_entity_.erase(this->no_entity_.begin() + i); changed = true; }
    else i++;
  }
  // A point without a slot: back to the slot waiting for its own id, else the first slot never used.
  for (int k = 0; k < n; k++) {
    const uint16_t u = pts[k].unit_id;
    bool mapped = false;
    for (auto &sl : this->slots_) if (sl.state == SLOT_HELD && sl.unit == u) { mapped = true; break; }
    if (mapped || esp_now_hub_unit_switched_off(u)) continue;   // switched off before it had a slot: none yet
    if (std::find(this->no_entity_.begin(), this->no_entity_.end(), u) != this->no_entity_.end()) continue;
    Slot *pick = nullptr;
    for (auto &sl : this->slots_) if (sl.state == SLOT_WAITING && sl.unit == u) { pick = &sl; break; }
    if (pick == nullptr) for (auto &sl : this->slots_) if (sl.state == SLOT_NEW) { pick = &sl; break; }
    if (pick != nullptr) { pick->unit = u; pick->state = SLOT_HELD; pick->published_empty = false; changed = true; }
  }
  if (changed) this->save_map_();

  for (auto &sl : this->slots_) {
    const rbgrid_point_snap_t *pt = nullptr;
    if (sl.state == SLOT_HELD) for (int k = 0; k < n && pt == nullptr; k++) if (pts[k].unit_id == sl.unit) pt = &pts[k];
    if (pt == nullptr) {   // empty slot (new, waiting, or its point inactive): publish once
      if (!sl.published_empty) {
        sl.published_empty = true;
        sl.name->publish_state("");
        sl.power->publish_state(NAN);
        sl.energy_in->publish_state(NAN);
        sl.energy_out->publish_state(NAN);
        pub_(sl.current, NAN);
        pub_(sl.voltage, NAN);
        pub_(sl.cost, NAN);
        if (sl.online != nullptr) sl.online->invalidate_state();
      }
      continue;
    }
    const char *label = pt->name[0] ? pt->name : pt->point;
    if (sl.name->state != label) sl.name->publish_state(label);
    const bool live = pt->present && !esp_now_hub_unit_switched_off(sl.unit);   // switched off: keeps the slot, reads unknown
    sl.power->publish_state(live ? pt->p_w : NAN);   // a point whose source is absent reads unknown
    sl.energy_in->publish_state((float) (pt->e_in_wh / 1000.0));
    sl.energy_out->publish_state((float) (pt->e_out_wh / 1000.0));
    pub_(sl.current, live ? pt->i_a : NAN);
    pub_(sl.voltage, (live && pt->v_v > 0) ? pt->v_v : NAN);
    pub_(sl.cost, (float) pt->cost_total);
    if (sl.online != nullptr && (!sl.online->has_state() || sl.online->state != live))
      sl.online->publish_state(live);
  }
}

std::string RBgridComponent::command(const std::string &json) {
  char *r = nullptr;
  {   // {"cmd":"get","section":"events","since":seq,"limit":50,"level":"all|event|fail"}: the device's event log
    cJSON *q = cJSON_Parse(json.c_str());
    const char *c = q ? cJSON_GetStringValue(cJSON_GetObjectItem(q, "cmd")) : nullptr;
    const char *sec = q ? cJSON_GetStringValue(cJSON_GetObjectItem(q, "section")) : nullptr;
    if (c && sec && !strcmp(c, "get") && !strcmp(sec, "ha_slots")) {
      cJSON_Delete(q);
      return this->slots_json_();
    }
    if (c && sec && !strcmp(c, "set") && !strcmp(sec, "ha_slot")) {
      cJSON_Delete(q);
      return this->slot_set_(json.c_str());
    }
    if (c && sec && !strcmp(c, "get") && !strcmp(sec, "events")) {
      const cJSON *js = cJSON_GetObjectItem(q, "since"), *jl = cJSON_GetObjectItem(q, "limit");
      const char *lv = cJSON_GetStringValue(cJSON_GetObjectItem(q, "level"));
      int minlvl = (lv && !strcmp(lv, "fail")) ? 2 : (lv && !strcmp(lv, "all")) ? 0 : 1;
      r = rbevlog_json(cJSON_IsNumber(js) ? (uint32_t) js->valuedouble : 0, cJSON_IsNumber(jl) ? (uint32_t) jl->valuedouble : 50,
                       minlvl);
    }
    cJSON_Delete(q);
  }
  if (r == nullptr) r = rbgrid_command_dispatch(json.c_str(), (int) json.size());
  if (r == nullptr) return "{\"status\":\"error\",\"message\":\"no reply\"}";
  std::string out(r);
  free(r);
  return out;
}

// The device reply decides success: an error ack (data.result "error"), a flat {"status":"error"} or an HTTP-style
// code >= 400 from a point operation. The message comes back as the action's error.
void RBgridComponent::run_command(const std::string &json) {
  this->last_ok_ = true;
  this->last_error_.clear();
  this->part_req_ = -1;
  cJSON *q = cJSON_Parse(json.c_str());
  const char *cmd = q ? cJSON_GetStringValue(cJSON_GetObjectItem(q, "cmd")) : nullptr;
  if (cmd != nullptr && !strcmp(cmd, "part")) {   // next part of a large reply, from the cache
    const cJSON *rid = cJSON_GetObjectItem(q, "rid"), *pt = cJSON_GetObjectItem(q, "part");
    size_t parts = (this->cache_.size() + PART_RAW - 1) / PART_RAW;
    if (this->cache_.empty() || millis() - this->cache_ms_ > 120000 || !cJSON_IsNumber(rid) ||
        (uint32_t) rid->valuedouble != this->cache_rid_ || !cJSON_IsNumber(pt) || pt->valueint < 0 ||
        (size_t) pt->valueint >= parts) {
      this->last_ok_ = false;
      this->last_error_ = "no such part (expired or another command ran since: repeat the command)";
    } else {
      this->part_req_ = pt->valueint;
    }
    cJSON_Delete(q);
    return;
  }
  bool changing = cmd != nullptr && strcmp(cmd, "get") != 0 && strcmp(cmd, "history") != 0;
  cJSON_Delete(q);
  // The core starts in its own task and takes seconds (longer on the first boot of a new image). HA reconnects
  // at once and sends a burst of commands; they must not reach a core that isn't up yet.
  if (!s_core_up.load()) {
    this->last_ok_ = false;
    this->last_error_ = "[code=STARTING] the hub is starting; repeat in a few seconds";
    this->last_reply_ = "{\"status\":\"error\",\"code\":\"STARTING\",\"message\":\"the hub is starting\"}";
    return;
  }
  this->cache_.clear();
  this->cache_.shrink_to_fit();
  // a config save / rule evaluation can block the loop task for seconds (flash): keep the task watchdog out of it
  const bool wdt_sub = esp_task_wdt_status(nullptr) == ESP_OK;
  if (wdt_sub) esp_task_wdt_delete(nullptr);
  this->last_reply_ = this->command(json);
  if (wdt_sub) esp_task_wdt_add(nullptr);
  if (changing) version_kick();
  cJSON *r = cJSON_Parse(this->last_reply_.c_str());
  if (r == nullptr) {
    this->last_ok_ = false;
    this->last_error_ = "device reply is not JSON";
    return;
  }
  const cJSON *d = cJSON_GetObjectItem(r, "data");
  const char *st = cJSON_GetStringValue(cJSON_GetObjectItem(r, "status"));
  const char *res = d ? cJSON_GetStringValue(cJSON_GetObjectItem(d, "result")) : nullptr;
  const cJSON *code = d ? cJSON_GetObjectItem(d, "code") : nullptr;
  if ((st && !strcmp(st, "error")) || (res && !strcmp(res, "error")) || (cJSON_IsNumber(code) && code->valueint >= 400)) {
    this->last_ok_ = false;
    const char *m = d ? cJSON_GetStringValue(cJSON_GetObjectItem(d, "message")) : nullptr;
    if (m == nullptr) m = cJSON_GetStringValue(cJSON_GetObjectItem(r, "message"));
    this->last_error_ = m ? m : "command failed";
    // HA only receives the error text, so the machine-readable parts go in front of it:
    // "[field=zone][code=ZONE_NOT_OFFERED] message" (each prefix only when the reply has it; code = string codes only)
    const char *f = d ? cJSON_GetStringValue(cJSON_GetObjectItem(d, "field")) : nullptr;
    const char *c = d ? cJSON_GetStringValue(cJSON_GetObjectItem(d, "code")) : nullptr;
    if (c == nullptr) c = cJSON_GetStringValue(cJSON_GetObjectItem(r, "code"));
    std::string pre;
    if (f != nullptr && f[0]) pre += std::string("[field=") + f + "]";
    if (c != nullptr && c[0]) pre += std::string("[code=") + c + "]";
    if (!pre.empty()) this->last_error_ = pre + " " + this->last_error_;
  }
  cJSON_Delete(r);
}

void RBgridComponent::fill_reply(JsonObject root) {
  root["ok"] = this->last_ok_;
  root["schema"] = 1;
  root["config_version"] = this->version_;
  if (this->part_req_ >= 0) {   // a cached part
    size_t parts = (this->cache_.size() + PART_RAW - 1) / PART_RAW, off = (size_t) this->part_req_ * PART_RAW;
    root["rid"] = this->cache_rid_;
    root["parts"] = parts;
    root["part"] = this->part_req_;
    root["bytes"] = this->cache_.size();
    root["b64"] = b64(this->cache_.data() + off, std::min(PART_RAW, this->cache_.size() - off));
    this->cache_ms_ = millis();
    this->part_req_ = -1;
    return;
  }
  if (this->last_reply_.size() > REPLY_INLINE_MAX) {   // too large for one response: part 0 now, the rest on request
    this->cache_ = std::move(this->last_reply_);
    this->last_reply_.clear();
    this->cache_rid_ = this->cache_rid_ + 1 + (esp_random() & 0xFFFF);
    this->cache_ms_ = millis();
    size_t parts = (this->cache_.size() + PART_RAW - 1) / PART_RAW;
    root["rid"] = this->cache_rid_;
    root["parts"] = parts;
    root["part"] = 0;
    root["bytes"] = this->cache_.size();
    {   // the device reply's type, as a plain reply carries it
      const char *t = strstr(this->cache_.c_str(), "\"type\":\"");
      if (t != nullptr && t - this->cache_.c_str() < 256) {
        t += 8;
        const char *e = strchr(t, '"');
        if (e != nullptr && e - t < 40) root["type"] = std::string(t, e - t);
      }
    }
    root["b64"] = b64(this->cache_.data(), std::min(PART_RAW, this->cache_.size()));
    return;
  }
  JsonDocument doc;
  if (deserializeJson(doc, this->last_reply_) == DeserializationError::Ok) {
    if (doc["type"].is<const char *>()) root["type"] = doc["type"].as<const char *>();
    root["data"] = doc.as<JsonVariantConst>();
  } else {
    root["data"] = this->last_reply_;
  }
  this->last_reply_.clear();
  this->last_reply_.shrink_to_fit();
}

// One HA event "esphome.rbgrid_event" {kind, level, message}. Sent only while HA is connected (the device keeps the
// line in its own event log either way).
void RBgridComponent::fire_event_(const char *msg, bool fail, uint32_t seq) {
#ifdef USE_API
  if (api::global_api_server == nullptr || !api::global_api_server->is_connected()) return;
  api::HomeassistantActionRequest req;
  req.service = StringRef("esphome.rbgrid_event");
  req.is_event = true;
  const char *kind = event_kind(msg, fail);
  req.data.init(4);
  auto &k = req.data.emplace_back();
  k.key = StringRef("kind");
  k.value = StringRef(kind);
  auto &l = req.data.emplace_back();
  l.key = StringRef("level");
  // a node the user disabled is not a failure; diag lines are detail
  l.value = StringRef(!strcmp(kind, "node_disabled") ? "event" : fail ? "fail" : (!strcmp(kind, "diag") ? "debug" : "event"));
  auto &m = req.data.emplace_back();
  m.key = StringRef("message");
  m.value = StringRef(msg);
  char seqs[12];
  snprintf(seqs, sizeof(seqs), "%lu", (unsigned long) seq);
  auto &q = req.data.emplace_back();
  q.key = StringRef("seq");
  q.value = StringRef(seqs);
  api::global_api_server->send_homeassistant_action(req);
#endif
}

void RBgridComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "Flash layout: %s", RBGRID_ESPHOME_LAYOUT_TAG);
  {
    nvs_stats_t st{};
    if (nvs_get_stats(NVS_DEFAULT_PART_NAME, &st) == ESP_OK)
      ESP_LOGCONFIG(TAG, "NVS (shared with ESPHome): %u of %u entries used, %u namespaces", (unsigned) st.used_entries,
                    (unsigned) st.total_entries, (unsigned) st.namespace_count);
  }
  ESP_LOGCONFIG(TAG, "RBgrid core (hosted), NVS partition: %s, point slots: %u", rbgrid_nvs_partition(),
                (unsigned) this->slots_.size());
  LOG_SENSOR("  ", "Power", this->power_);
  LOG_SENSOR("  ", "Energy in", this->energy_in_);
  LOG_SENSOR("  ", "Energy out", this->energy_out_);
  LOG_SENSOR("  ", "Cost total", this->cost_total_);
  LOG_SENSOR("  ", "Revenue total", this->revenue_total_);
  LOG_TEXT_SENSOR("  ", "Tariff zone", this->tariff_zone_);
  ESP_LOGCONFIG(TAG, "  Money entities labelled: %s", this->currency_.c_str());
}

}  // namespace rbgrid
}  // namespace esphome
