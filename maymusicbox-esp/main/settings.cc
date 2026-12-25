#include "settings.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <algorithm>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace {

const char* TAG = "settings";

constexpr char kNamespace[] = "musicbox";
constexpr char kOptionNamespace[] = "opt";

constexpr char kVolumeKey[] = "vol_level";
constexpr char kSsidKey[] = "ap_ssid";
constexpr char kPasswordKey[] = "ap_pass";
constexpr char kUseOtaKey[] = "use_ota";
constexpr char kTitleKey[] = "title";
constexpr char kButtonMapKey[] = "btn_map";

constexpr char kDefaultSsid[] = "maymusicbox";
constexpr char kDefaultPassword[] = "maymusicbox";
constexpr char kDefaultTitle[] = "May Music Box";

// RAII handle. is_open() is false if NVS is unusable or, for read-only
// access, if the namespace has never been written.
class Nvs {
 public:
  Nvs(const char* name_space, nvs_open_mode_t mode) {
    if (settings_init()) {
      open_ = (nvs_open(name_space, mode, &handle_) == ESP_OK);
    }
  }
  ~Nvs() {
    if (open_) {
      nvs_close(handle_);
    }
  }
  Nvs(const Nvs&) = delete;
  Nvs& operator=(const Nvs&) = delete;

  bool is_open() const { return open_; }
  nvs_handle_t handle() const { return handle_; }

  // Commits if |err| is ESP_OK. Returns the first error.
  esp_err_t commit(esp_err_t err) {
    if (!open_) {
      return ESP_ERR_NVS_NOT_INITIALIZED;
    }
    return err == ESP_OK ? nvs_commit(handle_) : err;
  }

 private:
  bool open_ = false;
  nvs_handle_t handle_ = 0;
};

bool valid_option_key(const char* key) {
  const size_t len = strlen(key);
  return len >= 1 && len <= kMaxOptionKeyLen;
}

const char* type_name(nvs_type_t type) {
  switch (type) {
    case NVS_TYPE_U8: return "u8";
    case NVS_TYPE_I8: return "i8";
    case NVS_TYPE_U16: return "u16";
    case NVS_TYPE_I16: return "i16";
    case NVS_TYPE_U32: return "u32";
    case NVS_TYPE_I32: return "i32";
    case NVS_TYPE_U64: return "u64";
    case NVS_TYPE_I64: return "i64";
    case NVS_TYPE_STR: return "str";
    case NVS_TYPE_BLOB: return "blob";
    default: return "?";
  }
}

// Emits the value of one entry. Returns false if |emit| asked to stop.
bool dump_value(nvs_handle_t handle, const nvs_entry_info_t& info,
                SettingsDumpFn emit, void* ctx) {
  char text[32];
  switch (info.type) {
#define DUMP_INT(TYPE, CTYPE, GETTER, FORMAT) \
    case TYPE: { \
      CTYPE value = 0; \
      GETTER(handle, info.key, &value); \
      snprintf(text, sizeof(text), "%" FORMAT, value); \
      return emit(ctx, text); \
    }
    DUMP_INT(NVS_TYPE_U8, uint8_t, nvs_get_u8, PRIu8)
    DUMP_INT(NVS_TYPE_I8, int8_t, nvs_get_i8, PRId8)
    DUMP_INT(NVS_TYPE_U16, uint16_t, nvs_get_u16, PRIu16)
    DUMP_INT(NVS_TYPE_I16, int16_t, nvs_get_i16, PRId16)
    DUMP_INT(NVS_TYPE_U32, uint32_t, nvs_get_u32, PRIu32)
    DUMP_INT(NVS_TYPE_I32, int32_t, nvs_get_i32, PRId32)
    DUMP_INT(NVS_TYPE_U64, uint64_t, nvs_get_u64, PRIu64)
    DUMP_INT(NVS_TYPE_I64, int64_t, nvs_get_i64, PRId64)
#undef DUMP_INT

    case NVS_TYPE_STR: {
      size_t size = 0;
      if (nvs_get_str(handle, info.key, nullptr, &size) != ESP_OK || size == 0) {
        return emit(ctx, "");
      }
      char* value = static_cast<char*>(malloc(size));
      if (value == nullptr) {
        return emit(ctx, "(out of memory)");
      }
      nvs_get_str(handle, info.key, value, &size);
      const bool keep_going = emit(ctx, value);
      free(value);
      return keep_going;
    }

    case NVS_TYPE_BLOB: {
      size_t size = 0;
      if (nvs_get_blob(handle, info.key, nullptr, &size) != ESP_OK || size == 0) {
        return emit(ctx, "");
      }
      uint8_t* value = static_cast<uint8_t*>(malloc(size));
      if (value == nullptr) {
        return emit(ctx, "(out of memory)");
      }
      nvs_get_blob(handle, info.key, value, &size);
      bool keep_going = true;
      for (size_t i = 0; keep_going && i < size; ++i) {
        snprintf(text, sizeof(text), "%02x", value[i]);
        keep_going = emit(ctx, text);
      }
      free(value);
      return keep_going;
    }

    default:
      return emit(ctx, "(unknown type)");
  }
}

}  // namespace

bool settings_init() {
  static bool tried = false;
  static bool ok = false;
  if (!tried) {
    tried = true;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      // NVS only holds settings, all of which have defaults.
      nvs_flash_erase();
      err = nvs_flash_init();
    }
    ok = (err == ESP_OK);
    if (!ok) {
      ESP_LOGE(TAG, "NVS init failed: %d. Settings will not be saved.", err);
    }
  }
  return ok;
}

int settings_volume_level() {
  Nvs nvs(kNamespace, NVS_READONLY);
  uint8_t level = kDefaultVolumeLevel;
  if (!nvs.is_open() || nvs_get_u8(nvs.handle(), kVolumeKey, &level) != ESP_OK) {
    return kDefaultVolumeLevel;
  }
  return std::clamp<int>(level, 1, kNumVolumeLevels);
}

esp_err_t settings_set_volume_level(int level) {
  level = std::clamp(level, 1, kNumVolumeLevels);
  Nvs nvs(kNamespace, NVS_READWRITE);
  return nvs.commit(nvs.is_open()
      ? nvs_set_u8(nvs.handle(), kVolumeKey, static_cast<uint8_t>(level))
      : ESP_FAIL);
}

bool settings_valid_wifi(const char* ssid, const char* password) {
  const size_t ssid_len = strlen(ssid);
  const size_t password_len = strlen(password);
  return ssid_len >= 1 && ssid_len <= kMaxSsidLen
      && password_len >= kMinWifiPasswordLen && password_len <= kMaxWifiPasswordLen;
}

WifiSettings settings_wifi() {
  WifiSettings settings = {};
  strlcpy(settings.ssid, kDefaultSsid, sizeof(settings.ssid));
  strlcpy(settings.password, kDefaultPassword, sizeof(settings.password));

  Nvs nvs(kNamespace, NVS_READONLY);
  if (!nvs.is_open()) {
    return settings;
  }
  WifiSettings stored = {};
  size_t ssid_size = sizeof(stored.ssid);
  size_t password_size = sizeof(stored.password);
  if (nvs_get_str(nvs.handle(), kSsidKey, stored.ssid, &ssid_size) == ESP_OK
      && nvs_get_str(nvs.handle(), kPasswordKey, stored.password, &password_size) == ESP_OK
      && settings_valid_wifi(stored.ssid, stored.password)) {
    settings = stored;
  }
  return settings;
}

esp_err_t settings_set_wifi(const char* ssid, const char* password) {
  if (!settings_valid_wifi(ssid, password)) {
    return ESP_ERR_INVALID_ARG;
  }
  Nvs nvs(kNamespace, NVS_READWRITE);
  if (!nvs.is_open()) {
    return ESP_FAIL;
  }
  esp_err_t err = nvs_set_str(nvs.handle(), kSsidKey, ssid);
  if (err == ESP_OK) {
    err = nvs_set_str(nvs.handle(), kPasswordKey, password);
  }
  return nvs.commit(err);
}

TitleSetting settings_title() {
  TitleSetting title = {};
  strlcpy(title.text, kDefaultTitle, sizeof(title.text));

  Nvs nvs(kNamespace, NVS_READONLY);
  if (!nvs.is_open()) {
    return title;
  }
  TitleSetting stored = {};
  size_t size = sizeof(stored.text);
  if (nvs_get_str(nvs.handle(), kTitleKey, stored.text, &size) == ESP_OK
      && stored.text[0] != '\0') {
    title = stored;
  }
  return title;
}

esp_err_t settings_set_title(const char* title) {
  if (strlen(title) > kMaxTitleLen) {
    return ESP_ERR_INVALID_ARG;
  }
  Nvs nvs(kNamespace, NVS_READWRITE);
  if (!nvs.is_open()) {
    return ESP_FAIL;
  }
  if (title[0] == '\0') {
    const esp_err_t err = nvs_erase_key(nvs.handle(), kTitleKey);
    return nvs.commit(err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err);
  }
  return nvs.commit(nvs_set_str(nvs.handle(), kTitleKey, title));
}

bool settings_valid_button_map(const ButtonMap& map) {
  unsigned seen = 0;
  for (uint8_t button : map.button) {
    if (button < 1 || button > kNumColors) {
      return false;
    }
    seen |= 1u << (button - 1);
  }
  // Every button assigned means none is assigned twice.
  return seen == (1u << kNumColors) - 1;
}

ButtonMap settings_button_map() {
  ButtonMap map;
  for (int i = 0; i < kNumColors; ++i) {
    map.button[i] = i + 1;
  }

  Nvs nvs(kNamespace, NVS_READONLY);
  if (!nvs.is_open()) {
    return map;
  }
  // Stored as one digit per color, such as "123456".
  char digits[kNumColors + 1] = {};
  size_t size = sizeof(digits);
  if (nvs_get_str(nvs.handle(), kButtonMapKey, digits, &size) != ESP_OK
      || strlen(digits) != kNumColors) {
    return map;
  }
  ButtonMap stored;
  for (int i = 0; i < kNumColors; ++i) {
    stored.button[i] = digits[i] - '0';
  }
  return settings_valid_button_map(stored) ? stored : map;
}

esp_err_t settings_set_button_map(const ButtonMap& map) {
  if (!settings_valid_button_map(map)) {
    return ESP_ERR_INVALID_ARG;
  }
  char digits[kNumColors + 1] = {};
  for (int i = 0; i < kNumColors; ++i) {
    digits[i] = '0' + map.button[i];
  }
  Nvs nvs(kNamespace, NVS_READWRITE);
  return nvs.commit(nvs.is_open()
      ? nvs_set_str(nvs.handle(), kButtonMapKey, digits)
      : ESP_FAIL);
}

bool settings_use_ota() {
  Nvs nvs(kNamespace, NVS_READONLY);
  uint8_t use_ota = 0;
  return nvs.is_open()
      && nvs_get_u8(nvs.handle(), kUseOtaKey, &use_ota) == ESP_OK
      && use_ota != 0;
}

esp_err_t settings_set_use_ota(bool use_ota) {
  Nvs nvs(kNamespace, NVS_READWRITE);
  return nvs.commit(nvs.is_open()
      ? nvs_set_u8(nvs.handle(), kUseOtaKey, use_ota ? 1 : 0)
      : ESP_FAIL);
}

int32_t settings_option_int(const char* key, int32_t default_value) {
  Nvs nvs(kOptionNamespace, NVS_READONLY);
  int32_t value = default_value;
  if (!nvs.is_open() || nvs_get_i32(nvs.handle(), key, &value) != ESP_OK) {
    return default_value;
  }
  return value;
}

bool settings_option_str(const char* key, char* out, size_t out_size) {
  Nvs nvs(kOptionNamespace, NVS_READONLY);
  if (!nvs.is_open()) {
    return false;
  }
  size_t size = 0;
  if (nvs_get_str(nvs.handle(), key, nullptr, &size) != ESP_OK || size > out_size) {
    return false;
  }
  return nvs_get_str(nvs.handle(), key, out, &size) == ESP_OK;
}

esp_err_t settings_set_option_int(const char* key, int32_t value) {
  if (!valid_option_key(key)) {
    return ESP_ERR_INVALID_ARG;
  }
  Nvs nvs(kOptionNamespace, NVS_READWRITE);
  if (!nvs.is_open()) {
    return ESP_FAIL;
  }
  // A key holds one type. Drop a string stored under the same name.
  nvs_erase_key(nvs.handle(), key);
  return nvs.commit(nvs_set_i32(nvs.handle(), key, value));
}

esp_err_t settings_set_option_str(const char* key, const char* value) {
  if (!valid_option_key(key)) {
    return ESP_ERR_INVALID_ARG;
  }
  Nvs nvs(kOptionNamespace, NVS_READWRITE);
  if (!nvs.is_open()) {
    return ESP_FAIL;
  }
  nvs_erase_key(nvs.handle(), key);
  return nvs.commit(nvs_set_str(nvs.handle(), key, value));
}

esp_err_t settings_erase_option(const char* key) {
  if (!valid_option_key(key)) {
    return ESP_ERR_INVALID_ARG;
  }
  Nvs nvs(kOptionNamespace, NVS_READWRITE);
  if (!nvs.is_open()) {
    return ESP_FAIL;
  }
  esp_err_t err = nvs_erase_key(nvs.handle(), key);
  if (err == ESP_ERR_NVS_NOT_FOUND) {
    err = ESP_OK;
  }
  return nvs.commit(err);
}

void settings_dump(SettingsDumpFn emit, void* ctx) {
  if (!settings_init()) {
    emit(ctx, "NVS is not available.\n");
    return;
  }

  nvs_iterator_t it = nullptr;
  esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, nullptr, NVS_TYPE_ANY, &it);
  bool keep_going = true;
  while (keep_going && err == ESP_OK) {
    nvs_entry_info_t info;
    nvs_entry_info(it, &info);

    char prefix[64];
    snprintf(prefix, sizeof(prefix), "%s/%s %s ",
             info.namespace_name, info.key, type_name(info.type));
    keep_going = emit(ctx, prefix);

    nvs_handle_t handle;
    if (keep_going && nvs_open(info.namespace_name, NVS_READONLY, &handle) == ESP_OK) {
      keep_going = dump_value(handle, info, emit, ctx);
      nvs_close(handle);
    }
    keep_going = keep_going && emit(ctx, "\n");

    err = nvs_entry_next(&it);
  }
  nvs_release_iterator(it);
}
