#include "boot_mode.h"

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"

#include "settings.h"

namespace {

const char* TAG = "boot";

// Survives esp_restart() but not a power cycle, so pulling the power always
// gets out of config mode. Holds garbage after power-on, hence the magic.
constexpr uint32_t kConfigRequestMagic = 0xC0F1600D;
RTC_NOINIT_ATTR uint32_t g_config_request;

bool running_from_factory() {
  const esp_partition_t* running = esp_ota_get_running_partition();
  return running != nullptr && running->subtype == ESP_PARTITION_SUBTYPE_APP_FACTORY;
}

const esp_partition_t* find_app(esp_partition_subtype_t subtype) {
  return esp_partition_find_first(ESP_PARTITION_TYPE_APP, subtype, nullptr);
}

// Selects the OTA firmware for the next boot if it is wanted and usable.
// Returns false, leaving the factory image selected, otherwise.
bool select_ota_firmware() {
  if (!settings_use_ota()) {
    return false;
  }
  const esp_partition_t* ota = find_app(ESP_PARTITION_SUBTYPE_APP_OTA_0);
  if (ota == nullptr) {
    return false;
  }

  // The bootloader marks firmware that failed to start as aborted and falls
  // back to the factory image. Do not send it round again.
  esp_ota_img_states_t state;
  if (esp_ota_get_state_partition(ota, &state) == ESP_OK
      && (state == ESP_OTA_IMG_ABORTED || state == ESP_OTA_IMG_INVALID)) {
    ESP_LOGE(TAG, "OTA firmware failed to start. Staying on factory firmware.");
    settings_set_use_ota(false);
    return false;
  }

  // Verifies the image before selecting it.
  if (esp_ota_set_boot_partition(ota) != ESP_OK) {
    ESP_LOGE(TAG, "OTA firmware is not valid. Staying on factory firmware.");
    settings_set_use_ota(false);
    return false;
  }
  return true;
}

}  // namespace

BootMode boot_mode_init() {
  const bool config_requested = (g_config_request == kConfigRequestMagic);
  g_config_request = 0;

  if (!running_from_factory()) {
    // New firmware starts on probation. Getting this far counts as working;
    // without this the bootloader reverts to the factory image.
    esp_ota_mark_app_valid_cancel_rollback();
    return BootMode::Normal;
  }

  if (config_requested) {
    ESP_LOGI(TAG, "Config mode requested.");
    return BootMode::Config;
  }

  // The factory image only runs normally when no OTA firmware is selected.
  // It can find itself booted anyway after power was lost in config mode.
  // A wake from deep sleep cannot be that case, so skip the check and keep
  // waking fast.
  if (esp_reset_reason() != ESP_RST_DEEPSLEEP && select_ota_firmware()) {
    ESP_LOGI(TAG, "Handing over to OTA firmware.");
    esp_restart();
  }
  return BootMode::Normal;
}

void boot_mode_enter_config() {
  g_config_request = kConfigRequestMagic;
  if (!running_from_factory()) {
    // Selecting the factory image erases the OTA selection. The factory
    // image selects the OTA firmware again when config mode ends.
    const esp_partition_t* factory = find_app(ESP_PARTITION_SUBTYPE_APP_FACTORY);
    if (factory == nullptr || esp_ota_set_boot_partition(factory) != ESP_OK) {
      ESP_LOGE(TAG, "Cannot select factory firmware. Config mode unavailable.");
      g_config_request = 0;
    }
  }
  esp_restart();
}

void boot_mode_leave_config() {
  if (running_from_factory()) {
    select_ota_firmware();
  }
  esp_restart();
}
