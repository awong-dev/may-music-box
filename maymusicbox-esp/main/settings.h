#ifndef SETTINGS_H_
#define SETTINGS_H_

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "song.h"

// Persistent settings, stored in NVS.
//
// There are two namespaces:
//
//  "musicbox"  Settings this firmware knows about: volume level, the config
//              mode WiFi name and password, and which firmware to boot.
//
//  "opt"       Free-form options. The config mode web page lives in the
//              factory image and cannot know about settings that a later
//              firmware adds. Instead it lets you set any key in this
//              namespace to an integer or a string, and firmware reads the
//              keys it cares about with settings_option_int() and
//              settings_option_str(). Keys are at most 15 characters.

// Initializes NVS. Safe to call more than once. Returns false if NVS is
// unusable, in which case every getter returns its default.
bool settings_init();

// Volume level, 1 (quiet) to kNumVolumeLevels (loud).
inline constexpr int kNumVolumeLevels = 5;
inline constexpr int kDefaultVolumeLevel = (kNumVolumeLevels + 1) / 2;
int settings_volume_level();
esp_err_t settings_set_volume_level(int level);

// Config mode access point. WiFi limits: name 1 to 32 bytes; WPA2/WPA3
// password 8 to 63 bytes.
inline constexpr size_t kMaxSsidLen = 32;
inline constexpr size_t kMinWifiPasswordLen = 8;
inline constexpr size_t kMaxWifiPasswordLen = 63;
struct WifiSettings {
  char ssid[kMaxSsidLen + 1];
  char password[kMaxWifiPasswordLen + 1];
};
bool settings_valid_wifi(const char* ssid, const char* password);
WifiSettings settings_wifi();
esp_err_t settings_set_wifi(const char* ssid, const char* password);

// Name shown at the top of the config web page. 1 to kMaxTitleLen bytes.
inline constexpr size_t kMaxTitleLen = 48;
struct TitleSetting {
  char text[kMaxTitleLen + 1];
};
TitleSetting settings_title();
// An empty title restores the default.
esp_err_t settings_set_title(const char* title);

// Which button plays each color. Boards are not all wired alike, so the
// button for a color can be reassigned. Buttons are numbered 1 to
// kNumColors in wiring order (GPIO 36, 39, 34, 35, 32, 33); by default
// button 1 is the first color, red, and so on. Each button is used once.
struct ButtonMap {
  uint8_t button[kNumColors];  // Indexed by SongColor; values 1..kNumColors.
};
bool settings_valid_button_map(const ButtonMap& map);
ButtonMap settings_button_map();
esp_err_t settings_set_button_map(const ButtonMap& map);

// Whether the factory image should hand over to the firmware in the OTA
// slot. Set after a successful firmware upload.
bool settings_use_ota();
esp_err_t settings_set_use_ota(bool use_ota);

// Free-form options in the "opt" namespace. See the comment at the top.
inline constexpr size_t kMaxOptionKeyLen = 15;
int32_t settings_option_int(const char* key, int32_t default_value);
// Copies the option into |out| and returns true, or returns false and leaves
// |out| alone if the option is not set or does not fit.
bool settings_option_str(const char* key, char* out, size_t out_size);
esp_err_t settings_set_option_int(const char* key, int32_t value);
esp_err_t settings_set_option_str(const char* key, const char* value);
esp_err_t settings_erase_option(const char* key);

// Writes every entry in NVS, from every namespace, as lines of text:
//   <namespace>/<key> <type> <value>
// Blobs are written in hex. |emit| is called with pieces of the text and
// returns false to stop early.
using SettingsDumpFn = bool (*)(void* ctx, const char* text);
void settings_dump(SettingsDumpFn emit, void* ctx);

#endif  // SETTINGS_H_
