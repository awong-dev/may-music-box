#include "config_mode.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <iterator>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#include "boot_mode.h"
#include "settings.h"
#include "song.h"

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

namespace {

const char* TAG = "config";

constexpr size_t kUploadChunkBytes = 4096;

// Leave config mode after this long without a request.
constexpr int64_t kIdleTimeoutUs = 10LL * 60 * 1000 * 1000;

std::atomic<int64_t> g_last_activity_us{0};
std::atomic<bool> g_busy{false};

void note_activity() {
  g_last_activity_us = esp_timer_get_time();
}

// Marks an upload in progress for as long as it is alive.
struct BusyScope {
  BusyScope() { g_busy = true; }
  ~BusyScope() { g_busy = false; note_activity(); }
};

void start_access_point() {
  // WiFi keeps its own calibration data in NVS.
  if (!settings_init()) {
    ESP_LOGE(TAG, "NVS unavailable; WiFi may fail to start.");
  }

  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  esp_netif_t* ap_netif = esp_netif_create_default_wifi_ap();

  // Use 192.168.0.1 rather than the default 192.168.4.1. The address can
  // only be changed while the DHCP server is stopped; it hands out leases
  // from the new subnet once restarted.
  esp_netif_ip_info_t ip_info = {};
  esp_netif_set_ip4_addr(&ip_info.ip, 192, 168, 0, 1);
  esp_netif_set_ip4_addr(&ip_info.gw, 192, 168, 0, 1);
  esp_netif_set_ip4_addr(&ip_info.netmask, 255, 255, 255, 0);
  ESP_ERROR_CHECK(esp_netif_dhcps_stop(ap_netif));
  ESP_ERROR_CHECK(esp_netif_set_ip_info(ap_netif, &ip_info));
  ESP_ERROR_CHECK(esp_netif_dhcps_start(ap_netif));

  wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init_config));

  const WifiSettings settings = settings_wifi();
  wifi_config_t wifi_config = {};
  strlcpy(reinterpret_cast<char*>(wifi_config.ap.ssid), settings.ssid,
          sizeof(wifi_config.ap.ssid));
  wifi_config.ap.ssid_len = strlen(settings.ssid);
  strlcpy(reinterpret_cast<char*>(wifi_config.ap.password), settings.password,
          sizeof(wifi_config.ap.password));
  wifi_config.ap.channel = 1;
  wifi_config.ap.max_connection = 2;
  // Accept WPA3 where the client supports it and WPA2 otherwise.
  wifi_config.ap.authmode = WIFI_AUTH_WPA2_WPA3_PSK;
  wifi_config.ap.pmf_cfg.required = false;

  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_LOGI(TAG, "Access point '%s' started.", settings.ssid);
}

// Leaves config mode shortly after returning, so the HTTP response can be
// sent first.
void leave_soon() {
  xTaskCreate([](void*) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    boot_mode_leave_config();
  }, "leave", 4096, nullptr, 5, nullptr);
}

// Receives up to |len| bytes of the request body, retrying on timeouts.
// Returns the number of bytes received, or <= 0 on error.
int receive_chunk(httpd_req_t* req, char* buf, size_t len) {
  for (int retries = 0; retries < 5; ++retries) {
    const int received = httpd_req_recv(req, buf, len);
    if (received != HTTPD_SOCK_ERR_TIMEOUT) {
      return received;
    }
  }
  return HTTPD_SOCK_ERR_TIMEOUT;
}

// Reads a small request body into |buf| as a NUL-terminated string.
bool read_body(httpd_req_t* req, char* buf, size_t buf_size) {
  if (req->content_len >= buf_size) {
    return false;
  }
  size_t have = 0;
  while (have < req->content_len) {
    const int received = receive_chunk(req, buf + have, req->content_len - have);
    if (received <= 0) {
      return false;
    }
    have += received;
  }
  buf[have] = '\0';
  return true;
}

// Splits |text| at the first newline, terminating the first line. Returns
// the rest, or nullptr if there is no newline.
char* split_line(char* text) {
  char* newline = strchr(text, '\n');
  if (newline == nullptr) {
    return nullptr;
  }
  *newline = '\0';
  return newline + 1;
}

// Appends |text| to the JSON string in |out|, escaping it. Characters that
// would need a \u escape are dropped.
void append_json_string(char* out, size_t out_size, const char* text) {
  size_t len = strlen(out);
  for (const char* p = text; *p != '\0' && len + 3 < out_size; ++p) {
    const unsigned char c = static_cast<unsigned char>(*p);
    if (c == '"' || c == '\\') {
      out[len++] = '\\';
      out[len++] = c;
    } else if (c >= 0x20) {
      out[len++] = c;
    }
  }
  out[len] = '\0';
}

esp_err_t bad_request(httpd_req_t* req, const char* message) {
  return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, message);
}

esp_err_t server_error(httpd_req_t* req, const char* message) {
  return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, message);
}

esp_err_t handle_index(httpd_req_t* req) {
  note_activity();
  httpd_resp_set_type(req, "text/html");
  // The embedded text file is NUL-terminated; do not send the terminator.
  return httpd_resp_send(req, index_html_start,
                         index_html_end - index_html_start - 1);
}

esp_err_t handle_status(httpd_req_t* req) {
  note_activity();
  const esp_app_desc_t* app = esp_app_get_description();
  const esp_partition_t* running = esp_ota_get_running_partition();

  // Version of whatever firmware is in the OTA slot, if any.
  esp_app_desc_t ota_desc = {};
  const esp_partition_t* ota = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  const bool have_ota =
      ota != nullptr && esp_ota_get_partition_description(ota, &ota_desc) == ESP_OK;

  const WifiSettings wifi = settings_wifi();
  const TitleSetting title = settings_title();

  char json[1024];
  snprintf(json, sizeof(json), "{\"title\":\"");
  append_json_string(json, sizeof(json), title.text);
  strlcat(json, "\",\"version\":\"", sizeof(json));
  append_json_string(json, sizeof(json), app->version);
  strlcat(json, "\",\"running\":\"", sizeof(json));
  append_json_string(json, sizeof(json), running ? running->label : "?");
  strlcat(json, "\",\"ota_version\":\"", sizeof(json));
  append_json_string(json, sizeof(json), have_ota ? ota_desc.version : "");
  strlcat(json, "\",\"ssid\":\"", sizeof(json));
  append_json_string(json, sizeof(json), wifi.ssid);

  size_t len = strlen(json);
  len += snprintf(json + len, sizeof(json) - len,
                  "\",\"use_ota\":%s,\"volume\":%d,\"levels\":%d,\"songs\":[",
                  settings_use_ota() ? "true" : "false",
                  settings_volume_level(), kNumVolumeLevels);
  const ButtonMap buttons = settings_button_map();
  for (int i = 0; i < kNumColors && len < sizeof(json); ++i) {
    char path[64];
    snprintf(path, sizeof(path), "/sdcard/%s.mp3", kSongNames[i]);
    struct stat st;
    const long size = (stat(path, &st) == 0) ? static_cast<long>(st.st_size) : -1;
    len += snprintf(json + len, sizeof(json) - len,
                    "%s{\"name\":\"%s\",\"color\":\"%s\",\"button\":%d,\"size\":%ld}",
                    i == 0 ? "" : ",", kSongNames[i], kColorNames[i],
                    buttons.button[i], size);
  }
  strlcat(json, "]}", sizeof(json));

  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

// Body is the new level as a decimal number.
esp_err_t handle_volume(httpd_req_t* req) {
  note_activity();
  char body[8];
  if (!read_body(req, body, sizeof(body))) {
    return bad_request(req, "Bad request");
  }
  const int level = atoi(body);
  if (level < 1 || level > kNumVolumeLevels) {
    return bad_request(req, "Volume level out of range");
  }
  if (settings_set_volume_level(level) != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Volume saved.");
}

// Body is the raw firmware image. It is written to the OTA slot; the
// factory image, which is what is running, is never touched.
esp_err_t handle_ota(httpd_req_t* req) {
  BusyScope busy;
  const esp_partition_t* target = esp_partition_find_first(
      ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
  if (target == nullptr || target == esp_ota_get_running_partition()) {
    return server_error(req, "Firmware can only be updated from the factory image");
  }
  if (req->content_len == 0 || req->content_len > target->size) {
    return bad_request(req, "Bad firmware size");
  }

  // The slot is about to hold a partial image. Make sure nothing tries to
  // boot it if the upload does not finish.
  settings_set_use_ota(false);

  esp_ota_handle_t ota = 0;
  if (esp_ota_begin(target, OTA_SIZE_UNKNOWN, &ota) != ESP_OK) {
    return server_error(req, "OTA begin failed");
  }
  char* buf = static_cast<char*>(malloc(kUploadChunkBytes));
  if (buf == nullptr) {
    esp_ota_abort(ota);
    return server_error(req, "Out of memory");
  }

  size_t remaining = req->content_len;
  bool ok = true;
  while (ok && remaining > 0) {
    const int received = receive_chunk(req, buf, std::min(remaining, kUploadChunkBytes));
    if (received <= 0 || esp_ota_write(ota, buf, received) != ESP_OK) {
      ok = false;
      break;
    }
    remaining -= received;
    note_activity();
  }
  free(buf);

  if (!ok) {
    esp_ota_abort(ota);
    return server_error(req, "Upload failed");
  }
  // esp_ota_end() verifies the image checksum.
  if (esp_ota_end(ota) != ESP_OK) {
    return bad_request(req, "Not a valid firmware image");
  }
  // Refuse firmware built for some other project.
  esp_app_desc_t desc = {};
  if (esp_ota_get_partition_description(target, &desc) != ESP_OK
      || strcmp(desc.project_name, esp_app_get_description()->project_name) != 0) {
    return bad_request(req, "This firmware is not for the music box");
  }
  if (esp_ota_set_boot_partition(target) != ESP_OK
      || settings_set_use_ota(true) != ESP_OK) {
    return server_error(req, "Could not select the new firmware");
  }

  ESP_LOGI(TAG, "Firmware %s written. Restarting.", desc.version);
  httpd_resp_sendstr(req, "Firmware updated. Restarting.");
  leave_soon();
  return ESP_OK;
}

// PUT /api/audio/<song>. Body is the raw MP3. It is written to a temporary
// file and renamed over the old song only once the upload is complete.
esp_err_t handle_audio(httpd_req_t* req) {
  BusyScope busy;
  static constexpr char kPrefix[] = "/api/audio/";
  const char* song = req->uri + strlen(kPrefix);
  const bool known = std::any_of(std::begin(kSongNames), std::end(kSongNames),
      [song](const char* name) { return strcmp(name, song) == 0; });
  if (!known) {
    return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Unknown song");
  }
  if (req->content_len < 4) {
    return bad_request(req, "Empty file");
  }

  char final_path[64];
  char temp_path[64];
  snprintf(final_path, sizeof(final_path), "/sdcard/%s.mp3", song);
  snprintf(temp_path, sizeof(temp_path), "/sdcard/%s.tmp", song);

  FILE* file = fopen(temp_path, "wb");
  if (file == nullptr) {
    return server_error(req, "Cannot write to the SD card");
  }
  char* buf = static_cast<char*>(malloc(kUploadChunkBytes));
  bool ok = (buf != nullptr);
  bool is_mp3 = true;

  size_t remaining = req->content_len;
  bool first_chunk = true;
  while (ok && remaining > 0) {
    const int received = receive_chunk(req, buf, std::min(remaining, kUploadChunkBytes));
    if (received <= 0) {
      ok = false;
      break;
    }
    if (first_chunk && received >= 3) {
      // The decoder only handles MP3: expect an ID3 tag or a frame sync.
      const auto* bytes = reinterpret_cast<const unsigned char*>(buf);
      is_mp3 = (memcmp(buf, "ID3", 3) == 0)
          || (bytes[0] == 0xFF && (bytes[1] & 0xE0) == 0xE0);
      if (!is_mp3) {
        break;
      }
    }
    first_chunk = false;
    if (fwrite(buf, 1, received, file) != static_cast<size_t>(received)) {
      ok = false;
      break;
    }
    remaining -= received;
    note_activity();
  }
  free(buf);
  ok = (fclose(file) == 0) && ok && is_mp3;

  if (ok) {
    // FAT cannot rename over an existing file.
    unlink(final_path);
    ok = (rename(temp_path, final_path) == 0);
  }
  if (!ok) {
    unlink(temp_path);
    return is_mp3 ? server_error(req, "Upload failed")
                  : bad_request(req, "That is not an MP3 file");
  }
  return httpd_resp_sendstr(req, "Song updated.");
}

// Body is "<name>\n<password>". Applies the next time config mode starts.
esp_err_t handle_wifi(httpd_req_t* req) {
  note_activity();
  char body[kMaxSsidLen + kMaxWifiPasswordLen + 2];
  if (!read_body(req, body, sizeof(body))) {
    return bad_request(req, "Bad request");
  }
  const char* ssid = body;
  const char* password = split_line(body);
  if (password == nullptr || !settings_valid_wifi(ssid, password)) {
    return bad_request(req, "Name must be 1-32 characters, password 8-63");
  }
  if (settings_set_wifi(ssid, password) != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Saved. Applies next time config mode starts.");
}

// Body is one digit per color, in color order: the button, 1 to 6, that
// plays that color. Applies from the next restart.
esp_err_t handle_buttons(httpd_req_t* req) {
  note_activity();
  char body[kNumColors + 1];
  if (!read_body(req, body, sizeof(body)) || strlen(body) != kNumColors) {
    return bad_request(req, "Bad request");
  }
  ButtonMap map;
  for (int i = 0; i < kNumColors; ++i) {
    map.button[i] = body[i] - '0';
  }
  if (!settings_valid_button_map(map)) {
    return bad_request(req, "Give each color a different button, 1 to 6");
  }
  if (settings_set_button_map(map) != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Buttons saved.");
}

// Body is the new title for the web page. Empty restores the default.
esp_err_t handle_title(httpd_req_t* req) {
  note_activity();
  char body[kMaxTitleLen + 1];
  if (!read_body(req, body, sizeof(body))) {
    return bad_request(req, "Name must be at most 48 characters");
  }
  if (strchr(body, '\n') != nullptr || strchr(body, '\r') != nullptr) {
    return bad_request(req, "Name must be a single line");
  }
  if (settings_set_title(body) != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Name saved.");
}

// Body is "<key>\n<type>\n<value>", where type is int, str or del.
esp_err_t handle_option(httpd_req_t* req) {
  note_activity();
  char body[512];
  if (!read_body(req, body, sizeof(body))) {
    return bad_request(req, "Bad request");
  }
  const char* key = body;
  char* type = split_line(body);
  char* value = type ? split_line(type) : nullptr;
  if (value == nullptr) {
    return bad_request(req, "Bad request");
  }

  esp_err_t err;
  if (strcmp(type, "int") == 0) {
    char* end = nullptr;
    const long number = strtol(value, &end, 10);
    if (end == value || *end != '\0') {
      return bad_request(req, "Value is not a whole number");
    }
    err = settings_set_option_int(key, static_cast<int32_t>(number));
  } else if (strcmp(type, "str") == 0) {
    err = settings_set_option_str(key, value);
  } else if (strcmp(type, "del") == 0) {
    err = settings_erase_option(key);
  } else {
    return bad_request(req, "Unknown type");
  }

  if (err == ESP_ERR_INVALID_ARG) {
    return bad_request(req, "Key must be 1-15 characters");
  }
  if (err != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Option saved.");
}

esp_err_t handle_nvs(httpd_req_t* req) {
  note_activity();
  httpd_resp_set_type(req, "text/plain");
  settings_dump([](void* ctx, const char* text) {
    // An empty chunk would end the response.
    if (text[0] == '\0') {
      return true;
    }
    return httpd_resp_sendstr_chunk(static_cast<httpd_req_t*>(ctx), text) == ESP_OK;
  }, req);
  return httpd_resp_sendstr_chunk(req, nullptr);
}

esp_err_t handle_revert(httpd_req_t* req) {
  note_activity();
  if (settings_set_use_ota(false) != ESP_OK) {
    return server_error(req, "Save failed");
  }
  return httpd_resp_sendstr(req, "Factory firmware will be used from the next restart.");
}

esp_err_t handle_exit(httpd_req_t* req) {
  note_activity();
  httpd_resp_sendstr(req, "Leaving config mode.");
  leave_soon();
  return ESP_OK;
}

void start_web_server() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.stack_size = 8 * 1024;
  config.max_uri_handlers = 16;
  config.uri_match_fn = httpd_uri_match_wildcard;
  // Uploads over a slow link can stall for a while between chunks.
  config.recv_wait_timeout = 15;

  httpd_handle_t server = nullptr;
  ESP_ERROR_CHECK(httpd_start(&server, &config));

  static const httpd_uri_t kRoutes[] = {
    {.uri = "/", .method = HTTP_GET, .handler = handle_index, .user_ctx = nullptr},
    {.uri = "/api/status", .method = HTTP_GET, .handler = handle_status, .user_ctx = nullptr},
    {.uri = "/api/nvs", .method = HTTP_GET, .handler = handle_nvs, .user_ctx = nullptr},
    {.uri = "/api/volume", .method = HTTP_POST, .handler = handle_volume, .user_ctx = nullptr},
    {.uri = "/api/ota", .method = HTTP_POST, .handler = handle_ota, .user_ctx = nullptr},
    {.uri = "/api/audio/*", .method = HTTP_PUT, .handler = handle_audio, .user_ctx = nullptr},
    {.uri = "/api/wifi", .method = HTTP_POST, .handler = handle_wifi, .user_ctx = nullptr},
    {.uri = "/api/buttons", .method = HTTP_POST, .handler = handle_buttons, .user_ctx = nullptr},
    {.uri = "/api/title", .method = HTTP_POST, .handler = handle_title, .user_ctx = nullptr},
    {.uri = "/api/option", .method = HTTP_POST, .handler = handle_option, .user_ctx = nullptr},
    {.uri = "/api/revert", .method = HTTP_POST, .handler = handle_revert, .user_ctx = nullptr},
    {.uri = "/api/exit", .method = HTTP_POST, .handler = handle_exit, .user_ctx = nullptr},
  };
  for (const auto& route : kRoutes) {
    ESP_ERROR_CHECK(httpd_register_uri_handler(server, &route));
  }
  ESP_LOGI(TAG, "Web server started.");
}

}  // namespace

void config_mode_start() {
  note_activity();
  start_access_point();
  start_web_server();
}

bool config_mode_busy() {
  return g_busy;
}

bool config_mode_idle_expired() {
  return esp_timer_get_time() - g_last_activity_us > kIdleTimeoutUs;
}
