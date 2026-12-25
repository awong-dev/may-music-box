#ifndef CONFIG_MODE_H_
#define CONFIG_MODE_H_

// Config mode: the box becomes a WiFi access point and serves a small web
// page for uploading firmware (OTA) and audio files, changing the volume
// and the access point's name and password, and inspecting or setting
// stored options.
//
// Config mode always runs from the factory image; see boot_mode.h.

// Starts the access point and the web server and returns; the server runs
// on its own task. Config mode ends with a restart, either requested from
// the web page or by the caller through boot_mode_leave_config().
void config_mode_start();

// True while a firmware or audio upload is being written. Config mode
// should not be left in the middle of one.
bool config_mode_busy();

// True once the web server has seen no requests for a long while.
bool config_mode_idle_expired();

#endif  // CONFIG_MODE_H_
