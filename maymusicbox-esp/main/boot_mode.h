#ifndef BOOT_MODE_H_
#define BOOT_MODE_H_

// Decides what this boot should do, and moves between the factory image and
// the firmware in the OTA slot.
//
// Flash holds two copies of the firmware: the factory image, written only
// over serial, and one OTA slot, written by config mode. Config mode always
// runs from the factory image, because firmware cannot overwrite the slot
// it is running from and because that keeps the updater out of reach of a
// bad update.

enum class BootMode {
  Normal,  // Play music.
  Config,  // Run the config mode access point and web server.
};

// Call first thing in app_main(). May restart the chip instead of returning:
// the factory image hands over to the OTA firmware when that is selected.
BootMode boot_mode_init();

// Restarts into config mode. From the OTA firmware this first selects the
// factory image. Does not return.
[[noreturn]] void boot_mode_enter_config();

// Leaves config mode: restarts into normal operation, from the OTA firmware
// if that is selected. Does not return.
[[noreturn]] void boot_mode_leave_config();

#endif  // BOOT_MODE_H_
