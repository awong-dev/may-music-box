#ifndef BUTTONS_H_
#define BUTTONS_H_

#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "song.h"

#include <atomic>
#include <memory>

class AudioPlayer;
class Led;

enum class ButtonEvent : uint32_t {
  Off = 0,
  Down = 1,
  Up = 2,
  On = 3,
};


struct ButtonState {
  bool b0: 1;
  bool b1: 1;
  bool b2: 1;
  bool b3: 1;
  bool b4: 1;
  bool b5: 1;

  bool all_off() const {
    return !(b0 || b1 || b2 || b3 || b4 || b5);
  }

  bool operator!=(const ButtonState& other) const {
    return !(*this == other);
  }

  bool operator==(const ButtonState& other) const {
    return
      b0 == other.b0 &&
      b1 == other.b1 &&
      b2 == other.b2 &&
      b3 == other.b3 &&
      b4 == other.b4 &&
      b5 == other.b5;
  }
};

class Buttons {
 public:
  explicit Buttons(Led* led);

  // This reads the button state and sends commands until all buttons are
  // released.
  void process_buttons();

  // Starts config mode: access point, web server, pulsing LEDs. Call before
  // process_buttons(), on a boot that boot_mode_init() said is for config.
  void start_config_mode();

 private:
  // Pin order follows SongColor int values.
  static constexpr inline uint64_t kLongPressUs = 30*1000*1000;

  // Holding exactly two buttons this long enters volume selection.
  static constexpr inline int64_t kVolumeHoldUs = 10*1000*1000;

  // Volume selection ends after this long without a button press. Shorter
  // than the wake lease so the mode ends before the box goes to sleep.
  static constexpr inline int64_t kVolumeIdleUs = 4*1000*1000;

  // Holding the same two buttons this long, straight through volume
  // selection, enters config mode.
  static constexpr inline int64_t kConfigHoldUs = 30*1000*1000;

  // Begins the move to config mode, which runs from the factory image
  // after a restart. The restart waits until the buttons are released.
  void request_config_mode();

  // Creates the audio player on first use.
  void ensure_player();

  // Volume selection: lights one LED per volume level, in color order.
  void show_volume_level(int level);
  void enter_volume_mode();
  void next_volume_level();
  void exit_volume_mode();

  static void IRAM_ATTR on_ulp_interrupt(void* param);
  void push_button_state(uint64_t bs_bits);

  static void on_play_done_thunk(void* param, SongColor color) {
    static_cast<Buttons*>(param)->on_play_done(color);
  }

  // Runs on the audio pipeline thread.
  void on_play_done(SongColor color);

  std::unique_ptr<AudioPlayer> player_;
  Led* led_ = nullptr;
  std::atomic<SongColor> currently_playing_{SongColor::Invalid};

  // Volume selection state. Only touched by the button task.
  bool volume_mode_ = false;
  int64_t volume_mode_deadline_us_ = 0;

  // When the two-button hold that entered volume selection began, and
  // whether those two buttons have been held without a break since.
  int64_t combo_down_time_us_ = 0;
  bool combo_still_held_ = false;

  // The triple beep that warns config mode is coming has been played.
  bool config_warned_ = false;

  // Config mode was requested; restart into it once the buttons are up.
  bool config_requested_ = false;

  // Running config mode (this boot is for config).
  bool config_mode_ = false;

  // Last button bits successfully queued by push_button_state().
  uint32_t last_pushed_bits_ = 0;

  QueueHandle_t button_state_queue_ = xQueueCreate(10, sizeof(ButtonState));
};

#endif  /* BUTTONS_H_ */
