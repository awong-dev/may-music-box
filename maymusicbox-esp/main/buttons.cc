#include "buttons.h"

#include <algorithm>
#include <array>
#include <limits>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/periph_ctrl.h"
#include "driver/timer.h"
#include "esp_log.h"
#include "esp_system.h"

#include "audio_player.h"
#include "boot_mode.h"
#include "config_mode.h"
#include "led.h"
#include "settings.h"
#include "ulp_button_wake.h"
#include "wake.h"

namespace {
const char *TAG = "buttons";

ButtonEvent button_state_to_event(bool prev, bool cur) {
  if (prev && cur) {
    return ButtonEvent::On;
  } else if (prev && !cur) {
    return ButtonEvent::Up;
  } else if (!prev && cur) {
    return ButtonEvent::Down;
  } else {
    return ButtonEvent::Off;
  }
}

void state_to_events(std::array<ButtonEvent,6>& events,
    const ButtonState& prev,
    const ButtonState& cur) {
  events[0] = button_state_to_event(prev.b0, cur.b0);
  events[1] = button_state_to_event(prev.b1, cur.b1);
  events[2] = button_state_to_event(prev.b2, cur.b2);
  events[3] = button_state_to_event(prev.b3, cur.b3);
  events[4] = button_state_to_event(prev.b4, cur.b4);
  events[5] = button_state_to_event(prev.b5, cur.b5);
}

// For each color, the bit in the ULP's button state that is its button.
// The ULP reports buttons in wiring order; which color each one plays is a
// setting. Read from an interrupt handler, so this must stay in RAM.
DRAM_ATTR uint32_t g_color_mask[kNumColors] = {0x01, 0x02, 0x04, 0x08, 0x10, 0x20};

void load_button_map() {
  const ButtonMap map = settings_button_map();
  for (int i = 0; i < kNumColors; ++i) {
    g_color_mask[i] = 1u << (map.button[i] - 1);
  }
}

// Converts the ULP's button bits, in wiring order, to buttons by color.
ButtonState IRAM_ATTR to_bs(uint32_t bs_bits) {
  ButtonState bs;
  bs.b0 = bs_bits & g_color_mask[0];
  bs.b1 = bs_bits & g_color_mask[1];
  bs.b2 = bs_bits & g_color_mask[2];
  bs.b3 = bs_bits & g_color_mask[3];
  bs.b4 = bs_bits & g_color_mask[4];
  bs.b5 = bs_bits & g_color_mask[5];

  return bs;
}

}  // namespace

const uint64_t Buttons::kLongPressUs;

Buttons::Buttons(Led* led) : led_(led) {
  // Before the first button state is converted.
  load_button_map();

  // Manually insert first message since interrupt was consumed by waking the
  // entire program. Use the button state captured in the wakeup stub.
  auto wbs = get_wake_button_state();
  push_button_state(get_wake_button_state());

  ESP_LOGI(TAG, "ulp wbs:%08lx lbs:%08lx tbs:%08lx debugr0:%08lx",
  wbs, ulp_last_button_state, ulp_tmp_button_state, ulp_debug_r0);

  // Register the handler for actual WAKE interrupts from the ULP.
  ESP_ERROR_CHECK(register_button_wake_isr(&Buttons::on_ulp_interrupt, this));
}


void IRAM_ATTR Buttons::on_ulp_interrupt(void* param) {
  static_cast<Buttons*>(param)->push_button_state(ulp_last_button_state);
}

void IRAM_ATTR Buttons::push_button_state(uint64_t bs_bits) {
  const uint32_t bits = static_cast<uint32_t>(bs_bits) & 0x3F;

  // The ULP sends a WAKE on every publish, including "nothing pressed"
  // ones caused by line noise. Those must not renew the wake lease or the
  // box never sleeps.
  if (bits == 0 && last_pushed_bits_ == 0) {
    return;
  }

  // A held button keeps the box awake. If the sleep task has already
  // committed to deep sleep, drop the event; the ULP wakes the chip again
  // if the button is still down.
  if (!wake_incr()) {
    return;
  }

  // While a button is held the ULP republishes the same state every 5ms.
  // Only queue changes so the repeats cannot fill the queue and push out a
  // real transition.
  if (bits == last_pushed_bits_) {
    return;
  }

  // Make sure to grab a snapshot to avoid race conditions.
  ButtonState bs = to_bs(bits);
  if (xQueueSendFromISR(button_state_queue_, &bs, NULL) == pdTRUE) {
    last_pushed_bits_ = bits;
  }
}

void Buttons::on_play_done(SongColor color) {
  // Use the color reported by the player rather than currently_playing_,
  // which may already point at the next song.
  led_->off_and_follow(color);
}

void Buttons::ensure_player() {
  if (!player_) {
    player_ = std::make_unique<AudioPlayer>(led_->follow_ringbuf(), Led::kFollowRateHz);
    player_->set_on_play_done(&Buttons::on_play_done_thunk, this);
  }
}

void Buttons::show_volume_level(int level) {
  // Bar graph: level N lights the first N LEDs steadily, the rest are off.
  for (int i = 0; i < kNumColors; i++) {
    SongColor color = static_cast<SongColor>(i);
    if (i < level) {
      led_->flare_and_hold(color);
    } else {
      led_->off_and_follow(color);
    }
  }
}

void Buttons::enter_volume_mode() {
  ESP_LOGI(TAG, "Entering volume selection.");
  ensure_player();
  volume_mode_ = true;
  config_warned_ = false;
  volume_mode_deadline_us_ = esp_timer_get_time() + kVolumeIdleUs;
  currently_playing_ = SongColor::Invalid;

  // play_tone() stops the song that the two-button press started.
  show_volume_level(player_->volume_level());
  player_->play_tone();
}

void Buttons::next_volume_level() {
  // Cycle upward and wrap from the loudest back to the quietest.
  int level = player_->volume_level() % AudioPlayer::kNumVolumeLevels + 1;
  volume_mode_deadline_us_ = esp_timer_get_time() + kVolumeIdleUs;

  // Stop the previous beep before the level is saved to flash, then beep
  // at the new level.
  player_->stop_playing();
  player_->set_volume_level(level);
  show_volume_level(level);
  player_->play_tone();
}

void Buttons::exit_volume_mode() {
  ESP_LOGI(TAG, "Leaving volume selection at level %d.", player_->volume_level());
  volume_mode_ = false;
  for (int i = 0; i < kNumColors; i++) {
    led_->off_and_follow(static_cast<SongColor>(i));
  }
}

void Buttons::request_config_mode() {
  ESP_LOGI(TAG, "Config mode requested. Waiting for buttons to be released.");
  volume_mode_ = false;
  config_requested_ = true;
  player_->stop_playing();
  led_->pulse_all();
}

void Buttons::start_config_mode() {
  ESP_LOGI(TAG, "Starting config mode.");
  config_mode_ = true;
  // The web server has to stay up, so do not sleep until restart.
  wake_hold_awake(true);
  led_->pulse_all();
  config_mode_start();
}

// This reads the button state and sends commands until all buttons are
// released.
void Buttons::process_buttons() {
  ButtonState prev_bs = {};
  ButtonState bs = {};
  std::array<int64_t, kNumColors> button_down_times = {};

  // Set once a two-button hold has triggered volume selection, so the same
  // hold cannot trigger it again. Cleared when fewer than two are held.
  bool volume_combo_latched = false;
  while (1) {
    // Read button state and turn into a command. May have just woke from deep sleep.
    // NOTE: Do NOT call wake_incr() on timeout. Wake tracking is a time lease
    // (see wake.cc), and renewing it every 100ms here kept the box awake
    // forever after its first wake-up.
    if (xQueueReceive(button_state_queue_, &bs, 100 / portTICK_PERIOD_MS) == pdFALSE) {
      bs = to_bs(ulp_last_button_state);
    }

    // The sleep task has committed to deep sleep. Do not start anything
    // new; a button that is still down wakes the chip again via the ULP.
    if (wake_sleep_committed()) {
      continue;
    }
    std::array<ButtonEvent,6> events;
    state_to_events(events, prev_bs, bs);

    if (bs != prev_bs) {
      ESP_LOGI(TAG, " bs:%02x pbs:%02x 0:%02lx 1:%02lx 2:%02lx 3:%02lx 4:%02lx 5:%02lx\n"
          "    hs0:%08lx hs1:%08lx hs2:%08lx hs3:%08lx hs4:%08lx hs5:%08lx\n"
          "    all_off:%08lx",
          *reinterpret_cast<char*>(&bs),
          *reinterpret_cast<char*>(&prev_bs),
          static_cast<uint32_t>(events[0]),
          static_cast<uint32_t>(events[1]),
          static_cast<uint32_t>(events[2]),
          static_cast<uint32_t>(events[3]),
          static_cast<uint32_t>(events[4]),
          static_cast<uint32_t>(events[5]),
          ulp_button_history0,
          ulp_button_history1,
          ulp_button_history2,
          ulp_button_history3,
          ulp_button_history4,
          ulp_button_history5,
          ulp_all_off
          );
    }

    // Count held buttons, and when the most recent of them went down.
    const int64_t now = esp_timer_get_time();
    int num_held = 0;
    bool any_down = false;
    for (int i = 0; i < kNumColors; i++) {
      if (events[i] == ButtonEvent::Down) {
        any_down = true;
        button_down_times[i] = now;
      }
      if (events[i] == ButtonEvent::Down || events[i] == ButtonEvent::On) {
        num_held++;
      }
    }
    if (num_held < 2) {
      volume_combo_latched = false;
    }
    if (combo_still_held_ && (num_held != 2 || any_down)) {
      // The two-button hold ended short of config mode. Volume selection
      // carries on with a fresh timeout.
      combo_still_held_ = false;
      volume_mode_deadline_us_ = now + kVolumeIdleUs;
    }

    // Config mode was requested. The restart must not happen with a button
    // still down: the bootloader treats one of the buttons, held through a
    // restart, as a request for a factory reset.
    if (config_requested_) {
      if (num_held == 0) {
        boot_mode_enter_config();
      }
      prev_bs = bs;
      continue;
    }

    // In config mode buttons do nothing except leave it: any new press
    // restarts into normal operation. So does a long time with nobody
    // using the web page. Neither interrupts an upload.
    if (config_mode_) {
      if (!config_mode_busy() && (any_down || config_mode_idle_expired())) {
        ESP_LOGI(TAG, "Leaving config mode.");
        boot_mode_leave_config();
      }
      prev_bs = bs;
      continue;
    }

    // In volume selection, buttons do not play songs. Any press steps to
    // the next level; releases are ignored so they do not disturb the LED
    // bar graph.
    if (volume_mode_) {
      if (any_down) {
        next_volume_level();
      } else if (combo_still_held_) {
        // The two buttons that entered volume selection are still down.
        // Instead of timing out, warn with a triple beep that holding on
        // leads to config mode, then enter it at kConfigHoldUs.
        if (!config_warned_ && now > volume_mode_deadline_us_) {
          config_warned_ = true;
          player_->play_tone(3);
        }
        if (now - combo_down_time_us_ >= kConfigHoldUs) {
          request_config_mode();
        }
      } else if (now > volume_mode_deadline_us_) {
        exit_volume_mode();
        // Whatever is still held must be released before it can trigger
        // volume selection again.
        volume_combo_latched = true;
      }
      prev_bs = bs;
      continue;
    }

    // Exactly two buttons held for kVolumeHoldUs enters volume selection.
    if (num_held == 2 && !volume_combo_latched) {
      int64_t latest_down = 0;
      for (int i = 0; i < kNumColors; i++) {
        if (events[i] == ButtonEvent::Down || events[i] == ButtonEvent::On) {
          latest_down = std::max(latest_down, button_down_times[i]);
        }
      }
      if (now - latest_down >= kVolumeHoldUs) {
        volume_combo_latched = true;
        combo_down_time_us_ = latest_down;
        combo_still_held_ = true;
        enter_volume_mode();
        prev_bs = bs;
        continue;
      }
    }

    SongColor new_song = SongColor::Invalid;
    for (int i = 0; i < kNumColors; i++) {
      SongColor color = static_cast<SongColor>(i);
      switch (events[i]) {
        case ButtonEvent::Up:
          ESP_LOGE(TAG, "Button %d up.", i);
          button_down_times[i] = 0;
          led_->dim_to_glow(color);
          break;

        case ButtonEvent::Down:
          // TODO: We have a race here. If multiple buttons are depressed even spuriously,
          // then we attempt to start_playing multiple times in a row including the
          // wake_incr().  This is almost certainly going to never terminate. Try executing
          // the play at the END of the for loop.
          ESP_LOGE(TAG, "Button %d down.", i);
          new_song = color;
          led_->flare_and_hold(color);
          break;

        case ButtonEvent::On:
          if ((esp_timer_get_time() - button_down_times[i]) > kLongPressUs) {
            // TODO: Flag a long press.
            ESP_LOGI(TAG, "Button %d long press.", i);
            ESP_LOGI(TAG, " bs:%02x pbs:%02x 0:%02lx 1:%02lx 2:%02lx 3:%02lx 4:%02lx 5:%02lx\n"
                "    hs0:%08lx hs1:%08lx hs2:%08lx hs3:%08lx hs4:%08lx hs5:%08lx\n"
                "    all_off:%08lx",
                *reinterpret_cast<char*>(&bs),
                *reinterpret_cast<char*>(&prev_bs),
                static_cast<uint32_t>(events[0]),
                static_cast<uint32_t>(events[1]),
                static_cast<uint32_t>(events[2]),
                static_cast<uint32_t>(events[3]),
                static_cast<uint32_t>(events[4]),
                static_cast<uint32_t>(events[5]),
                ulp_button_history0,
                ulp_button_history1,
                ulp_button_history2,
                ulp_button_history3,
                ulp_button_history4,
                ulp_button_history5,
                ulp_all_off
                );
          }
          break;

        case ButtonEvent::Off:
        default:
          // Don't care.
          break;
      }
      // If multiple down for > 30 seconds, do special commands.

      // 60-second hold of all 6 buttons = "wifi" mode.
      // 60-second hold of all 3 buttons = "bluetooth pair" mode.
      // 30-second hold of all 3 buttons = "bluetooth on" mode.
    }

    // Check if there's a new song.
    if (new_song != SongColor::Invalid) {
      // Fix the LEDs if we've stopped playing a song.
      if (currently_playing_ != new_song) {
        led_->off_and_follow(currently_playing_);
      }

      // Stop an exisitng player or create a new one.
      if (player_) {
        player_->stop_playing();
      } else {
        ensure_player();
      }

      // Set new color and start playing.
      currently_playing_ = new_song;
      player_->start_playing(new_song);
    }

    prev_bs = bs;
  }
}
