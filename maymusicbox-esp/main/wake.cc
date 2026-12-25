#include "wake.h"

#include <time.h>

#include <atomic>
#include <array>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp32/ulp.h"

#include "driver/gpio.h"
#include "driver/rtc_cntl.h"
#include "driver/rtc_io.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "soc/rtc.h"
#include "soc/rtc_cntl_reg.h"
#include "ulp_common.h"

#include "logging.h"
#include "ulp_button_wake.h"

namespace {
std::atomic_int32_t g_wake_sleep_at{};
const int ACTION_WAKE_LEASE_MS = 5 * 1000;

// Guards the lease check against renewals. Once g_sleep_committed is set
// under this lock, wake_incr() refuses to renew, so a button press cannot
// start a song that deep sleep then cuts off.
portMUX_TYPE g_wake_mux = portMUX_INITIALIZER_UNLOCKED;
std::atomic_bool g_sleep_committed{false};

// Set by wake_hold_awake(). Blocks sleep regardless of the lease.
std::atomic_bool g_hold_awake{false};

RTC_DATA_ATTR uint32_t g_wake_button_state;

// LED outputs. These are driven low and held during deep sleep. They must
// NOT be isolated: a floating pin leaves the LED driver input undefined, and
// most of the LEDs then stay lit for as long as the box is asleep.
const std::array LED_PINS = {
  GPIO_NUM_25,
  GPIO_NUM_26,
  GPIO_NUM_27,
  GPIO_NUM_14,
  GPIO_NUM_13,
  GPIO_NUM_15,
};

// Pins to disconnect (input, output, and pulls disabled; hold enabled) during
// deep sleep to cut leakage. Only the unused GPIO12 belongs here.
//
// Deliberately NOT in this list:
//  - LED outputs: see LED_PINS above.
//  - Button inputs 36/39/34/35/32/33: isolating disables the input buffer the
//    ULP reads (pads read as 0 == "pressed") and drops the 32/33 pull-ups.
//  - GPIO4: enter_sleep() already holds it low as the amp shutdown.
//  - Strapping pins 0 and 2: held floating they can select download mode on
//    the wake-up reset.
const std::array ISOLATE_PINS = {
  GPIO_NUM_12,
};

// IRAM because wake_incr() is called from the button ISR, which is registered
// to run even while the flash cache is disabled (e.g. during an NVS write).
int32_t IRAM_ATTR get_time_ms() {
  return static_cast<int>(esp_timer_get_time() / 1000);
}

void config_gpio(gpio_num_t gpio, bool pullup_enable, uint32_t* rtc_pin_out) {
  assert(rtc_gpio_is_valid_gpio(gpio) && "GPIO used for pulse counting must be an RTC IO");

  rtc_gpio_init(gpio);
  rtc_gpio_set_direction(gpio, RTC_GPIO_MODE_INPUT_ONLY);
  rtc_gpio_pulldown_dis(gpio);
  if (pullup_enable) {
    rtc_gpio_pullup_en(gpio);
  } else {
    rtc_gpio_pullup_dis(gpio);
  }
  *rtc_pin_out = rtc_io_number_get(gpio);
}

// Writes the RTC pin number of each button into the ULP's button_history
// entries. Must run after every ulp_load_binary(), which reloads the ULP
// .data section and zeroes the pin numbers.
void config_button_pins() {
  config_gpio(GPIO_NUM_36, false, &ulp_button_history0);
  config_gpio(GPIO_NUM_39, false, &ulp_button_history1);
  config_gpio(GPIO_NUM_34, false, &ulp_button_history2);
  config_gpio(GPIO_NUM_35, false, &ulp_button_history3);
  config_gpio(GPIO_NUM_32, true, &ulp_button_history4);
  config_gpio(GPIO_NUM_33, true, &ulp_button_history5);
}

// Atomically checks that the lease has expired and, if so, commits to
// sleeping. The check and the commit must not be separable by the button
// ISR: a press landing in between used to start a song and then get put to
// sleep mid-start, waking again to start the song a second time.
bool try_commit_sleep() {
  bool commit = false;
  portENTER_CRITICAL(&g_wake_mux);
  if (!g_hold_awake && get_time_ms() > g_wake_sleep_at) {
    g_sleep_committed = true;
    commit = true;
  }
  portEXIT_CRITICAL(&g_wake_mux);
  return commit;
}

void sleep_task(void* param) {
  while (1) {
    // TODO: This is dumb. Try to sleep right when g_wake_count hits 0. No need for task.
    vTaskDelay(500 / portTICK_PERIOD_MS);
    if (try_commit_sleep()) {
      enter_sleep();
    }
  }
}

void isolate_all_pins() {
  // Turn the LEDs off and keep them off through deep sleep. The pad has to
  // be handed to the RTC domain for the level to be driven while asleep.
  for (auto pin : LED_PINS) {
    ESP_ERROR_CHECK(rtc_gpio_init(pin));
    ESP_ERROR_CHECK(rtc_gpio_set_direction(pin, RTC_GPIO_MODE_OUTPUT_ONLY));
    ESP_ERROR_CHECK(rtc_gpio_set_direction_in_sleep(pin, RTC_GPIO_MODE_OUTPUT_ONLY));
    ESP_ERROR_CHECK(rtc_gpio_set_level(pin, 0));
    ESP_ERROR_CHECK(rtc_gpio_hold_en(pin));
  }

  for (auto pin : ISOLATE_PINS) {
    ESP_ERROR_CHECK(rtc_gpio_isolate(pin));
  }
}

void reenable_all_pins() {
  // Release the LED pins and hand the pads back to the digital domain so
  // the LEDC outputs configured by Led drive them again.
  for (auto pin : LED_PINS) {
    ESP_ERROR_CHECK(rtc_gpio_hold_dis(pin));
    ESP_ERROR_CHECK(rtc_gpio_deinit(pin));
  }

  for (auto pin : ISOLATE_PINS) {
    ESP_ERROR_CHECK(rtc_gpio_hold_dis(pin));
  }
}

}  // namespace

extern const uint8_t bin_start[] asm("_binary_ulp_button_wake_bin_start");
extern const uint8_t bin_end[]   asm("_binary_ulp_button_wake_bin_end");

// Snapshot the last_button_state right after wake-up since esp-idf boot
// is slow enough that the button state will be lost.
extern "C" {
void RTC_IRAM_ATTR esp_wake_deep_sleep(void) {
    esp_default_wake_deep_sleep();
    g_wake_button_state = ulp_last_button_state;
    static RTC_RODATA_ATTR const char fmt_str[] = "[WAKE] wbs%08x\n\n\n\n\n";
    esp_rom_printf(fmt_str, g_wake_button_state);
}
}

void init_ulp() {
  ESP_LOGE(TAG, "Init ULP");

  // Ensure all the rtc pins are not isolated.
  reenable_all_pins();

  // Setup the RTC GPIOs.
  ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());

  // Needed to keep pull-up and pull-down on as well as allow ULP to use the
  // SLEEP command.
  ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON));

  config_button_pins();
  ESP_LOGE(TAG, "rtc io: %ld %ld %ld %ld %ld %ld",
      ulp_button_history0,
      ulp_button_history1,
      ulp_button_history2,
      ulp_button_history3,
      ulp_button_history4,
      ulp_button_history5);

  // Setup the rtc pin here for the i2s shutdown.
  ESP_ERROR_CHECK(rtc_gpio_init(GPIO_NUM_4));

  // suppress boot messages
//  esp_deep_sleep_disable_rom_logging();

  esp_set_deep_sleep_wake_stub(&esp_wake_deep_sleep);

  wake_incr(); // Ensure we don't immediately fall asleep.
  xTaskCreatePinnedToCore(&sleep_task, "sleep", 4096, NULL, 1, NULL, 0);
}

void start_ulp() {
  ESP_LOGE(TAG, "Starting ULP");
  ESP_ERROR_CHECK(ulp_load_binary(
        0, // load address, set to 0 when using default linker scripts
        bin_start,
        (bin_end - bin_start) / sizeof(uint32_t)));

  // Loading the binary reset the pin numbers that init_ulp() stored in the
  // ULP's .data section. Without this every button entry samples RTC GPIO 0
  // until the next wake-up.
  config_button_pins();

  // slow-poll every 20ms.
  static constexpr int kSlowPollMs = 20 * 1000;
  ESP_ERROR_CHECK(ulp_set_wakeup_period(0, kSlowPollMs));

  // On wake, do 16 samples per half-slow-poll interval.
  ESP_ERROR_CHECK(ulp_set_wakeup_period(1, kSlowPollMs/16/2));

  ESP_ERROR_CHECK(ulp_run(&ulp_entry - RTC_SLOW_MEM));
}

void enter_sleep() {
  ESP_LOGE(TAG, "[ EEE ] SLEEPY.");

  // Place and hold amp in shutdown.
  ESP_ERROR_CHECK(rtc_gpio_hold_dis(GPIO_NUM_4));
  ESP_ERROR_CHECK(rtc_gpio_set_direction(GPIO_NUM_4, RTC_GPIO_MODE_OUTPUT_ONLY));
  ESP_ERROR_CHECK(rtc_gpio_set_direction_in_sleep(GPIO_NUM_4, RTC_GPIO_MODE_OUTPUT_ONLY));
  ESP_ERROR_CHECK(rtc_gpio_set_level(GPIO_NUM_4, 0));
  ESP_ERROR_CHECK(rtc_gpio_hold_en(GPIO_NUM_4));

  isolate_all_pins();

  esp_deep_sleep_start();
}

esp_err_t register_button_wake_isr(intr_handler_t fn, void*arg) {
  if (!fn) {
    ESP_LOGE(TAG, "register_button_wake_isr has null fn");
    return ESP_ERR_INVALID_ARG;
  }
  REG_SET_BIT(RTC_CNTL_INT_ENA_REG, RTC_CNTL_ULP_CP_INT_ENA_M);
  return rtc_isr_register(fn, arg, RTC_CNTL_SAR_INT_ST_M, RTC_INTR_FLAG_IRAM);
}

bool wake_incr() {
  portENTER_CRITICAL_SAFE(&g_wake_mux);
  const bool renewed = !g_sleep_committed;
  if (renewed) {
    g_wake_sleep_at = get_time_ms() + ACTION_WAKE_LEASE_MS;
  }
  portEXIT_CRITICAL_SAFE(&g_wake_mux);
  return renewed;
}

void wake_hold_awake(bool hold) {
  g_hold_awake = hold;
}

bool wake_sleep_committed() {
  return g_sleep_committed;
}

uint32_t get_wake_button_state() {
  return g_wake_button_state;
}
