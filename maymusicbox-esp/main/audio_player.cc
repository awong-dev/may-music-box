#include "audio_player.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <iterator>

#include "audio_def.h"
#include "audio_element.h"
#include "audio_pipeline.h"
#include "driver/rtc_io.h"
#include "esp_decoder.h"
#include "esp_check.h"
#include "mp3_decoder.h"
#include "fatfs_stream.h"
#include "i2s_stream.h"
#include "raw_stream.h"

#include "logging.h"
#include "led_downmix.h"
#include "settings.h"
#include "tone_source.h"
#include "wake.h"

namespace {
// I2S ALC volume for each volume level, quiet to loud. The ALC range is -64
// to 64: -64 is very quiet, 64 is max. The middle entry is the default.
constexpr std::array<int, AudioPlayer::kNumVolumeLevels> kVolumeByLevel = {
  -22, -17, -12, -7, -2,
};

// One long beep on its own; several are shorter and closer together.
constexpr int kSingleBeepMs = 300;
constexpr int kRepeatedBeepMs = 120;
constexpr int kRepeatedBeepGapMs = 90;
}  // namespace

AudioPlayer::AudioPlayer(ringbuf_handle_t follow_ringbuf, int follow_rate) {
  ESP_LOGI(TAG, "Setup audio pipeline");
  // Create Pipeline.
  audio_pipeline_cfg_t pipeline_cfg = DEFAULT_AUDIO_PIPELINE_CONFIG();
  pipeline_ = audio_pipeline_init(&pipeline_cfg);
  mem_assert(pipeline_);

  // Setup i2s stream.
  i2s_stream_cfg_t i2s_cfg = I2S_STREAM_CFG_DEFAULT_WITH_PARA(I2S_NUM_0, 44100, I2S_DATA_BIT_WIDTH_16BIT, AUDIO_STREAM_WRITER);
  i2s_cfg.use_alc = true;
  i2s_stream_writer_ = i2s_stream_init(&i2s_cfg);

  // Setup mp3 decoder.
// TODO: Do autodecoder.
  mp3_decoder_cfg_t mp3_cfg = DEFAULT_MP3_DECODER_CONFIG();
  mp3_decoder_ = mp3_decoder_init(&mp3_cfg);

  // Setup downmix.
  led_downmix_cfg_t led_downmix_cfg;
  led_downmix_cfg.follow_ringbuf = follow_ringbuf;
  led_downmix_cfg.follow_rate = follow_rate;
  led_downmix_ = led_downmix_init(&led_downmix_cfg);

  // Setup fatfs
  fatfs_stream_cfg_t fatfs_cfg = FATFS_STREAM_CFG_DEFAULT();
  fatfs_cfg.type = AUDIO_STREAM_READER;
  fatfs_stream_reader_ = fatfs_stream_init(&fatfs_cfg);

  // Setup the beep used by volume selection.
  tone_source_cfg_t tone_cfg;
  tone_source_ = tone_source_init(&tone_cfg);
  mem_assert(tone_source_);

  // Configure the pipeline.
  audio_pipeline_register(pipeline_, fatfs_stream_reader_, "file");
  audio_pipeline_register(pipeline_, mp3_decoder_, "decoder");
  audio_pipeline_register(pipeline_, led_downmix_, "filter");
  audio_pipeline_register(pipeline_, i2s_stream_writer_, "i2s");
  audio_pipeline_register(pipeline_, tone_source_, "tone");

  // Listen to every element directly rather than through
  // audio_pipeline_set_listener(). The pipeline is relinked when switching
  // between songs and the beep, and relinking drops a pipeline-level
  // listener and rebuilds the queue set the pipeline thread is blocked on.
  // Element-level listeners are set once here, before that thread starts.
  audio_event_iface_cfg_t evt_cfg = AUDIO_EVENT_IFACE_DEFAULT_CFG();
  evt_ = audio_event_iface_init(&evt_cfg);
  mem_assert(evt_);
  for (auto el : {fatfs_stream_reader_, mp3_decoder_, led_downmix_,
                  i2s_stream_writer_, tone_source_}) {
    ESP_ERROR_CHECK(audio_element_msg_set_listener(el, evt_));
  }

  // Link pipeline.
  link_chain(Chain::Song);

  // Enable chip.
  ESP_LOGI(TAG, "Turning on max98375a");

  // Set to 9db.
  static const gpio_config_t gain_pin = {
    .pin_bit_mask = (
        (1ULL << GPIO_NUM_16)
        ),
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE
  };
  ESP_ERROR_CHECK(gpio_config(&gain_pin));
  gpio_set_level(GPIO_NUM_16, 1);

  // Power on chip to L+R/2 mode.
  ESP_ERROR_CHECK(rtc_gpio_hold_dis(GPIO_NUM_4));
  ESP_ERROR_CHECK(rtc_gpio_isolate(GPIO_NUM_4));

  // Set initial volume using I2S ALC.
  volume_level_ = settings_volume_level();
  i2s_alc_volume_set(i2s_stream_writer_, kVolumeByLevel[volume_level_ - 1]);
  int v;
  i2s_alc_volume_get(i2s_stream_writer_, &v);
  ESP_LOGI(TAG, "Volume level %d, set to %d", volume_level_, v);

// TODO: This is a threading problem. Multiple tasks handling pipeline_, mp3_decoder_, etc.
  xTaskCreatePinnedToCore(&AudioPlayer::pipeline_task_thunk, "pipeline_task", 4096, this, 5, NULL, 0);
}

void AudioPlayer::link_chain(Chain chain) {
  if (chain_ == chain) {
    return;
  }
  static const char* kSongTags[] = {"file", "decoder", "filter", "i2s"};
  // The beep skips the downmix filter so it does not feed the LED follow
  // ringbuf: in volume selection the LEDs show the level instead.
  static const char* kToneTags[] = {"tone", "i2s"};

  // audio_pipeline_link() unlinks whatever was linked before.
  if (chain == Chain::Song) {
    ESP_ERROR_CHECK(audio_pipeline_link(pipeline_, kSongTags, std::size(kSongTags)));
  } else {
    ESP_ERROR_CHECK(audio_pipeline_link(pipeline_, kToneTags, std::size(kToneTags)));
  }
  chain_ = chain;
}

void AudioPlayer::set_volume_level(int level) {
  level = std::clamp(level, 1, kNumVolumeLevels);
  volume_level_ = level;
  i2s_alc_volume_set(i2s_stream_writer_, kVolumeByLevel[level - 1]);
  ESP_LOGI(TAG, "Volume level %d, set to %d", level, kVolumeByLevel[level - 1]);
  if (settings_set_volume_level(level) != ESP_OK) {
    ESP_LOGE(TAG, "Saving volume level failed.");
  }
}

void AudioPlayer::play_tone(int beeps) {
  if (!wake_incr()) {
    return;
  }
  stop_playing();
  link_chain(Chain::Tone);

  // The beep is not a song: when it finishes there is no LED to turn off.
  playing_color_ = SongColor::Invalid;

  tone_source_set_format(tone_source_, i2s_rate_, i2s_channels_);
  if (beeps <= 1) {
    tone_source_set_pattern(tone_source_, 1, kSingleBeepMs, 0);
  } else {
    tone_source_set_pattern(tone_source_, beeps, kRepeatedBeepMs, kRepeatedBeepGapMs);
  }
  audio_pipeline_reset_ringbuffer(pipeline_);
  audio_pipeline_reset_elements(pipeline_);
  audio_pipeline_run(pipeline_);
}

void AudioPlayer::stop_playing() {
  ESP_LOGI(TAG, "Stopping playback");
  audio_pipeline_stop(pipeline_);
  audio_pipeline_wait_for_stop(pipeline_);
  audio_pipeline_terminate(pipeline_);
}

void AudioPlayer::start_playing(SongColor color) {
  if (!wake_incr()) {
    // Deep sleep is already committed. Do not start a song that is about
    // to be cut off.
    return;
  }
  char song[64];
  snprintf(song, sizeof(song), "/sdcard/%s.mp3", kSongNames[static_cast<int>(color)]);
  ESP_LOGI(TAG, "Song: %s", song);
  link_chain(Chain::Song);
  audio_element_set_uri(fatfs_stream_reader_, song);
  audio_pipeline_reset_ringbuffer(pipeline_);
  audio_pipeline_reset_elements(pipeline_);
  // Set only after the elements have left the FINISHED/ERROR state, so the
  // pipeline thread cannot pair a leftover "finished" report from the
  // previous song with the new color.
  playing_color_ = color;
  audio_pipeline_run(pipeline_);
}

esp_err_t AudioPlayer::set_volume(void *obj, int vol) {
  return i2s_alc_volume_set(static_cast<AudioPlayer*>(obj)->i2s_stream_writer_, vol);
}

esp_err_t AudioPlayer::get_volume(void *obj, int* vol) {
  return i2s_alc_volume_get(static_cast<AudioPlayer*>(obj)->i2s_stream_writer_, vol);
}

void AudioPlayer::pipeline_task() {
  // Listeners were registered on evt_ in the constructor.
  audio_event_iface_handle_t evt = evt_;

  while (1) {
    /* Handle event interface messages from pipeline
       to set music info and to advance to the next song
     */
    audio_event_iface_msg_t msg;
    esp_err_t ret = audio_event_iface_listen(evt, &msg, portMAX_DELAY);
    if (ret != ESP_OK) {
      ESP_LOGE(TAG, "[ * ] Event interface error : %d", ret);
      continue;
    }
    if (msg.source_type == AUDIO_ELEMENT_TYPE_ELEMENT) {
      // Set music info for a new song to be played
      if (msg.source == (void *) mp3_decoder_
          && msg.cmd == AEL_MSG_CMD_REPORT_MUSIC_INFO) {
        audio_element_info_t music_info = {0};
        audio_element_getinfo(mp3_decoder_, &music_info);
        ESP_LOGI(TAG, "[ * ] Received music info from mp3 decoder, sample_rates=%d, bits=%d, ch=%d",
            music_info.sample_rates, music_info.bits, music_info.channels);

        i2s_rate_ = music_info.sample_rates;
        i2s_channels_ = music_info.channels;
        led_downmix_setinfo(led_downmix_, music_info.sample_rates, music_info.bits, music_info.channels);
        audio_element_setinfo(i2s_stream_writer_, &music_info);
        ESP_ERROR_CHECK(i2s_stream_set_clk(i2s_stream_writer_, music_info.sample_rates, music_info.bits, music_info.channels));

        continue;
      }
      if (msg.cmd == AEL_MSG_CMD_REPORT_STATUS) {
        // Decide from the status carried in the message, not from the
        // element's current state alone. stop_playing() on a pipeline that
        // already finished makes each element report STOPPED while its
        // state still reads FINISHED; trusting the state there turned off
        // the LED of the song that was about to start.
        //
        // Also check the element's current state. A report left over from
        // the previous song is stale once the elements have been reset
        // (state INIT) for the next one.
        const int status = static_cast<int>(reinterpret_cast<intptr_t>(msg.data));
        const auto source = static_cast<audio_element_handle_t>(msg.source);
        const audio_element_state_t el_state = audio_element_get_state(source);

        // Natural end: the last element in the pipeline finished.
        const bool finished =
            source == i2s_stream_writer_
            && status == AEL_STATUS_STATE_FINISHED
            && el_state == AEL_STATE_FINISHED;

        // An error in any element ends the song: the elements downstream of
        // it block forever and i2s never reports anything. Elements report
        // a process error just before they move to the ERROR state, so only
        // rule out the reset state here.
        const bool errored =
            (source == fatfs_stream_reader_ || source == mp3_decoder_
             || source == led_downmix_ || source == i2s_stream_writer_
             || source == tone_source_)
            && status >= AEL_STATUS_ERROR_OPEN
            && status <= AEL_STATUS_ERROR_UNKNOWN
            && el_state != AEL_STATE_INIT;

        if (finished || errored) {
          SongColor color = playing_color_;
          ESP_LOGI(TAG, "[ * ] %s color %d.", errored ? "Error on" : "Finished",
                   static_cast<int>(color));
          if (on_play_done_) {
            on_play_done_(on_play_done_param_, color);
          }
        }
        continue;
      }
    }
  }
}
