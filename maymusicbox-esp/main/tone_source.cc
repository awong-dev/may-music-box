#include "tone_source.h"

#include <math.h>
#include <stdint.h>

#include <algorithm>

#include "esp_log.h"
#include "audio_mem.h"

#include "wake.h"

namespace {

const char* TAG = "TONE_SOURCE";

constexpr int kChunkFrames = 256;
constexpr int kMaxChannels = 2;
constexpr int kBytesPerSample = sizeof(int16_t);

// Fade in and out over this long so the burst does not click.
constexpr int kRampMs = 8;

constexpr float kTwoPi = 6.28318530718f;

struct tone_source_t {
  // Configuration.
  float frequency_hz;
  float amplitude;
  int beeps;
  int beep_ms;
  int gap_ms;
  int rate;
  int channels;

  // State for the pattern being generated.
  uint32_t beep_frames;
  uint32_t period_frames;  // One beep plus the gap after it.
  uint32_t total_frames;
  uint32_t frames_done;
  uint32_t ramp_frames;
  float phase;
  float phase_step;

  int16_t buf[kChunkFrames * kMaxChannels];
};

esp_err_t tone_source_destroy(audio_element_handle_t self) {
  audio_free(audio_element_getdata(self));
  return ESP_OK;
}

esp_err_t tone_source_open(audio_element_handle_t self) {
  auto* tone = static_cast<tone_source_t*>(audio_element_getdata(self));
  tone->beep_frames = std::max<uint32_t>(
      2, static_cast<uint32_t>(static_cast<int64_t>(tone->rate) * tone->beep_ms / 1000));
  tone->period_frames = tone->beep_frames
      + static_cast<uint32_t>(static_cast<int64_t>(tone->rate) * tone->gap_ms / 1000);
  // No gap after the last beep.
  tone->total_frames = tone->period_frames * (tone->beeps - 1) + tone->beep_frames;
  tone->frames_done = 0;
  tone->ramp_frames = std::max<uint32_t>(
      1, std::min<uint32_t>(tone->rate * kRampMs / 1000, tone->beep_frames / 2));
  tone->phase = 0;
  tone->phase_step = kTwoPi * tone->frequency_hz / tone->rate;
  ESP_LOGI(TAG, "tone %dHz, %d x %dms at %dHz x%d",
           static_cast<int>(tone->frequency_hz), tone->beeps, tone->beep_ms,
           tone->rate, tone->channels);
  return ESP_OK;
}

audio_element_err_t tone_source_process(audio_element_handle_t self, char* in_buffer, int in_len) {
  wake_incr();
  auto* tone = static_cast<tone_source_t*>(audio_element_getdata(self));

  const uint32_t remaining = tone->total_frames - tone->frames_done;
  if (remaining == 0) {
    return AEL_IO_DONE;
  }

  const uint32_t frames = std::min<uint32_t>(remaining, kChunkFrames);
  for (uint32_t i = 0; i < frames; ++i) {
    // Position within the current beep-plus-gap period.
    const uint32_t index = (tone->frames_done + i) % tone->period_frames;

    float envelope = 0.0f;  // Silent in the gap.
    if (index < tone->beep_frames) {
      const uint32_t from_end = tone->beep_frames - 1 - index;
      envelope = 1.0f;
      if (index < tone->ramp_frames) {
        envelope = static_cast<float>(index) / tone->ramp_frames;
      }
      if (from_end < tone->ramp_frames) {
        envelope = std::min(envelope, static_cast<float>(from_end) / tone->ramp_frames);
      }
    }

    const auto sample = static_cast<int16_t>(
        tone->amplitude * envelope * INT16_MAX * sinf(tone->phase));
    tone->phase += tone->phase_step;
    if (tone->phase >= kTwoPi) {
      tone->phase -= kTwoPi;
    }

    for (int ch = 0; ch < tone->channels; ++ch) {
      tone->buf[i * tone->channels + ch] = sample;
    }
  }

  const int frame_bytes = tone->channels * kBytesPerSample;
  const audio_element_err_t written = audio_element_output(
      self, reinterpret_cast<char*>(tone->buf), frames * frame_bytes);
  if (written > 0) {
    tone->frames_done += written / frame_bytes;
  }
  return written;
}

}  // namespace

esp_err_t tone_source_set_format(audio_element_handle_t self, int rate, int channels) {
  if (rate <= 0) {
    return ESP_ERR_INVALID_ARG;
  }
  auto* tone = static_cast<tone_source_t*>(audio_element_getdata(self));
  tone->rate = rate;
  tone->channels = std::clamp(channels, 1, kMaxChannels);
  return ESP_OK;
}

esp_err_t tone_source_set_pattern(audio_element_handle_t self, int beeps, int beep_ms, int gap_ms) {
  if (beeps < 1 || beep_ms < 1 || gap_ms < 0) {
    return ESP_ERR_INVALID_ARG;
  }
  auto* tone = static_cast<tone_source_t*>(audio_element_getdata(self));
  tone->beeps = beeps;
  tone->beep_ms = beep_ms;
  tone->gap_ms = gap_ms;
  return ESP_OK;
}

audio_element_handle_t tone_source_init(const tone_source_cfg_t* config) {
  if (config == nullptr) {
    ESP_LOGE(TAG, "config is NULL");
    return nullptr;
  }
  auto* tone = static_cast<tone_source_t*>(audio_calloc(1, sizeof(tone_source_t)));
  if (tone == nullptr) {
    ESP_LOGE(TAG, "audio_calloc failed for tone_source");
    return nullptr;
  }
  tone->frequency_hz = config->frequency_hz;
  tone->amplitude = config->amplitude;
  tone->beeps = 1;
  tone->beep_ms = 300;
  tone->gap_ms = 0;
  tone->rate = 44100;
  tone->channels = 2;

  audio_element_cfg_t cfg = DEFAULT_AUDIO_ELEMENT_CONFIG();
  cfg.destroy = tone_source_destroy;
  cfg.process = tone_source_process;
  cfg.open = tone_source_open;
  cfg.buffer_len = 0;
  cfg.tag = "tone";
  cfg.out_rb_size = config->out_rb_size;
  cfg.task_core = 0;
  cfg.task_prio = 5;
  cfg.task_stack = 4 * 1024;

  audio_element_handle_t el = audio_element_init(&cfg);
  if (el == nullptr) {
    audio_free(tone);
    return nullptr;
  }
  audio_element_setdata(el, tone);
  return el;
}
