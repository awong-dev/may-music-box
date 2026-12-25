#ifndef TONE_SOURCE_H_
#define TONE_SOURCE_H_

#include "esp_err.h"
#include "audio_element.h"

// Audio element that generates a short sine-wave burst as 16-bit PCM. It has
// no input: link it as the first element of a pipeline, straight into the
// I2S writer.
struct tone_source_cfg_t {
  float frequency_hz = 440.0f;  // A4.
  float amplitude = 0.3f;       // Fraction of full scale, before volume.
  int out_rb_size = 4 * 1024;
};

audio_element_handle_t tone_source_init(const tone_source_cfg_t* config);

// Sets the PCM format to generate. Must match what the I2S writer is
// currently clocked for. Takes effect the next time the element is opened.
esp_err_t tone_source_set_format(audio_element_handle_t self, int rate, int channels);

// Sets what to play: |beeps| bursts of |beep_ms| each, |gap_ms| of silence
// apart. Takes effect the next time the element is opened.
esp_err_t tone_source_set_pattern(audio_element_handle_t self, int beeps, int beep_ms, int gap_ms);

#endif  // TONE_SOURCE_H_
