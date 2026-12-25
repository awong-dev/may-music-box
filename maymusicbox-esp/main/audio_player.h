#ifndef AUDIO_PLAYER_H_
#define AUDIO_PLAYER_H_

#include <atomic>

#include "freertos/FreeRTOS.h"

#include "audio_element.h"
#include "audio_pipeline.h"

#include "song.h"

class AudioPlayer {
 public:
  AudioPlayer(ringbuf_handle_t follow_ringbuf, int follow_rate);
  void stop_playing();
  void start_playing(SongColor color);

  // Called on the audio player thread when a song reaches its natural end
  // (or errors out). It is NOT called for a stop_playing() initiated by the
  // caller, since the caller already knows about that. |color| is the song
  // that finished.
  using OnPlayDone = void(*)(void* param, SongColor color);
  void set_on_play_done(OnPlayDone fn, void* param) {
    on_play_done_ = fn;
    on_play_done_param_ = param;
  }

 private:
  audio_pipeline_handle_t pipeline_ = nullptr;
  audio_element_handle_t i2s_stream_writer_ = nullptr;
  audio_element_handle_t mp3_decoder_ =  nullptr;
  audio_element_handle_t led_downmix_ = nullptr;
  audio_element_handle_t fatfs_stream_reader_ = nullptr;
  audio_event_iface_handle_t evt_ = nullptr;
  OnPlayDone on_play_done_ = nullptr;
  void* on_play_done_param_ = nullptr;

  // Color passed to the most recent start_playing(). Written on the caller's
  // thread, read on the pipeline thread.
  std::atomic<SongColor> playing_color_{SongColor::Invalid};

  static esp_err_t set_volume(void *obj, int vol);
  static esp_err_t get_volume(void *obj, int* vol);

  static void pipeline_task_thunk(void *param) {
    static_cast<AudioPlayer*>(param)->pipeline_task();
  }

  void pipeline_task();
};

#endif  /*  AUDIO_PLAYER_H_ */
