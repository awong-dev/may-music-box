#ifndef SONG_H_
#define SONG_H_

enum class SongColor : int {
  Invalid = -1,
  Red = 0,
  Orange = 1,
  Yellow = 2,
  Green = 3,
  Blue = 4,
  Purple = 5,
};

inline constexpr int kNumColors = 6;

// Indexed by SongColor. The song for a color is /sdcard/<name>.mp3.
inline constexpr const char* kSongNames[kNumColors] = {
  "violin", "piano", "french_horn", "orchestra", "harp", "flute",
};
inline constexpr const char* kColorNames[kNumColors] = {
  "red", "orange", "yellow", "green", "blue", "purple",
};

#endif /* SONG_H_ */
