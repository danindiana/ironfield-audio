#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace iae::streaming {

struct WavData {
  uint32_t sample_rate = 48000;
  uint16_t channels = 1;
  std::vector<float> samples;  // Interleaved float32 [-1, 1]
  bool has_loop = false;
  uint32_t loop_start_frame = 0;
  uint32_t loop_end_frame = 0;

  uint32_t frame_count() const noexcept {
    return (channels > 0) ? static_cast<uint32_t>(samples.size() / channels) : 0;
  }
  double duration_sec() const noexcept {
    return (sample_rate > 0) ? static_cast<double>(frame_count()) / sample_rate : 0.0;
  }
};

// Load RIFF WAV (PCM 16-bit, PCM 24-bit, or IEEE float32; optional 'smpl' loop region)
bool load_wav_file(const std::string& path, WavData& out, std::string* err = nullptr);

// Write RIFF WAV (16-bit PCM or 32-bit float; writes 'smpl' loop chunk if has_loop=true)
bool write_wav_file(const std::string& path, const WavData& data, bool float32_format = false,
                    std::string* err = nullptr);

// High-quality cubic Catmull-Rom resampler (offline / load-time)
WavData resample_wav(const WavData& src, uint32_t target_sample_rate);

}  // namespace iae::streaming
