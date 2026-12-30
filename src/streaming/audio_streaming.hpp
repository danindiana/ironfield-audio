#pragma once

#include "streaming/wav_io.hpp"

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

namespace iae::streaming {

// Immutable cached sample asset (loaded on non-RT thread, read lock-free on RT thread)
struct AudioClip {
  std::string id;
  std::string source_path;
  uint32_t sample_rate = 48000;
  uint16_t channels = 1;
  uint32_t frame_count = 0;
  bool has_loop = false;
  uint32_t loop_start_frame = 0;
  uint32_t loop_end_frame = 0;
  std::vector<float> mono_samples;  // Pre-mixed mono for 3D spatial voices

  // RT-safe linear interpolated sample fetch
  float sample_linear(double frame_pos, bool loop) const noexcept {
    if (frame_count == 0) return 0.0f;
    if (loop && frame_count > 1) {
      const uint32_t ls = has_loop ? std::min(loop_start_frame, frame_count - 1) : 0;
      const uint32_t le =
          (has_loop && loop_end_frame > ls) ? std::min(loop_end_frame, frame_count - 1)
                                            : (frame_count - 1);
      const double span = static_cast<double>(std::max(1u, le - ls));
      if (frame_pos >= static_cast<double>(le)) {
        frame_pos = static_cast<double>(ls) + std::fmod(frame_pos - ls, span);
      }
    }
    if (frame_pos < 0.0 || frame_pos >= static_cast<double>(frame_count - 1)) {
      return 0.0f;
    }
    const uint32_t i0 = static_cast<uint32_t>(frame_pos);
    const uint32_t i1 = std::min(i0 + 1, frame_count - 1);
    const float frac = static_cast<float>(frame_pos - static_cast<double>(i0));
    return mono_samples[i0] * (1.0f - frac) + mono_samples[i1] * frac;
  }
};

// Off-thread resource cache; never called inside audio callback
class AudioResourceCache {
 public:
  explicit AudioResourceCache(uint32_t target_sample_rate = 48000)
      : target_sample_rate_(target_sample_rate) {}

  // Returns nullptr gracefully if missing/corrupt (records missing count)
  std::shared_ptr<const AudioClip> load_clip(const std::string& clip_id, const std::string& path);
  std::shared_ptr<const AudioClip> get_clip(const std::string& clip_id) const;
  void register_procedural_clip(std::shared_ptr<AudioClip> clip);
  void clear();

  size_t clip_count() const;
  uint64_t missing_asset_count() const noexcept { return missing_count_.load(); }
  uint64_t total_memory_bytes() const;

 private:
  uint32_t target_sample_rate_ = 48000;
  mutable std::mutex mutex_;
  std::unordered_map<std::string, std::shared_ptr<const AudioClip>> clips_;
  std::atomic<uint64_t> missing_count_{0};
};

// Lock-free double-buffered disk streamer (background thread refills inactive page,
// RT thread reads active page with zero syscalls or locks).
class DoubleBufferedAudioStream {
 public:
  static constexpr size_t kPageFrames = 4096;

  bool open(const std::string& wav_path, bool loop = true);
  void close();

  // Called on background I/O thread to keep inactive page filled
  void service_io();

  // Called on RT audio thread: strictly lock-free, zero allocation, zero I/O
  float read_next_mono_rt() noexcept;

  bool is_open() const noexcept { return open_.load(std::memory_order_acquire); }
  uint32_t sample_rate() const noexcept { return sample_rate_; }
  uint64_t underruns() const noexcept { return underruns_.load(std::memory_order_relaxed); }

 private:
  struct Page {
    std::array<float, kPageFrames> samples{};
    std::atomic<uint32_t> valid_frames{0};
    std::atomic<bool> ready{false};
  };

  void refill_page(int page_idx);

  std::string path_;
  bool loop_ = true;
  std::ifstream file_;
  uint64_t data_offset_bytes_ = 0;
  uint32_t sample_rate_ = 48000;
  uint32_t total_frames_ = 0;
  uint16_t audio_format_ = 1;
  uint16_t channels_ = 1;
  uint16_t bits_per_sample_ = 16;
  uint32_t file_cursor_ = 0;
  std::vector<uint8_t> io_scratch_;
  std::atomic<bool> open_{false};
  std::array<Page, 2> pages_{};
  int rt_page_ = 0;
  uint32_t rt_cursor_ = 0;
  std::atomic<uint64_t> underruns_{0};
};

}  // namespace iae::streaming
