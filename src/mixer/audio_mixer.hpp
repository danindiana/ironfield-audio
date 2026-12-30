#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"

#include <array>
#include <cstdint>

namespace iae::mixer {

struct BusConfig {
  float gain_linear = 1.0f;
  bool muted = false;
  float low_shelf_db = 0.0f;
  float high_shelf_db = 0.0f;
  float reverb_send = 0.15f;
};

struct AccessibilitySettings {
  OutputLayout output_layout = OutputLayout::HeadphonesHRTF;
  DynamicRangePreset dynamic_range = DynamicRangePreset::Balanced;
  bool reduced_transient_intensity = false;
  bool subtitles_enabled = true;
  bool visual_notifications_enabled = true;
};

class AudioMixer {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;

  // Bus configuration (called from command drain or UI, applied safely)
  void set_bus_gain(BusId id, float gain_linear) noexcept;
  void set_bus_mute(BusId id, bool muted) noexcept;
  void set_bus_eq(BusId id, float low_shelf_db, float high_shelf_db) noexcept;
  void set_bus_reverb_send(BusId id, float send_01) noexcept;
  const BusConfig& bus_config(BusId id) const noexcept {
    return bus_cfg_[static_cast<size_t>(id)];
  }

  void set_accessibility(const AccessibilitySettings& settings) noexcept;
  const AccessibilitySettings& accessibility() const noexcept { return access_; }

  void set_reverb_params(float t60_sec, float damping_01, float early_level,
                         float room_scale = 1.0f) noexcept;

  // RT block lifecycle (strictly zero allocations)
  void begin_block(uint32_t frames) noexcept;

  // Accumulate stereo signal into a specific bus (frames <= kMaxBlockFrames)
  void add_to_bus(BusId id, const float* left, const float* right, uint32_t frames,
                  float reverb_send_override = -1.0f) noexcept;

  void add_sample_to_bus(BusId id, uint32_t frame_idx, float l, float r,
                         float reverb_send_override = -1.0f) noexcept;

  // Mix hierarchical buses -> sidechain ducking -> reverb -> master comp/limiter -> interleaved out
  void finalize_block(float* out_interleaved_stereo, uint32_t frames) noexcept;

  float master_peak_l() const noexcept { return master_peak_l_; }
  float master_peak_r() const noexcept { return master_peak_r_; }
  float master_rms_l() const noexcept { return master_rms_l_; }
  float master_rms_r() const noexcept { return master_rms_r_; }
  float limiter_gr_db() const noexcept { return limiter_.last_gain_reduction_db(); }
  float active_reverb_t60() const noexcept { return reverb_t60_; }
  float bus_peak_level(BusId id) const noexcept { return bus_peaks_[static_cast<size_t>(id)]; }

 private:
  void apply_dynamic_range_preset() noexcept;

  float sample_rate_ = 48000.0f;
  AccessibilitySettings access_{};
  std::array<BusConfig, kBusCount> bus_cfg_{};
  std::array<float, kBusCount> bus_peaks_{};

  // Pre-allocated per-bus stereo accumulation buffers
  std::array<std::array<float, kMaxBlockFrames>, kBusCount> bus_l_{};
  std::array<std::array<float, kMaxBlockFrames>, kBusCount> bus_r_{};
  std::array<float, kMaxBlockFrames> reverb_in_l_{};
  std::array<float, kMaxBlockFrames> reverb_in_r_{};

  // Per-bus stereo shelf EQ filters
  std::array<dsp::BiquadFilter, kBusCount> bus_low_l_{};
  std::array<dsp::BiquadFilter, kBusCount> bus_low_r_{};
  std::array<dsp::BiquadFilter, kBusCount> bus_high_l_{};
  std::array<dsp::BiquadFilter, kBusCount> bus_high_r_{};

  // Sidechain envelope followers
  float sc_explosion_env_ = 0.0f;
  float sc_voice_env_ = 0.0f;

  // Global reverb + master dynamics
  dsp::HadamardFdnReverb reverb_;
  float reverb_t60_ = 0.95f;
  dsp::DynamicsCompressor master_comp_;
  dsp::LookaheadLimiter limiter_;

  float master_peak_l_ = 0.0f;
  float master_peak_r_ = 0.0f;
  float master_rms_l_ = 0.0f;
  float master_rms_r_ = 0.0f;
};

}  // namespace iae::mixer
