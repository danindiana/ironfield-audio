#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"

#include <cstdint>

namespace iae::spatial {

struct SpatialParams {
  Vec3 position{0.0f, 0.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  float ref_distance_m = 6.0f;
  float max_distance_m = 450.0f;
  float rolloff = 1.0f;
  float inner_cone_cos = -1.0f;  // -1 => omnidirectional
  float outer_cone_cos = -1.0f;
  float outer_cone_gain = 1.0f;
  float doppler_factor = 1.0f;
  float occlusion_01 = 0.0f;
};

struct SpatialEvaluation {
  float distance_m = 0.0f;
  float distance_gain = 1.0f;
  float cone_gain = 1.0f;
  float total_gain = 1.0f;
  float azimuth_rad = 0.0f;    // 0 = front, +pi/2 = right, -pi/2 = left
  float elevation_rad = 0.0f;  // +pi/2 = above
  float pan_minus1_to_1 = 0.0f;
  float doppler_pitch = 1.0f;
  float air_lpf_hz = 18000.0f;
  float itd_samples_l = 0.0f;
  float itd_samples_r = 0.0f;
  float ild_l = 1.0f;
  float ild_r = 1.0f;
};

// Pure geometric evaluation (testable & deterministic)
SpatialEvaluation evaluate_spatial(const SpatialParams& src, const ListenerState& listener,
                                   float sample_rate,
                                   float speed_of_sound_mps = kDefaultSpeedOfSoundMps) noexcept;

// Stateful per-voice binaural HRTF / stereo spatializer + occlusion/air filter (zero heap alloc)
class SpatialVoiceProcessor {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;

  void configure(const SpatialEvaluation& eval, float occlusion_01, OutputLayout layout) noexcept;

  void process_sample(float mono_in, float& out_l, float& out_r) noexcept;

 private:
  float sample_rate_ = 48000.0f;
  OutputLayout layout_ = OutputLayout::HeadphonesHRTF;
  float gain_l_ = 0.707f;
  float gain_r_ = 0.707f;
  float itd_l_ = 0.0f;
  float itd_r_ = 0.0f;

  dsp::BiquadFilter air_occ_lpf_;
  dsp::BiquadFilter head_shadow_l_;
  dsp::BiquadFilter head_shadow_r_;
  dsp::BiquadFilter pinna_l_;
  dsp::BiquadFilter pinna_r_;
  dsp::FractionalDelayLine<64> itd_delay_l_;
  dsp::FractionalDelayLine<64> itd_delay_r_;
};

}  // namespace iae::spatial
