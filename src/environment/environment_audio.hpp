#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"

#include <cstdint>

namespace iae::environment {

struct WeatherAudioState {
  float wind_speed_mps = 4.5f;
  float wind_dir_rad = 0.65f;
  float rain_intensity_01 = 0.0f;
  float thunder_activity_01 = 0.0f;
  float wetness_01 = 0.1f;
  float time_of_day_hours = 14.0f;  // [0, 24) affects birds/insects/night chorus
  float temperature_c = 18.0f;
  float snow_01 = 0.0f;
  float sheltered_01 = 0.0f;        // 1.0 inside building/hull => muffled exterior + roof/metal rain
  RainSurface rain_surface = RainSurface::Soil;
};

// Procedural evolving environmental soundscapes (10 biomes) + dynamic weather engine
// Zero heap allocations, never loops short repetitive clips.
class EnvironmentAudioEngine {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;

  void set_soundscape(SoundscapeKind kind) noexcept { target_soundscape_ = kind; }
  SoundscapeKind soundscape() const noexcept { return target_soundscape_; }

  void set_weather(const WeatherAudioState& weather) noexcept { target_weather_ = weather; }
  const WeatherAudioState& weather() const noexcept { return target_weather_; }

  void trigger_thunder(float intensity_01 = 0.85f) noexcept;

  // Render stereo environment ambience & stereo weather beds
  void render_sample(float wind_exposure_01, float exterior_lpf_hz,
                     float& env_l, float& env_r,
                     float& weather_l, float& weather_r) noexcept;

 private:
  float sample_rate_ = 48000.0f;
  float inv_sr_ = 1.0f / 48000.0f;
  SoundscapeKind target_soundscape_ = SoundscapeKind::OpenField;
  WeatherAudioState target_weather_{};
  WeatherAudioState smooth_weather_{};

  // Evolving multi-rate modulation LFOs (incommensurate ratios => never repeats!)
  double time_sec_ = 0.0;
  float bird_env_ = 0.0f;
  float bird_freq_ = 2600.0f;
  float bird_phase_ = 0.0f;
  float insect_phase_ = 0.0f;
  float thunder_env_ = 0.0f;
  float thunder_rumble_phase_ = 0.0f;
  float rain_drop_env_ = 0.0f;
  float creak_env_ = 0.0f;
  uint32_t filter_tick_ = 0;

  dsp::FastRng rng_l_{0xE11A1001u};
  dsp::FastRng rng_r_{0xE11A2002u};
  dsp::PinkNoise pink_l_{0xA11B1001u};
  dsp::PinkNoise pink_r_{0xA11B2002u};

  dsp::BiquadFilter wind_bpf_l_;
  dsp::BiquadFilter wind_bpf_r_;
  dsp::BiquadFilter canopy_bpf_l_;
  dsp::BiquadFilter canopy_bpf_r_;
  dsp::BiquadFilter rain_filter_l_;
  dsp::BiquadFilter rain_filter_r_;
  dsp::BiquadFilter thunder_lpf_;
  dsp::BiquadFilter water_bpf_;
  dsp::BiquadFilter shelter_lpf_l_;
  dsp::BiquadFilter shelter_lpf_r_;
};

}  // namespace iae::environment
