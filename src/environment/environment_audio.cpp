#include "environment/environment_audio.hpp"

#include <algorithm>
#include <cmath>

namespace iae::environment {

void EnvironmentAudioEngine::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  inv_sr_ = 1.0f / sample_rate_;
  reset();
}

void EnvironmentAudioEngine::reset() noexcept {
  time_sec_ = 0.0;
  smooth_weather_ = target_weather_;
  bird_env_ = 0.0f;
  thunder_env_ = 0.0f;
  rain_drop_env_ = 0.0f;
  creak_env_ = 0.0f;
  filter_tick_ = 0;

  wind_bpf_l_.reset();
  wind_bpf_r_.reset();
  canopy_bpf_l_.reset();
  canopy_bpf_r_.reset();
  rain_filter_l_.reset();
  rain_filter_r_.reset();
  thunder_lpf_.reset();
  water_bpf_.reset();
  shelter_lpf_l_.reset();
  shelter_lpf_r_.reset();

  wind_bpf_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 320.0f, 1.4f);
  wind_bpf_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 345.0f, 1.4f);
  canopy_bpf_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 540.0f, 1.2f);
  canopy_bpf_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 590.0f, 1.2f);
  rain_filter_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 2200.0f, 0.7f);
  rain_filter_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 2350.0f, 0.7f);
  thunder_lpf_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, 140.0f, 0.8f);
  water_bpf_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 780.0f, 0.85f);
  shelter_lpf_l_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, 16000.0f, 0.707f);
  shelter_lpf_r_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, 16000.0f, 0.707f);
}

void EnvironmentAudioEngine::trigger_thunder(float intensity_01) noexcept {
  thunder_env_ = std::max(thunder_env_, clampf(intensity_01, 0.1f, 1.0f));
}

void EnvironmentAudioEngine::render_sample(float wind_exposure_01, float exterior_lpf_hz,
                                           float& env_l, float& env_r,
                                           float& weather_l, float& weather_r) noexcept {
  time_sec_ += static_cast<double>(inv_sr_);

  // Smooth weather transitions (~250 ms)
  const float alpha = 1.0f / (0.25f * sample_rate_);
  smooth_weather_.wind_speed_mps +=
      (clampf(target_weather_.wind_speed_mps, 0.0f, 35.0f) - smooth_weather_.wind_speed_mps) * alpha;
  smooth_weather_.rain_intensity_01 +=
      (clampf(target_weather_.rain_intensity_01, 0.0f, 1.0f) - smooth_weather_.rain_intensity_01) * alpha;
  smooth_weather_.thunder_activity_01 +=
      (clampf(target_weather_.thunder_activity_01, 0.0f, 1.0f) - smooth_weather_.thunder_activity_01) * alpha;
  smooth_weather_.sheltered_01 +=
      (clampf(target_weather_.sheltered_01, 0.0f, 1.0f) - smooth_weather_.sheltered_01) * alpha;
  smooth_weather_.snow_01 +=
      (clampf(target_weather_.snow_01, 0.0f, 1.0f) - smooth_weather_.snow_01) * alpha;

  const float wind_norm = clampf(smooth_weather_.wind_speed_mps / 22.0f, 0.0f, 1.25f);
  // Incommensurate slow gusts (periods ~7.3s, 11.9s, 19.1s -> non-repetitive)
  const float gust = 0.65f + 0.22f * std::sin(static_cast<float>(time_sec_ * 0.86)) +
                     0.13f * std::sin(static_cast<float>(time_sec_ * 0.53 + 1.1));

  // Periodically update rain-surface & shelter filters
  if ((filter_tick_++ & 127u) == 0u) {
    const float wind_fc = clampf(190.0f + wind_norm * 420.0f * gust, 120.0f, 1400.0f);
    wind_bpf_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, wind_fc, 1.3f);
    wind_bpf_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, wind_fc * 1.08f, 1.3f);
    const float canopy_fc = clampf(420.0f + wind_norm * 580.0f * gust, 260.0f, 2200.0f);
    canopy_bpf_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, canopy_fc, 1.2f);
    canopy_bpf_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, canopy_fc * 1.09f, 1.2f);

    // Rain spectral profile per surface (Directive Section 18)
    float rain_fc = 2100.0f;
    float rain_q = 0.75f;
    switch (target_weather_.rain_surface) {
      case RainSurface::VehicleMetal: rain_fc = 3400.0f; rain_q = 1.6f; break;
      case RainSurface::Windows:      rain_fc = 4200.0f; rain_q = 1.9f; break;
      case RainSurface::Soil:         rain_fc = 1400.0f; rain_q = 0.7f; break;
      case RainSurface::Water:        rain_fc = 2600.0f; rain_q = 1.0f; break;
      case RainSurface::Roofs:        rain_fc = 1850.0f; rain_q = 1.3f; break;
      case RainSurface::Vegetation:   rain_fc = 2950.0f; rain_q = 0.85f; break;
    }
    rain_filter_l_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, rain_fc, rain_q);
    rain_filter_r_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, rain_fc * 1.06f, rain_q);

    const float eff_lpf = std::min(
        exterior_lpf_hz, 18000.0f * std::pow(0.06f, smooth_weather_.sheltered_01));
    shelter_lpf_l_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                             clampf(eff_lpf, 350.0f, 18500.0f), 0.707f);
    shelter_lpf_r_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                             clampf(eff_lpf, 350.0f, 18500.0f), 0.707f);
  }

  const float pl = pink_l_.next();
  const float pr = pink_r_.next();
  const float wl = rng_l_.next_bipolar();
  const float wr = rng_r_.next_bipolar();

  // ---------------- 1. WEATHER BED (Wind + Surface-Specific Rain + Thunder) ----------------
  const float exp_scale = clampf(wind_exposure_01, 0.08f, 1.0f);
  float w_l = wind_bpf_l_.process(pl) * wind_norm * gust * 0.28f * exp_scale;
  float w_r = wind_bpf_r_.process(pr) * wind_norm * gust * 0.28f * exp_scale;

  // Rain bed + discrete metallic/glass/water droplet patters
  const float rain = smooth_weather_.rain_intensity_01;
  if (rain > 0.01f) {
    const float drop_prob = 0.996f - 0.025f * rain;
    if (rng_l_.next_unipolar() > drop_prob) {
      rain_drop_env_ = std::max(rain_drop_env_, 0.35f + 0.65f * rain);
    }
    const float metallic_ping =
        (target_weather_.rain_surface == RainSurface::VehicleMetal ||
         target_weather_.rain_surface == RainSurface::Windows)
            ? std::sin(static_cast<float>(time_sec_) * 1850.0f) * rain_drop_env_ * 0.12f
            : 0.0f;
    w_l += (rain_filter_l_.process(wl * 0.55f + pl * 0.45f) + metallic_ping) * rain * 0.28f;
    w_r += (rain_filter_r_.process(wr * 0.55f + pr * 0.45f) - metallic_ping * 0.7f) * rain * 0.28f;
    rain_drop_env_ *= 0.991f;
  }

  // Stochastic distant thunderstorm rumbles
  if (smooth_weather_.thunder_activity_01 > 0.05f && thunder_env_ < 0.02f) {
    if (rng_l_.next_unipolar() > (1.0f - 0.000004f * smooth_weather_.thunder_activity_01)) {
      thunder_env_ = 0.55f + 0.45f * smooth_weather_.thunder_activity_01;
    }
  }
  if (thunder_env_ > 0.001f) {
    thunder_rumble_phase_ += 34.0f * inv_sr_;
    if (thunder_rumble_phase_ >= 1.0f) thunder_rumble_phase_ -= 1.0f;
    const float roll = thunder_lpf_.process(pl * 1.4f + wl * 0.6f) *
                       (0.65f + 0.35f * std::sin(thunder_rumble_phase_ * kTwoPi));
    w_l += roll * thunder_env_ * 0.65f;
    w_r += roll * thunder_env_ * 0.60f;
    thunder_env_ *= 0.99996f;
  }

  // ---------------- 2. EVOLVING BIOME SOUNDSCAPES (10 environments) ----------------
  float e_l = 0.0f;
  float e_r = 0.0f;

  // Time-of-day diurnal cycle (daytime birds vs dusk/night insects)
  const float tod = target_weather_.time_of_day_hours;
  const bool daytime = (tod >= 6.0f && tod <= 19.5f);
  const float cold_damp = (target_weather_.temperature_c <= 2.0f || smooth_weather_.snow_01 > 0.4f)
                              ? 0.15f
                              : 1.0f;

  switch (target_soundscape_) {
    case SoundscapeKind::OpenField:
    case SoundscapeKind::Agricultural: {
      // Grass rustle + open breeze + occasional birds/insects
      e_l += pl * (0.045f + 0.06f * wind_norm * gust);
      e_r += pr * (0.045f + 0.06f * wind_norm * gust);
      break;
    }
    case SoundscapeKind::Forest: {
      // Dedicated canopy filter so weather wind filter state is never double-clocked!
      e_l += (pl * 0.08f + canopy_bpf_l_.process(wl) * 0.06f) * (0.6f + 0.6f * gust);
      e_r += (pr * 0.08f + canopy_bpf_r_.process(wr) * 0.06f) * (0.6f + 0.6f * gust);
      break;
    }
    case SoundscapeKind::River:
    case SoundscapeKind::Lake:
    case SoundscapeKind::Marsh: {
      const float flow = (target_soundscape_ == SoundscapeKind::River) ? 0.22f
                         : (target_soundscape_ == SoundscapeKind::Marsh ? 0.11f : 0.09f);
      const float water_mod = 0.80f + 0.20f * std::sin(static_cast<float>(time_sec_ * 1.4));
      const float wat = water_bpf_.process((wl + pl) * 0.5f) * flow * water_mod;
      e_l += wat;
      e_r += wat * 0.92f + pr * 0.03f;
      break;
    }
    case SoundscapeKind::Village:
    case SoundscapeKind::Urban:
    case SoundscapeKind::Industrial: {
      // Low urban/industrial hum + occasional structure creak
      const float base_hum = (target_soundscape_ == SoundscapeKind::Industrial) ? 0.075f : 0.035f;
      const float hum = std::sin(static_cast<float>(time_sec_ * kTwoPi * 52.0)) * base_hum * 0.35f;
      e_l += pl * base_hum + hum;
      e_r += pr * base_hum + hum;
      if (rng_r_.next_unipolar() > 0.99993f) creak_env_ = 0.35f;
      if (creak_env_ > 0.001f) {
        const float crk = std::sin(creak_env_ * 180.0f) * creak_env_ * 0.08f;
        e_l += crk;
        e_r += crk * 0.6f;
        creak_env_ *= 0.9985f;
      }
      break;
    }
    case SoundscapeKind::Snowfield: {
      // Crisp whistling high-altitude wind using dedicated soundscape filter
      e_l += canopy_bpf_l_.process(pl) * 0.12f * gust;
      e_r += canopy_bpf_r_.process(pr) * 0.12f * gust;
      break;
    }
    case SoundscapeKind::Count:
      break;
  }

  // Sparse natural birdsong during mild daytime weather
  if (daytime && rain < 0.35f && cold_damp > 0.5f &&
      (target_soundscape_ == SoundscapeKind::Forest ||
       target_soundscape_ == SoundscapeKind::OpenField ||
       target_soundscape_ == SoundscapeKind::Village ||
       target_soundscape_ == SoundscapeKind::River)) {
    if (bird_env_ < 0.005f && rng_l_.next_unipolar() > 0.99995f) {
      bird_env_ = 0.12f;
      bird_freq_ = 2200.0f + rng_r_.next_unipolar() * 1900.0f;
    }
    if (bird_env_ > 0.001f) {
      const float chirp_hz = bird_freq_ + 480.0f * std::sin(static_cast<float>(time_sec_) * 42.0f);
      bird_phase_ += chirp_hz * inv_sr_;
      if (bird_phase_ >= 1.0f) bird_phase_ -= 1.0f;
      const float b = std::sin(bird_phase_ * kTwoPi) * bird_env_;
      e_l += b * 0.8f;
      e_r += b * 0.45f;
      bird_env_ *= 0.9992f;
    }
  } else if (!daytime && cold_damp > 0.5f && rain < 0.3f) {
    // Subtle nighttime insect pulse chorus
    insect_phase_ += 4350.0f * inv_sr_;
    if (insect_phase_ >= 1.0f) insect_phase_ -= 1.0f;
    const float pulse = std::max(0.0f, std::sin(static_cast<float>(time_sec_ * 28.0)));
    const float ins = std::sin(insect_phase_ * kTwoPi) * pulse * 0.015f;
    e_l += ins * 0.6f;
    e_r += ins;
  }

  // Apply interior/shelter attenuation smoothly
  const float shelter_gain = 1.0f - 0.55f * smooth_weather_.sheltered_01;
  env_l = shelter_lpf_l_.process(e_l) * shelter_gain;
  env_r = shelter_lpf_r_.process(e_r) * shelter_gain;
  weather_l = w_l * (1.0f - 0.35f * smooth_weather_.sheltered_01);
  weather_r = w_r * (1.0f - 0.35f * smooth_weather_.sheltered_01);
}

}  // namespace iae::environment
