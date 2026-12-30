#include "mixer/audio_mixer.hpp"

#include <algorithm>
#include <cmath>

namespace iae::mixer {

void AudioMixer::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  for (size_t i = 0; i < kBusCount; ++i) {
    bus_cfg_[i] = BusConfig{};
    bus_peaks_[i] = 0.0f;
  }
  // Balanced initial defaults
  bus_cfg_[static_cast<size_t>(BusId::Master)].reverb_send = 0.0f;
  bus_cfg_[static_cast<size_t>(BusId::Vehicles)].reverb_send = 0.0f;
  bus_cfg_[static_cast<size_t>(BusId::VehicleEngines)].reverb_send = 0.14f;
  bus_cfg_[static_cast<size_t>(BusId::VehicleLocomotion)].reverb_send = 0.16f;
  bus_cfg_[static_cast<size_t>(BusId::VehicleMechanical)].reverb_send = 0.10f;
  bus_cfg_[static_cast<size_t>(BusId::GameplayEffects)].reverb_send = 0.28f;
  bus_cfg_[static_cast<size_t>(BusId::Explosions)].reverb_send = 0.42f;
  bus_cfg_[static_cast<size_t>(BusId::Environment)].reverb_send = 0.18f;
  bus_cfg_[static_cast<size_t>(BusId::Weather)].reverb_send = 0.12f;
  bus_cfg_[static_cast<size_t>(BusId::Voices)].reverb_send = 0.08f;
  bus_cfg_[static_cast<size_t>(BusId::Radio)].reverb_send = 0.03f;
  bus_cfg_[static_cast<size_t>(BusId::Interface)].reverb_send = 0.0f;
  bus_cfg_[static_cast<size_t>(BusId::Music)].gain_linear = 0.65f;
  bus_cfg_[static_cast<size_t>(BusId::Music)].reverb_send = 0.0f;

  reverb_.init(sample_rate_);
  master_comp_.init(sample_rate_);
  limiter_.init(sample_rate_, -0.35f, 55.0f);
  apply_dynamic_range_preset();
  reset();
}

void AudioMixer::reset() noexcept {
  for (size_t i = 0; i < kBusCount; ++i) {
    bus_l_[i].fill(0.0f);
    bus_r_[i].fill(0.0f);
    bus_low_l_[i].reset();
    bus_low_r_[i].reset();
    bus_high_l_[i].reset();
    bus_high_r_[i].reset();
    bus_peaks_[i] = 0.0f;
  }
  reverb_in_l_.fill(0.0f);
  reverb_in_r_.fill(0.0f);
  reverb_.reset();
  limiter_.reset();
  sc_explosion_env_ = 0.0f;
  sc_voice_env_ = 0.0f;
  master_peak_l_ = master_peak_r_ = master_rms_l_ = master_rms_r_ = 0.0f;
}

void AudioMixer::set_bus_gain(BusId id, float gain_linear) noexcept {
  bus_cfg_[static_cast<size_t>(id)].gain_linear = clampf(gain_linear, 0.0f, 4.0f);
}

void AudioMixer::set_bus_mute(BusId id, bool muted) noexcept {
  bus_cfg_[static_cast<size_t>(id)].muted = muted;
}

void AudioMixer::set_bus_eq(BusId id, float low_shelf_db, float high_shelf_db) noexcept {
  const size_t idx = static_cast<size_t>(id);
  bus_cfg_[idx].low_shelf_db = clampf(low_shelf_db, -18.0f, 18.0f);
  bus_cfg_[idx].high_shelf_db = clampf(high_shelf_db, -18.0f, 18.0f);
  const auto low_type = (std::fabs(bus_cfg_[idx].low_shelf_db) > 0.05f)
                            ? dsp::BiquadFilter::Type::LowShelf
                            : dsp::BiquadFilter::Type::Bypass;
  const auto high_type = (std::fabs(bus_cfg_[idx].high_shelf_db) > 0.05f)
                             ? dsp::BiquadFilter::Type::HighShelf
                             : dsp::BiquadFilter::Type::Bypass;
  bus_low_l_[idx].configure(low_type, sample_rate_, 180.0f, 0.707f, bus_cfg_[idx].low_shelf_db);
  bus_low_r_[idx].configure(low_type, sample_rate_, 180.0f, 0.707f, bus_cfg_[idx].low_shelf_db);
  bus_high_l_[idx].configure(high_type, sample_rate_, 4200.0f, 0.707f, bus_cfg_[idx].high_shelf_db);
  bus_high_r_[idx].configure(high_type, sample_rate_, 4200.0f, 0.707f, bus_cfg_[idx].high_shelf_db);
}

void AudioMixer::set_bus_reverb_send(BusId id, float send_01) noexcept {
  bus_cfg_[static_cast<size_t>(id)].reverb_send = clampf(send_01, 0.0f, 1.0f);
}

void AudioMixer::set_accessibility(const AccessibilitySettings& settings) noexcept {
  access_ = settings;
  apply_dynamic_range_preset();
}

void AudioMixer::apply_dynamic_range_preset() noexcept {
  switch (access_.dynamic_range) {
    case DynamicRangePreset::FullCinema:
      master_comp_.set_params(-10.0f, 2.0f, 12.0f, 160.0f, 0.5f);
      limiter_.set_ceiling_and_release(-0.3f, 50.0f);
      break;
    case DynamicRangePreset::Balanced:
      master_comp_.set_params(-14.0f, 3.0f, 8.0f, 120.0f, 1.5f);
      limiter_.set_ceiling_and_release(-0.35f, 55.0f);
      break;
    case DynamicRangePreset::NightMode:
      master_comp_.set_params(-22.0f, 5.5f, 4.0f, 90.0f, 3.5f);
      limiter_.set_ceiling_and_release(-1.5f, 70.0f);
      break;
    case DynamicRangePreset::HearingAccessible:
      master_comp_.set_params(-24.0f, 7.0f, 2.5f, 80.0f, 4.0f);
      limiter_.set_ceiling_and_release(-3.0f, 90.0f);
      break;
  }
}

void AudioMixer::set_reverb_params(float t60_sec, float damping_01, float early_level,
                                   float room_scale) noexcept {
  reverb_t60_ = clampf(t60_sec, 0.12f, 6.0f);
  reverb_.set_parameters(reverb_t60_, damping_01, early_level, room_scale);
}

void AudioMixer::begin_block(uint32_t frames) noexcept {
  const uint32_t n = std::min(frames, kMaxBlockFrames);
  for (size_t i = 0; i < kBusCount; ++i) {
    std::fill_n(bus_l_[i].data(), n, 0.0f);
    std::fill_n(bus_r_[i].data(), n, 0.0f);
  }
  std::fill_n(reverb_in_l_.data(), n, 0.0f);
  std::fill_n(reverb_in_r_.data(), n, 0.0f);
}

void AudioMixer::add_to_bus(BusId id, const float* left, const float* right, uint32_t frames,
                            float reverb_send_override) noexcept {
  const size_t idx = static_cast<size_t>(id);
  const uint32_t n = std::min(frames, kMaxBlockFrames);
  const bool is_veh_child =
      (id == BusId::VehicleEngines || id == BusId::VehicleLocomotion || id == BusId::VehicleMechanical);
  const bool parent_muted = is_veh_child && bus_cfg_[static_cast<size_t>(BusId::Vehicles)].muted;
  const bool muted =
      bus_cfg_[idx].muted || parent_muted || bus_cfg_[static_cast<size_t>(BusId::Master)].muted;
  const float parent_gain =
      is_veh_child ? bus_cfg_[static_cast<size_t>(BusId::Vehicles)].gain_linear : 1.0f;
  const float base_rsend = (reverb_send_override >= 0.0f) ? clampf(reverb_send_override, 0.0f, 1.0f)
                                                          : bus_cfg_[idx].reverb_send;
  const float rsend = muted ? 0.0f : (base_rsend * bus_cfg_[idx].gain_linear * parent_gain);
  for (uint32_t f = 0; f < n; ++f) {
    const float l = sanitize_float(left[f], 0.0f);
    const float r = sanitize_float(right[f], 0.0f);
    bus_l_[idx][f] += l;
    bus_r_[idx][f] += r;
    if (rsend > 1e-4f) {
      reverb_in_l_[f] += l * rsend;
      reverb_in_r_[f] += r * rsend;
    }
  }
}

void AudioMixer::add_sample_to_bus(BusId id, uint32_t frame_idx, float l, float r,
                                   float reverb_send_override) noexcept {
  if (frame_idx >= kMaxBlockFrames) return;
  const size_t idx = static_cast<size_t>(id);
  l = sanitize_float(l, 0.0f);
  r = sanitize_float(r, 0.0f);
  bus_l_[idx][frame_idx] += l;
  bus_r_[idx][frame_idx] += r;
  const bool is_veh_child =
      (id == BusId::VehicleEngines || id == BusId::VehicleLocomotion || id == BusId::VehicleMechanical);
  const bool parent_muted = is_veh_child && bus_cfg_[static_cast<size_t>(BusId::Vehicles)].muted;
  const bool muted =
      bus_cfg_[idx].muted || parent_muted || bus_cfg_[static_cast<size_t>(BusId::Master)].muted;
  if (muted) return;
  const float parent_gain =
      is_veh_child ? bus_cfg_[static_cast<size_t>(BusId::Vehicles)].gain_linear : 1.0f;
  const float base_rsend = (reverb_send_override >= 0.0f) ? clampf(reverb_send_override, 0.0f, 1.0f)
                                                          : bus_cfg_[idx].reverb_send;
  const float rsend = base_rsend * bus_cfg_[idx].gain_linear * parent_gain;
  if (rsend > 1e-4f) {
    reverb_in_l_[frame_idx] += l * rsend;
    reverb_in_r_[frame_idx] += r * rsend;
  }
}

void AudioMixer::finalize_block(float* out_interleaved_stereo, uint32_t frames) noexcept {
  const uint32_t n = std::min(frames, kMaxBlockFrames);
  if (!out_interleaved_stereo || n == 0) return;

  // Apply per-bus gain/mute/EQ and record bus peaks
  auto process_leaf = [&](BusId id, float extra_gain = 1.0f) noexcept {
    const size_t idx = static_cast<size_t>(id);
    const BusConfig& cfg = bus_cfg_[idx];
    const float g = cfg.muted ? 0.0f : (cfg.gain_linear * extra_gain);
    const bool use_eq = (std::fabs(cfg.low_shelf_db) > 0.05f || std::fabs(cfg.high_shelf_db) > 0.05f);
    float pk = 0.0f;
    for (uint32_t f = 0; f < n; ++f) {
      float l = bus_l_[idx][f] * g;
      float r = bus_r_[idx][f] * g;
      if (use_eq) {
        l = bus_high_l_[idx].process(bus_low_l_[idx].process(l));
        r = bus_high_r_[idx].process(bus_low_r_[idx].process(r));
      }
      bus_l_[idx][f] = l;
      bus_r_[idx][f] = r;
      pk = std::max(pk, std::max(std::fabs(l), std::fabs(r)));
    }
    bus_peaks_[idx] = pk;
  };

  // Reduced transient intensity accessibility option tames loud discharges & explosions
  const float transient_scale = access_.reduced_transient_intensity ? 0.55f : 1.0f;

  // 1. Sub-buses under Vehicles -> fold into Vehicles parent bus
  process_leaf(BusId::VehicleEngines);
  process_leaf(BusId::VehicleLocomotion);
  process_leaf(BusId::VehicleMechanical);
  {
    const size_t v_idx = static_cast<size_t>(BusId::Vehicles);
    const size_t e_idx = static_cast<size_t>(BusId::VehicleEngines);
    const size_t l_idx = static_cast<size_t>(BusId::VehicleLocomotion);
    const size_t m_idx = static_cast<size_t>(BusId::VehicleMechanical);
    for (uint32_t f = 0; f < n; ++f) {
      bus_l_[v_idx][f] += bus_l_[e_idx][f] + bus_l_[l_idx][f] + bus_l_[m_idx][f];
      bus_r_[v_idx][f] += bus_r_[e_idx][f] + bus_r_[l_idx][f] + bus_r_[m_idx][f];
    }
  }
  process_leaf(BusId::Vehicles);

  // 2. Remaining top-level buses
  process_leaf(BusId::GameplayEffects, transient_scale);
  process_leaf(BusId::Explosions, transient_scale);
  process_leaf(BusId::Environment);
  process_leaf(BusId::Weather);
  process_leaf(BusId::Voices);
  process_leaf(BusId::Radio);
  process_leaf(BusId::Interface);
  process_leaf(BusId::Music);

  // 3. Sidechain ducking envelopes (Explosions duck Env/Music; Voices/Radio duck Vehicles/Env)
  const float exp_peak = bus_peaks_[static_cast<size_t>(BusId::Explosions)];
  const float vox_peak = std::max(bus_peaks_[static_cast<size_t>(BusId::Voices)],
                                  bus_peaks_[static_cast<size_t>(BusId::Radio)]);
  sc_explosion_env_ = (exp_peak > sc_explosion_env_) ? (0.4f * sc_explosion_env_ + 0.6f * exp_peak)
                                                     : (0.94f * sc_explosion_env_ + 0.06f * exp_peak);
  sc_voice_env_ = (vox_peak > sc_voice_env_) ? (0.35f * sc_voice_env_ + 0.65f * vox_peak)
                                             : (0.92f * sc_voice_env_ + 0.08f * vox_peak);

  const float exp_duck = 1.0f / (1.0f + clampf(sc_explosion_env_, 0.0f, 2.0f) * 0.9f);
  const float vox_duck = 1.0f / (1.0f + clampf(sc_voice_env_, 0.0f, 1.5f) * 0.65f);

  const BusConfig& master_cfg = bus_cfg_[static_cast<size_t>(BusId::Master)];
  const float master_gain = master_cfg.muted ? 0.0f : master_cfg.gain_linear;
  const bool master_eq =
      (std::fabs(master_cfg.low_shelf_db) > 0.05f || std::fabs(master_cfg.high_shelf_db) > 0.05f);
  constexpr size_t kMasterIdx = static_cast<size_t>(BusId::Master);

  float pk_l = 0.0f, pk_r = 0.0f;
  double sq_l = 0.0, sq_r = 0.0;

  for (uint32_t f = 0; f < n; ++f) {
    float wet_l = 0.0f, wet_r = 0.0f;
    reverb_.process_stereo(reverb_in_l_[f], reverb_in_r_[f], wet_l, wet_r);

    float l = bus_l_[static_cast<size_t>(BusId::Vehicles)][f] * vox_duck +
              bus_l_[static_cast<size_t>(BusId::GameplayEffects)][f] +
              bus_l_[static_cast<size_t>(BusId::Explosions)][f] +
              bus_l_[static_cast<size_t>(BusId::Environment)][f] * exp_duck * vox_duck +
              bus_l_[static_cast<size_t>(BusId::Weather)][f] * exp_duck +
              bus_l_[static_cast<size_t>(BusId::Voices)][f] +
              bus_l_[static_cast<size_t>(BusId::Radio)][f] +
              bus_l_[static_cast<size_t>(BusId::Interface)][f] +
              bus_l_[static_cast<size_t>(BusId::Music)][f] * exp_duck * vox_duck +
              wet_l * 0.45f;

    float r = bus_r_[static_cast<size_t>(BusId::Vehicles)][f] * vox_duck +
              bus_r_[static_cast<size_t>(BusId::GameplayEffects)][f] +
              bus_r_[static_cast<size_t>(BusId::Explosions)][f] +
              bus_r_[static_cast<size_t>(BusId::Environment)][f] * exp_duck * vox_duck +
              bus_r_[static_cast<size_t>(BusId::Weather)][f] * exp_duck +
              bus_r_[static_cast<size_t>(BusId::Voices)][f] +
              bus_r_[static_cast<size_t>(BusId::Radio)][f] +
              bus_r_[static_cast<size_t>(BusId::Interface)][f] +
              bus_r_[static_cast<size_t>(BusId::Music)][f] * exp_duck * vox_duck +
              wet_r * 0.45f;

    l *= master_gain;
    r *= master_gain;

    // Master bus EQ, compressor, and brickwall lookahead limiter
    if (master_eq) {
      l = bus_high_l_[kMasterIdx].process(bus_low_l_[kMasterIdx].process(l));
      r = bus_high_r_[kMasterIdx].process(bus_low_r_[kMasterIdx].process(r));
    }
    master_comp_.process_stereo(l, r);
    limiter_.process_stereo(l, r);

    if (access_.output_layout == OutputLayout::Mono) {
      const float m = 0.5f * (l + r);
      l = m;
      r = m;
    }

    out_interleaved_stereo[f * 2] = l;
    out_interleaved_stereo[f * 2 + 1] = r;

    pk_l = std::max(pk_l, std::fabs(l));
    pk_r = std::max(pk_r, std::fabs(r));
    sq_l += static_cast<double>(l) * l;
    sq_r += static_cast<double>(r) * r;
  }

  master_peak_l_ = pk_l;
  master_peak_r_ = pk_r;
  master_rms_l_ = static_cast<float>(std::sqrt(sq_l / static_cast<double>(n)));
  master_rms_r_ = static_cast<float>(std::sqrt(sq_r / static_cast<double>(n)));
  bus_peaks_[static_cast<size_t>(BusId::Master)] = std::max(pk_l, pk_r);
}

}  // namespace iae::mixer
