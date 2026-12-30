#include "spatial/spatializer.hpp"

#include <algorithm>
#include <cmath>

namespace iae::spatial {

SpatialEvaluation evaluate_spatial(const SpatialParams& src, const ListenerState& listener,
                                   float sample_rate, float speed_of_sound_mps) noexcept {
  SpatialEvaluation ev{};
  const Vec3 to_src = src.position - listener.position;
  const float dist = length(to_src);
  ev.distance_m = dist;

  // Distance attenuation (inverse-distance clamped + smooth max-distance taper)
  const float ref_d = std::max(0.5f, src.ref_distance_m);
  const float max_d = std::max(ref_d + 1.0f, src.max_distance_m);
  if (dist >= max_d) {
    ev.distance_gain = 0.0f;
  } else {
    const float d_eff = std::max(ref_d, dist);
    const float inv_att = ref_d / (ref_d + std::max(0.0f, src.rolloff) * (d_eff - ref_d));
    const float edge_fade = (dist > max_d * 0.85f)
                                ? clampf(1.0f - (dist - max_d * 0.85f) / (max_d * 0.15f), 0.0f, 1.0f)
                                : 1.0f;
    ev.distance_gain = clampf(inv_att * edge_fade, 0.0f, 1.0f);
  }

  // Listener orthonormal basis (+X forward, +Y up, +Z right) — guaranteed non-degenerate even if up || fwd!
  const Vec3 fwd = normalize_safe(listener.forward, {1.0f, 0.0f, 0.0f});
  Vec3 up_raw = normalize_safe(listener.up, {0.0f, 1.0f, 0.0f});
  if (std::fabs(dot(fwd, up_raw)) > 0.995f) {
    up_raw = (std::fabs(fwd.y) < 0.9f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
  }
  const Vec3 right = normalize_safe(cross(fwd, up_raw), {0.0f, 0.0f, 1.0f});
  const Vec3 up = normalize_safe(cross(right, fwd), {0.0f, 1.0f, 0.0f});

  const Vec3 dir_to_src = (dist > 1e-4f) ? (to_src / dist) : fwd;
  const float local_fwd = dot(dir_to_src, fwd);
  const float local_right = dot(dir_to_src, right);
  const float local_up = dot(dir_to_src, up);

  ev.azimuth_rad = std::atan2(local_right, local_fwd);
  ev.elevation_rad = std::asin(clampf(local_up, -1.0f, 1.0f));
  ev.pan_minus1_to_1 = clampf(local_right, -1.0f, 1.0f);

  // Directional emission cone
  if (src.inner_cone_cos > -0.999f) {
    const Vec3 src_fwd = normalize_safe(src.forward, {1.0f, 0.0f, 0.0f});
    const Vec3 src_to_listener = dir_to_src * -1.0f;
    const float cos_ang = dot(src_fwd, src_to_listener);
    if (cos_ang >= src.inner_cone_cos) {
      ev.cone_gain = 1.0f;
    } else if (cos_ang <= src.outer_cone_cos) {
      ev.cone_gain = clampf(src.outer_cone_gain, 0.0f, 1.0f);
    } else {
      const float denom = std::max(1e-4f, src.inner_cone_cos - src.outer_cone_cos);
      const float t = clampf((cos_ang - src.outer_cone_cos) / denom, 0.0f, 1.0f);
      ev.cone_gain = src.outer_cone_gain + t * (1.0f - src.outer_cone_gain);
    }
  } else {
    ev.cone_gain = 1.0f;
  }

  // Occlusion attenuation (volume reduction + LPF handled in processor)
  const float occ_gain = 1.0f - clampf(src.occlusion_01, 0.0f, 1.0f) * 0.62f;
  ev.total_gain = ev.distance_gain * ev.cone_gain * occ_gain;

  // Doppler shift (safe bounded pitch ratio)
  const float c = std::max(100.0f, speed_of_sound_mps);
  if (src.doppler_factor > 1e-4f && dist > 1e-3f) {
    // Radial velocity along line from listener to source: positive = moving away
    const float v_src = dot(src.velocity, dir_to_src);
    const float v_lst = dot(listener.velocity, dir_to_src);
    const float num = clampf(c - v_lst * src.doppler_factor, 0.5f * c, 1.5f * c);
    const float den = clampf(c + v_src * src.doppler_factor, 0.5f * c, 1.5f * c);
    ev.doppler_pitch = clampf(num / den, 0.55f, 1.85f);
  } else {
    ev.doppler_pitch = 1.0f;
  }

  // Air absorption HF rolloff with distance
  const float dist_ratio = clampf(dist / max_d, 0.0f, 1.0f);
  ev.air_lpf_hz = 18500.0f * std::pow(0.08f, dist_ratio);

  // Binaural HRTF ITD (Woodworth-Schlosberg spherical head radius a = 0.0875 m)
  const float sin_az = std::sin(ev.azimuth_rad);
  const float abs_az = std::fabs(ev.azimuth_rad);
  const float head_radius = 0.0875f;
  const float itd_sec =
      (head_radius / c) * (std::fabs(sin_az) + std::min(abs_az, kPi * 0.5f)) * 0.5f;
  const float itd_samples = clampf(itd_sec * sample_rate, 0.0f, 44.0f);

  if (sin_az >= 0.0f) {
    // Source on right -> left ear delayed
    ev.itd_samples_l = itd_samples;
    ev.itd_samples_r = 0.0f;
  } else {
    ev.itd_samples_l = 0.0f;
    ev.itd_samples_r = itd_samples;
  }

  // Constant-power + ILD head-shadow gain
  const float pan_angle = (ev.pan_minus1_to_1 + 1.0f) * 0.25f * kPi;
  ev.ild_l = std::cos(pan_angle);
  ev.ild_r = std::sin(pan_angle);

  return ev;
}

void SpatialVoiceProcessor::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  reset();
}

void SpatialVoiceProcessor::reset() noexcept {
  air_occ_lpf_.reset();
  head_shadow_l_.reset();
  head_shadow_r_.reset();
  pinna_l_.reset();
  pinna_r_.reset();
  itd_delay_l_.clear();
  itd_delay_r_.clear();
}

void SpatialVoiceProcessor::configure(const SpatialEvaluation& eval, float occlusion_01,
                                      OutputLayout layout) noexcept {
  layout_ = layout;
  const float occ = clampf(occlusion_01, 0.0f, 1.0f);
  const float occ_cutoff = 18500.0f * std::pow(0.035f, occ);
  const float cutoff = std::min(eval.air_lpf_hz, occ_cutoff);
  air_occ_lpf_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                         clampf(cutoff, 280.0f, 19000.0f), 0.707f);

  if (layout == OutputLayout::Mono) {
    gain_l_ = eval.total_gain * 0.7071f;
    gain_r_ = eval.total_gain * 0.7071f;
    itd_l_ = itd_r_ = 0.0f;
    return;
  }

  gain_l_ = eval.total_gain * eval.ild_l;
  gain_r_ = eval.total_gain * eval.ild_r;

  if (layout == OutputLayout::HeadphonesHRTF) {
    itd_l_ = eval.itd_samples_l;
    itd_r_ = eval.itd_samples_r;
    // Contralateral head-shadow shelving attenuation on far ear
    const float pan = eval.pan_minus1_to_1;
    const float shadow_l_db = (pan > 0.0f) ? (-7.5f * pan) : (1.5f * (-pan));
    const float shadow_r_db = (pan < 0.0f) ? (-7.5f * (-pan)) : (1.5f * pan);
    head_shadow_l_.configure(dsp::BiquadFilter::Type::HighShelf, sample_rate_, 1800.0f, 0.7f,
                             shadow_l_db);
    head_shadow_r_.configure(dsp::BiquadFilter::Type::HighShelf, sample_rate_, 1800.0f, 0.7f,
                             shadow_r_db);
    // Front-back & elevation pinna cue notch/shelf (shifts notch from ~6.5 kHz to ~10 kHz)
    const float back_factor = clampf(-std::cos(eval.azimuth_rad), 0.0f, 1.0f);
    const float elev_norm = clampf(eval.elevation_rad / (kPi * 0.5f), -1.0f, 1.0f);
    const float pinna_freq = clampf(7200.0f + elev_norm * 2400.0f - back_factor * 1400.0f,
                                    3200.0f, 11500.0f);
    const float pinna_db = -3.5f - back_factor * 3.5f;
    pinna_l_.configure(dsp::BiquadFilter::Type::PeakEq, sample_rate_, pinna_freq, 2.2f, pinna_db);
    pinna_r_.configure(dsp::BiquadFilter::Type::PeakEq, sample_rate_, pinna_freq, 2.2f, pinna_db);
  } else {
    itd_l_ = itd_r_ = 0.0f;
  }
}

void SpatialVoiceProcessor::process_sample(float mono_in, float& out_l, float& out_r) noexcept {
  const float filtered = air_occ_lpf_.process(mono_in);
  if (layout_ == OutputLayout::HeadphonesHRTF) {
    itd_delay_l_.push(filtered);
    itd_delay_r_.push(filtered);
    const float dl = itd_delay_l_.read_linear(itd_l_);
    const float dr = itd_delay_r_.read_linear(itd_r_);
    out_l = pinna_l_.process(head_shadow_l_.process(dl)) * gain_l_;
    out_r = pinna_r_.process(head_shadow_r_.process(dr)) * gain_r_;
  } else {
    out_l = filtered * gain_l_;
    out_r = filtered * gain_r_;
  }
}

}  // namespace iae::spatial
