#include "vehicles/vehicle_audio.hpp"

#include <algorithm>
#include <cmath>

namespace iae::vehicles {

void VehicleAudioVoice::init(uint32_t entity_id, const VehicleProfilePod& profile,
                             float sample_rate,
                             const streaming::AudioClip* idle_sample,
                             const streaming::AudioClip* load_sample) noexcept {
  entity_id_ = entity_id;
  profile_ = profile;
  sample_rate_ = std::max(8000.0f, sample_rate);
  inv_sr_ = 1.0f / sample_rate_;
  idle_sample_ = idle_sample;
  load_sample_ = load_sample;
  active_ = true;
  rng_.seed(0x9E3779B9u ^ (entity_id * 2654435761u));
  pink_.seed(0x85EBCA6Bu ^ (entity_id * 2246822519u));
  reset();
}

void VehicleAudioVoice::reset() noexcept {
  lifecycle_ = EngineLifecycle::Running;
  lifecycle_timer_ = 0.0f;
  smooth_rpm_ = profile_.idle_rpm;
  smooth_load_ = 0.1f;
  smooth_speed_ = 0.0f;
  smooth_turret_spd_ = 0.0f;
  smooth_elev_spd_ = 0.0f;
  smooth_doppler_ = 1.0f;
  terrain_weights_.fill(0.0f);
  terrain_weights_[static_cast<size_t>(TerrainSurface::Grass)] = 1.0f;

  crank_phase_ = trans_phase_ = turbo_phase_ = 0.0f;
  left_track_phase_ = right_track_phase_ = wheel_phase_ = 0.0f;
  turret_phase_ = elev_phase_ = brake_phase_ = misfire_phase_ = 0.0f;
  shift_env_ = stop_thud_env_ = hatch_env_ = susp_bump_env_ = damage_rattle_env_ = 0.0f;
  sample_cursor_idle_ = sample_cursor_load_ = 0.0;
  filter_update_counter_ = 0;

  exhaust_lpf_.reset();
  intake_bpf_.reset();
  terrain_bpf_.reset();
  hull_res_eq_.reset();
  track_bpf_.reset();

  exhaust_lpf_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                         profile_.exhaust_cutoff_hz, 0.85f);
  intake_bpf_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 1150.0f, 1.2f);
  terrain_bpf_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 550.0f, 0.9f);
  hull_res_eq_.configure(dsp::BiquadFilter::Type::PeakEq, sample_rate_,
                         profile_.interior_hull_res_hz, profile_.interior_hull_res_q, 6.0f);
  track_bpf_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 720.0f, 1.4f);
}

void VehicleAudioVoice::trigger_engine_start() noexcept {
  lifecycle_ = EngineLifecycle::Starting;
  lifecycle_timer_ = 0.0f;
}

void VehicleAudioVoice::trigger_engine_stop() noexcept {
  if (lifecycle_ != EngineLifecycle::Off) {
    lifecycle_ = EngineLifecycle::Stopping;
    lifecycle_timer_ = 0.0f;
  }
}

void VehicleAudioVoice::trigger_gear_shift(int /*prev_gear*/, int new_gear) noexcept {
  target_.gear = new_gear;
  shift_env_ = 1.0f;
}

void VehicleAudioVoice::trigger_mechanical_stop(ArticulationKind /*kind*/) noexcept {
  stop_thud_env_ = 1.0f;
}

void VehicleAudioVoice::trigger_hatch_or_door(ArticulationKind kind, bool opening) noexcept {
  hatch_env_ = 1.0f;
  hatch_pitch_ = (kind == ArticulationKind::Hatch) ? (opening ? 260.0f : 195.0f)
                                                   : (opening ? 340.0f : 230.0f);
}

void VehicleAudioVoice::trigger_damage_jolt(float damage_01) noexcept {
  damage_rattle_env_ = std::max(damage_rattle_env_, clampf(damage_01, 0.2f, 1.0f));
}

Vec3 VehicleAudioVoice::world_point(const Vec3& local_offset) const noexcept {
  const Vec3 fwd = normalize_safe(target_.forward, {1.0f, 0.0f, 0.0f});
  const Vec3 up{0.0f, 1.0f, 0.0f};
  const Vec3 right = normalize_safe(cross(fwd, up), {0.0f, 0.0f, 1.0f});
  return target_.position + fwd * local_offset.x + up * local_offset.y + right * local_offset.z;
}

float VehicleAudioVoice::synth_engine_sample(bool simplified_lod,
                                             float interior_blend_01,
                                             float doppler_pitch) noexcept {
  if (lifecycle_ == EngineLifecycle::Off) return 0.0f;

  // Lifecycle state machine (startup crank + catch, running, sputter shutdown)
  float lifecycle_gain = 1.0f;
  float effective_rpm = smooth_rpm_;
  float starter_crank = 0.0f;

  if (lifecycle_ == EngineLifecycle::Starting) {
    lifecycle_timer_ += inv_sr_;
    if (lifecycle_timer_ < 0.75f) {
      // Electric/inertial starter motor cranking + compression pulses
      const float crank_hz = 16.0f + lifecycle_timer_ * 12.0f;
      starter_crank = std::sin(kTwoPi * crank_hz * lifecycle_timer_) * 0.26f +
                      std::sin(kTwoPi * 310.0f * lifecycle_timer_) * 0.14f;
      effective_rpm = profile_.idle_rpm * (0.28f + 0.55f * (lifecycle_timer_ / 0.75f));
      lifecycle_gain = 0.55f + 0.45f * (lifecycle_timer_ / 0.75f);
    } else if (lifecycle_timer_ < 1.35f) {
      // Combustion catch flare
      const float t = (lifecycle_timer_ - 0.75f) / 0.60f;
      effective_rpm = profile_.idle_rpm * (1.42f - 0.42f * t);
      lifecycle_gain = 1.0f;
    } else {
      lifecycle_ = EngineLifecycle::Running;
    }
  } else if (lifecycle_ == EngineLifecycle::Stopping) {
    lifecycle_timer_ += inv_sr_;
    const float t = clampf(lifecycle_timer_ / 0.95f, 0.0f, 1.0f);
    effective_rpm = profile_.idle_rpm * (1.0f - 0.88f * t);
    // Final compression shudder
    lifecycle_gain = (1.0f - t) * (0.85f + 0.15f * std::sin(kTwoPi * 9.0f * lifecycle_timer_));
    if (t >= 1.0f) {
      lifecycle_ = EngineLifecycle::Off;
      return 0.0f;
    }
  }

  // Firing frequency f0 = (RPM / 60) * (cylinders / (stroke_cycle / 2)) * doppler_pitch
  const float firing_per_rev =
      static_cast<float>(profile_.cylinders) / std::max(1.0f, profile_.stroke_cycle * 0.5f);
  const float firing_hz =
      clampf((effective_rpm / 60.0f) * firing_per_rev * doppler_pitch, 12.0f, 680.0f);
  const float rpm_norm =
      clampf((effective_rpm - profile_.idle_rpm) / std::max(100.0f, profile_.max_rpm - profile_.idle_rpm),
             0.0f, 1.2f);
  const float load = clampf(smooth_load_, 0.0f, 1.0f);

  // Subtle mechanical timing jitter so combustion never sounds like a sterile synth buzz
  const float jitter = 1.0f + rng_.next_bipolar() * (0.004f + 0.015f * target_.engine_damage_01);
  crank_phase_ += firing_hz * jitter * inv_sr_;
  if (crank_phase_ >= 1.0f) crank_phase_ -= std::floor(crank_phase_);

  const float p = crank_phase_ * kTwoPi;
  const auto& w = profile_.harmonic_weights;

  // Multi-order harmonic stack (sub-octave rumble + firing fundamental + harmonics)
  float comb = w[0] * std::sin(0.5f * p) +
               w[1] * std::sin(p) +
               w[2] * (0.65f + 0.55f * load) * std::sin(2.0f * p + 0.3f);

  if (!simplified_lod) {
    comb += w[3] * (0.45f + 0.75f * load) * std::sin(3.0f * p + 0.6f) +
            w[4] * (0.30f + 0.85f * load) * std::sin(4.0f * p + 0.9f) +
            w[5] * (0.20f + 0.90f * load) * std::sin(6.0f * p);

    // Diesel / heavy armor injection clatter impulse at firing stroke
    if (profile_.mechanical_clatter > 0.05f) {
      const float pulse = std::pow(std::max(0.0f, std::sin(p)), 8.0f);
      comb += pulse * profile_.mechanical_clatter * (0.35f + 0.35f * load) *
              (0.6f + 0.4f * rng_.next_bipolar());
    }
  }

  // Load-dependent warm exhaust saturation
  const float drive = 1.15f + 1.45f * load + 0.4f * rpm_norm;
  float exhaust = std::tanh(comb * drive * 0.45f);

  // Off-throttle deceleration exhaust burble
  if (target_.throttle_01 < 0.08f && rpm_norm > 0.30f) {
    const float burble = (rng_.next_unipolar() > 0.992f) ? (rng_.next_bipolar() * 0.35f) : 0.0f;
    exhaust += burble;
  }

  // Optional sample-layer blending (crossfades idle & load WAV loops with procedural engine)
  if (!simplified_lod && (idle_sample_ || load_sample_)) {
    const float pitch_ratio =
        clampf((effective_rpm / std::max(200.0f, profile_.idle_rpm)) * doppler_pitch, 0.35f, 3.2f);
    float sample_mix = 0.0f;
    if (idle_sample_) {
      sample_cursor_idle_ += pitch_ratio;
      sample_mix += idle_sample_->sample_linear(sample_cursor_idle_, true) * (1.0f - 0.7f * load);
    }
    if (load_sample_) {
      sample_cursor_load_ += pitch_ratio * 0.75f;
      sample_mix += load_sample_->sample_linear(sample_cursor_load_, true) * (0.25f + 0.75f * load);
    }
    exhaust = exhaust * 0.65f + sample_mix * 0.45f;
  }

  // Filtered exhaust resonance + intake + cooling fan + turbo whine
  float sig = exhaust_lpf_.process(exhaust);

  if (!simplified_lod) {
    const float pink = pink_.next();
    const float intake = intake_bpf_.process(pink) * profile_.intake_brightness *
                         (0.25f + 0.85f * load + 0.4f * rpm_norm);
    const float fan = pink * profile_.cooling_fan_gain * (0.25f + 0.75f * target_.cooling_fan_01) *
                      (0.4f + 0.6f * rpm_norm);
    sig += intake + fan;

    if (profile_.turbo_whine_gain > 0.01f) {
      const float turbo_hz = (1100.0f + rpm_norm * 2400.0f + load * 900.0f) * doppler_pitch;
      turbo_phase_ += turbo_hz * inv_sr_;
      if (turbo_phase_ >= 1.0f) turbo_phase_ -= 1.0f;
      sig += std::sin(turbo_phase_ * kTwoPi) * profile_.turbo_whine_gain * load *
             (0.25f + 0.75f * rpm_norm) * 0.25f;
    }
  }

  // Damaged engine misfire & metallic rod-knock
  if (target_.engine_damage_01 > 0.08f) {
    const float dmg = clampf(target_.engine_damage_01, 0.0f, 1.0f);
    misfire_phase_ += (firing_hz * 0.23f) * inv_sr_;
    if (misfire_phase_ >= 1.0f) misfire_phase_ -= 1.0f;
    const float misfire_gate = (misfire_phase_ < dmg * 0.22f) ? (1.0f - 0.65f * dmg) : 1.0f;
    const float knock = (std::fabs(crank_phase_ - 0.5f) < 0.03f)
                            ? (dmg * 0.35f * rng_.next_bipolar())
                            : 0.0f;
    sig = sig * misfire_gate + knock;
  }

  // Momentary torque dip during gear shift
  if (shift_env_ > 0.001f) {
    sig *= (1.0f - 0.32f * shift_env_);
  }

  // Interior hull resonance boost when listener is inside the vehicle
  if (interior_blend_01 > 0.05f) {
    const float res = hull_res_eq_.process(sig);
    const float boost = db_to_linear(profile_.interior_engine_boost_db * interior_blend_01);
    sig = (sig * (1.0f - interior_blend_01) + res * interior_blend_01) * boost;
  }

  const float base_gain = db_to_linear(profile_.base_gain_db) * 0.42f;
  return (sig + starter_crank) * lifecycle_gain * base_gain;
}

float VehicleAudioVoice::synth_terrain_layer(float speed_norm, float wetness) noexcept {
  if (speed_norm < 0.01f) return 0.0f;
  const float w = rng_.next_bipolar();
  const float p = pink_.next();

  // Compute weighted acoustic texture across smoothly crossfading 10 terrain materials
  float out = 0.0f;
  // 0 Grass: soft rustling mid-high filtered noise
  out += terrain_weights_[0] * (p * 0.45f + w * 0.15f) * 0.55f;
  // 1 DryDirt: gritty mid-low rumble + dust hiss
  out += terrain_weights_[1] * (p * 0.65f + w * 0.25f) * 0.72f;
  // 2 Mud: squelchy low-mid modulated suction + wet splashes
  out += terrain_weights_[2] * (p * 0.85f * (0.6f + 0.4f * std::sin(wheel_phase_ * kTwoPi * 3.0f)) +
                                w * 0.30f * (0.4f + 0.6f * wetness));
  // 3 Gravel: crisp high-frequency stone crunch impulses
  const float crunch = (rng_.next_unipolar() > (0.94f - 0.06f * speed_norm)) ? w * 1.4f : 0.0f;
  out += terrain_weights_[3] * (w * 0.38f + crunch * 0.65f);
  // 4 Asphalt: smooth tire/pad hum + steady high-mid hiss
  out += terrain_weights_[4] * (std::sin(wheel_phase_ * kTwoPi * 2.0f) * 0.22f + p * 0.48f);
  // 5 Cobblestone: rhythmic stone-joint thumps
  const float cobble_pulse = std::pow(std::max(0.0f, std::sin(wheel_phase_ * kTwoPi * 5.0f)), 4.0f);
  out += terrain_weights_[5] * (cobble_pulse * 0.55f + p * 0.40f + crunch * 0.35f);
  // 6 Sand: fine dry sibilant grain hiss + soft drag
  out += terrain_weights_[6] * (w * 0.42f + p * 0.30f) * 0.68f;
  // 7 Snow: muted high-frequency squeak + muffled crunch
  out += terrain_weights_[7] * (crunch * 0.40f + p * 0.35f) * 0.60f;
  // 8 ShallowWater: continuous splash & wake spray
  out += terrain_weights_[8] * (w * 0.68f + p * 0.55f) * (0.75f + 0.45f * speed_norm);
  // 9 Rubble: sharp masonry clatter & irregular debris impacts
  const float rubble_hit = (rng_.next_unipolar() > (0.96f - 0.05f * speed_norm)) ? w * 1.8f : 0.0f;
  out += terrain_weights_[9] * (rubble_hit * 0.70f + p * 0.50f + w * 0.35f);

  // Additional rain/surface wetness spray modulation on any non-water surface
  const float wet_spray = wetness * w * 0.28f * speed_norm;
  return terrain_bpf_.process(out + wet_spray) * speed_norm * profile_.terrain_interaction_gain;
}

float VehicleAudioVoice::synth_locomotion_sample(bool simplified_lod,
                                                 float doppler_pitch) noexcept {
  // Independent left/right track velocities + overall linear speed
  const float abs_left = std::fabs(target_.left_track_mps);
  const float abs_right = std::fabs(target_.right_track_mps);
  const float track_motion = std::max(abs_left, abs_right);
  const float effective_speed = std::max(std::fabs(smooth_speed_), track_motion);

  // Stationary vehicle produces ZERO movement/track/wheel audio (Directive Section 8)
  if (effective_speed < 0.03f && susp_bump_env_ < 0.002f) {
    return 0.0f;
  }

  const float speed_norm = clampf(effective_speed / 15.0f, 0.0f, 1.4f);
  float sig = 0.0f;

  // 1. Tracked / Half-Track differential left & right track cleat clatter
  if (profile_.track_clatter_gain > 0.01f && track_motion > 0.03f) {
    const float pitch_m = std::max(0.06f, profile_.track_pitch_m);
    const float left_hz = clampf((abs_left / pitch_m) * doppler_pitch, 0.0f, 240.0f);
    const float right_hz = clampf((abs_right / pitch_m) * doppler_pitch, 0.0f, 240.0f);

    left_track_phase_ += left_hz * inv_sr_;
    if (left_track_phase_ >= 1.0f) left_track_phase_ -= std::floor(left_track_phase_);
    right_track_phase_ += right_hz * inv_sr_;
    if (right_track_phase_ >= 1.0f) right_track_phase_ -= std::floor(right_track_phase_);

    const float cleat_l =
        (abs_left > 0.03f) ? std::pow(std::max(0.0f, std::sin(left_track_phase_ * kTwoPi)), 10.0f) : 0.0f;
    const float cleat_r =
        (abs_right > 0.03f) ? std::pow(std::max(0.0f, std::sin(right_track_phase_ * kTwoPi)), 10.0f) : 0.0f;
    const float track_metal =
        (cleat_l + cleat_r) * (0.55f + 0.45f * rng_.next_bipolar()) +
        pink_.next() * 0.25f * clampf((abs_left + abs_right) / 20.0f, 0.0f, 1.0f);
    sig += track_bpf_.process(track_metal) * profile_.track_clatter_gain *
           clampf(track_motion / 8.0f, 0.15f, 1.15f);
  }

  // 2. Wheeled / Tire rolling rumble
  wheel_phase_ += clampf(effective_speed * 0.65f, 0.1f, 35.0f) * inv_sr_;
  if (wheel_phase_ >= 1.0f) wheel_phase_ -= std::floor(wheel_phase_);

  if (profile_.wheel_roll_gain > 0.01f && effective_speed > 0.03f) {
    const float tire_hum = std::sin(wheel_phase_ * kTwoPi * 3.0f) * 0.18f + pink_.next() * 0.45f;
    sig += tire_hum * profile_.wheel_roll_gain * speed_norm;
  }

  // 3. Transmission gear whine (scales with speed, gear & Doppler)
  if (!simplified_lod && profile_.trans_whine_gain > 0.01f && effective_speed > 0.1f) {
    const float gear_mult = 0.75f + 0.22f * static_cast<float>(std::abs(target_.gear));
    const float whine_hz =
        clampf(profile_.trans_whine_base_hz * (0.4f + speed_norm * gear_mult) * doppler_pitch,
               160.0f, 6400.0f);
    trans_phase_ += whine_hz * inv_sr_;
    if (trans_phase_ >= 1.0f) trans_phase_ -= 1.0f;
    sig += (std::sin(trans_phase_ * kTwoPi) * 0.65f + std::sin(trans_phase_ * kTwoPi * 2.0f) * 0.25f) *
           profile_.trans_whine_gain * speed_norm * 0.24f;
  }

  // 4. Brake squeal when braking while moving
  if (!simplified_lod && target_.brake_01 > 0.08f && effective_speed > 0.35f) {
    brake_phase_ += profile_.brake_squeal_hz * inv_sr_;
    if (brake_phase_ >= 1.0f) brake_phase_ -= 1.0f;
    const float squeal = std::sin(brake_phase_ * kTwoPi) *
                         (0.7f + 0.3f * std::sin(brake_phase_ * kTwoPi * 0.07f));
    sig += squeal * target_.brake_01 * clampf(effective_speed / 6.0f, 0.0f, 1.0f) * 0.14f;
  }

  // 5. Terrain material layer
  if (!simplified_lod) {
    sig += synth_terrain_layer(speed_norm, target_.wetness_01);
  }

  // 6. Suspension compression creak & chassis bump
  if (std::fabs(target_.suspension_vel) > 0.12f) {
    susp_bump_env_ = std::max(susp_bump_env_, clampf(std::fabs(target_.suspension_vel) * 0.45f, 0.0f, 1.0f));
  }
  if (susp_bump_env_ > 0.001f) {
    const float creak = std::sin(susp_bump_env_ * 55.0f) * 0.35f + pink_.next() * 0.45f;
    sig += creak * susp_bump_env_ * profile_.suspension_creak_gain * 0.45f;
    susp_bump_env_ *= std::exp(-inv_sr_ / 0.0115f);
  }

  return sig * 0.55f;
}

float VehicleAudioVoice::synth_mechanical_sample(float interior_blend_01) noexcept {
  float sig = 0.0f;

  // 1. Turret slew motor / hydraulic traverse (works even when chassis is 100% stationary!)
  const float t_spd = std::fabs(smooth_turret_spd_);
  if (t_spd > 0.015f) {
    const float norm = clampf(t_spd / 1.5f, 0.1f, 1.5f);
    const float hz = profile_.turret_motor_hz * (0.75f + 0.45f * norm);
    turret_phase_ += hz * inv_sr_;
    if (turret_phase_ >= 1.0f) turret_phase_ -= 1.0f;
    float motor = std::sin(turret_phase_ * kTwoPi) * 0.45f +
                  std::sin(turret_phase_ * kTwoPi * 3.0f) * 0.20f +
                  rng_.next_bipolar() * 0.12f;
    // Damaged turret gear grind
    if (target_.turret_damage_01 > 0.1f) {
      motor += rng_.next_bipolar() * target_.turret_damage_01 * 0.35f *
               std::fabs(std::sin(turret_phase_ * kTwoPi * 0.25f));
    }
    sig += motor * profile_.turret_gain * clampf(norm, 0.0f, 1.0f) * 0.45f;
  }

  // 2. Equipment elevation actuator
  const float e_spd = std::fabs(smooth_elev_spd_);
  if (e_spd > 0.015f) {
    const float norm = clampf(e_spd / 0.8f, 0.1f, 1.5f);
    const float hz = profile_.elevation_motor_hz * (0.80f + 0.35f * norm);
    elev_phase_ += hz * inv_sr_;
    if (elev_phase_ >= 1.0f) elev_phase_ -= 1.0f;
    float elev = std::sin(elev_phase_ * kTwoPi) * 0.40f +
                 std::sin(elev_phase_ * kTwoPi * 2.5f) * 0.22f;
    if (target_.elevation_damage_01 > 0.1f) {
      elev += rng_.next_bipolar() * target_.elevation_damage_01 * 0.25f;
    }
    sig += elev * profile_.elevation_gain * clampf(norm, 0.0f, 1.0f) * 0.40f;
  }

  // 3. Gear-change mechanical clunk transient
  if (shift_env_ > 0.001f) {
    const float clunk = std::sin(shift_env_ * 95.0f) * 0.55f + rng_.next_bipolar() * 0.35f;
    sig += clunk * shift_env_ * profile_.shift_clunk_gain * 0.55f;
    shift_env_ *= std::exp(-inv_sr_ / 0.0059f);
  }

  // 4. Mechanical traverse/elevation stop impact thud
  if (stop_thud_env_ > 0.001f) {
    const float thud = std::sin(stop_thud_env_ * 68.0f) * 0.70f + rng_.next_bipolar() * 0.30f;
    sig += thud * stop_thud_env_ * 0.58f;
    stop_thud_env_ *= std::exp(-inv_sr_ / 0.0046f);
  }

  // 5. Hatch / door metallic clank
  if (hatch_env_ > 0.001f) {
    const float clank = std::sin(hatch_env_ * hatch_pitch_ * 0.4f) * 0.50f +
                        std::sin(hatch_env_ * hatch_pitch_ * 1.13f) * 0.35f +
                        rng_.next_bipolar() * 0.20f;
    sig += clank * hatch_env_ * profile_.hatch_clank_gain * 0.55f;
    hatch_env_ *= std::exp(-inv_sr_ / 0.0074f);
  }

  // 6. Damaged chassis/equipment intermittent rattle
  if (target_.chassis_damage_01 > 0.15f &&
      (std::fabs(smooth_speed_) > 0.5f || damage_rattle_env_ > 0.01f)) {
    const float rattle_amp =
        std::max(damage_rattle_env_, target_.chassis_damage_01 * clampf(std::fabs(smooth_speed_) / 10.0f, 0.0f, 0.6f));
    const float rattle = (rng_.next_unipolar() > 0.96f) ? rng_.next_bipolar() : 0.0f;
    sig += rattle * rattle_amp * 0.38f;
    damage_rattle_env_ *= std::exp(-inv_sr_ / 0.0138f);
  }

  // Interior listeners hear mechanical gearboxes & hatches more directly
  return sig * (1.0f + 0.45f * interior_blend_01);
}

VehicleAudioChannels VehicleAudioVoice::render_sample(bool simplified_lod,
                                                      float interior_blend_01,
                                                      float doppler_pitch) noexcept {
  // Sample-rate-invariant parameter smoothing
  const float kSmoothFast = 1.0f - std::exp(-inv_sr_ / 0.0083f);
  const float kSmoothMed = 1.0f - std::exp(-inv_sr_ / 0.0042f);
  smooth_rpm_ += (clampf(target_.rpm, 200.0f, 7000.0f) - smooth_rpm_) * kSmoothFast;
  smooth_load_ += (clampf(target_.load_01, 0.0f, 1.0f) - smooth_load_) * kSmoothFast;
  smooth_speed_ += (sanitize_float(target_.speed_mps) - smooth_speed_) * kSmoothFast;
  smooth_turret_spd_ += (sanitize_float(target_.turret_ang_speed) - smooth_turret_spd_) * kSmoothMed;
  smooth_elev_spd_ += (sanitize_float(target_.elevation_ang_speed) - smooth_elev_spd_) * kSmoothMed;
  smooth_doppler_ += (clampf(doppler_pitch, 0.55f, 1.85f) - smooth_doppler_) * kSmoothMed;

  // Smooth terrain material crossfade (~180 ms time constant)
  const size_t target_surf =
      std::min(kTerrainSurfaceCount - 1, static_cast<size_t>(target_.terrain));
  const float t_alpha = 1.0f / (0.18f * sample_rate_);
  for (size_t i = 0; i < kTerrainSurfaceCount; ++i) {
    const float tgt = (i == target_surf) ? 1.0f : 0.0f;
    terrain_weights_[i] += (tgt - terrain_weights_[i]) * t_alpha;
  }

  // Refresh load-dependent filters every 64 samples (amortized DSP cost)
  if ((filter_update_counter_++ & 63u) == 0u) {
    const float load_cutoff =
        profile_.exhaust_cutoff_hz *
        (0.65f + 1.35f * smooth_load_ +
         0.45f * clampf(smooth_rpm_ / std::max(100.0f, profile_.max_rpm), 0.0f, 1.0f));
    exhaust_lpf_.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                           clampf(load_cutoff, 140.0f, 5200.0f), 0.85f);
    const float terrain_fc =
        (target_.terrain == TerrainSurface::Gravel || target_.terrain == TerrainSurface::ShallowWater)
            ? 1450.0f
            : ((target_.terrain == TerrainSurface::Mud || target_.terrain == TerrainSurface::Snow)
                   ? 480.0f
                   : 820.0f);
    terrain_bpf_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, terrain_fc, 0.75f);
  }

  VehicleAudioChannels out{};
  out.engine = synth_engine_sample(simplified_lod, interior_blend_01, smooth_doppler_);
  out.locomotion = synth_locomotion_sample(simplified_lod, smooth_doppler_);
  out.mechanical = synth_mechanical_sample(interior_blend_01);
  return out;
}

}  // namespace iae::vehicles
