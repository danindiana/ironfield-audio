#include "effects/effects_audio.hpp"

#include <algorithm>
#include <cmath>

namespace iae::effects {

void EffectsAudioEngine::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  inv_sr_ = 1.0f / sample_rate_;
  for (auto& v : transients_) v.spatial_proc.init(sample_rate_);
  for (auto& f : fires_) f.spatial_proc.init(sample_rate_);
  reset();
}

void EffectsAudioEngine::reset() noexcept {
  for (auto& v : transients_) {
    v.active = false;
    v.spatial_proc.reset();
  }
  for (auto& f : fires_) {
    f.active = false;
    f.extinguishing = false;
    f.fade_01 = 0.0f;
    f.spatial_proc.reset();
  }
}

TransientVoice* EffectsAudioEngine::allocate_transient(TransientKind kind) noexcept {
  for (auto& v : transients_) {
    if (!v.active) return &v;
  }
  // Steal oldest lower-priority voice (never steal a fresh Explosion for a minor impact)
  TransientVoice* victim = nullptr;
  float best_score = -1.0f;
  for (auto& v : transients_) {
    const float prio = (v.kind == TransientKind::Explosion) ? 2.0f : 1.0f;
    const float score = v.age_sec / prio;
    if (score > best_score && !(v.kind == TransientKind::Explosion && kind != TransientKind::Explosion && v.age_sec < 0.25f)) {
      best_score = score;
      victim = &v;
    }
  }
  return victim;
}

void EffectsAudioEngine::trigger_discharge(uint32_t entity_id, const Vec3& pos,
                                           const Vec3& forward, int caliber_class,
                                           float intensity_01) noexcept {
  auto* v = allocate_transient(TransientKind::Discharge);
  if (!v) return;
  v->active = true;
  v->kind = TransientKind::Discharge;
  v->bus = BusId::GameplayEffects;
  v->entity_id = entity_id;
  v->position = pos;
  v->forward = forward;
  v->velocity = {0.0f, 0.0f, 0.0f};
  v->age_sec = 0.0f;
  v->subtype = std::clamp(caliber_class, 0, 3);  // 0=MG, 1=light, 2=medium, 3=heavy
  v->duration_sec = 0.45f + 0.35f * static_cast<float>(v->subtype);
  v->intensity_01 = clampf(intensity_01, 0.1f, 1.5f);
  v->spatialized = true;
  v->p0 = v->p1 = v->p2 = v->p3 = 0.0f;
  v->rng.seed(0xD15C0001u ^ (++seed_counter_ * 2654435761u));
  v->pink.seed(0xD15C0002u ^ (seed_counter_ * 2246822519u));
  v->body_filter.reset();
  v->debris_filter.reset();
  const float body_fc = 420.0f - 75.0f * static_cast<float>(v->subtype);
  v->body_filter.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, body_fc, 0.9f);
  v->debris_filter.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 1800.0f, 1.2f);
  v->spatial_proc.reset();
  v->sample_clip = discharge_clips_[static_cast<size_t>(v->subtype)];
  v->sample_cursor = 0.0;
}

void EffectsAudioEngine::trigger_impact(uint32_t entity_id, const Vec3& pos,
                                        ImpactSurface surface, float intensity_01) noexcept {
  auto* v = allocate_transient(TransientKind::Impact);
  if (!v) return;
  v->active = true;
  v->kind = TransientKind::Impact;
  v->bus = BusId::GameplayEffects;
  v->entity_id = entity_id;
  v->position = pos;
  v->forward = {1.0f, 0.0f, 0.0f};
  v->velocity = {0.0f, 0.0f, 0.0f};
  v->age_sec = 0.0f;
  v->subtype = static_cast<int>(surface);
  v->duration_sec = (surface == ImpactSurface::StructuralCollapse)
                        ? 2.4f
                        : ((surface == ImpactSurface::Ricochet ||
                            surface == ImpactSurface::ArmorPenetration)
                               ? 1.05f
                               : 0.75f);
  v->intensity_01 = clampf(intensity_01, 0.1f, 1.5f);
  v->spatialized = true;
  v->p0 = v->p1 = v->p2 = v->p3 = 0.0f;
  v->rng.seed(0x1A9C0001u ^ (++seed_counter_ * 2654435761u));
  v->pink.seed(0x1A9C0002u ^ (seed_counter_ * 2246822519u));
  v->body_filter.reset();
  v->debris_filter.reset();
  v->body_filter.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_,
                           (surface == ImpactSurface::Glass) ? 6500.0f : 650.0f, 0.85f);
  v->debris_filter.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_,
                             (surface == ImpactSurface::Metallic ||
                              surface == ImpactSurface::Ricochet)
                                 ? 2600.0f
                                 : 1200.0f,
                             1.5f);
  v->spatial_proc.reset();
  v->sample_clip = nullptr;
  v->sample_cursor = 0.0;
}

void EffectsAudioEngine::trigger_explosion(uint32_t entity_id, const Vec3& pos,
                                           ExplosionYield yield, float intensity_01) noexcept {
  auto* v = allocate_transient(TransientKind::Explosion);
  if (!v) return;
  v->active = true;
  v->kind = TransientKind::Explosion;
  v->bus = BusId::Explosions;
  v->entity_id = entity_id;
  v->position = pos;
  v->forward = {1.0f, 0.0f, 0.0f};
  v->velocity = {0.0f, 0.0f, 0.0f};
  v->age_sec = 0.0f;
  v->subtype = static_cast<int>(yield);
  v->duration_sec = 1.6f + 0.75f * static_cast<float>(v->subtype);
  v->intensity_01 = clampf(intensity_01, 0.15f, 1.5f);
  v->spatialized = true;
  v->p0 = v->p1 = v->p2 = v->p3 = 0.0f;
  v->rng.seed(0xE9900001u ^ (++seed_counter_ * 2654435761u));
  v->pink.seed(0xE9900002u ^ (seed_counter_ * 2246822519u));
  v->body_filter.reset();
  v->debris_filter.reset();
  v->body_filter.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, 180.0f, 0.9f);
  v->debris_filter.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 1400.0f, 0.9f);
  v->spatial_proc.reset();
  v->sample_clip = explosion_clips_[static_cast<size_t>(std::clamp(v->subtype, 0, 3))];
  v->sample_cursor = 0.0;
}

void EffectsAudioEngine::trigger_flyby(uint32_t entity_id, const Vec3& pos,
                                       const Vec3& velocity, float intensity_01) noexcept {
  auto* v = allocate_transient(TransientKind::ProjectileFlyby);
  if (!v) return;
  v->active = true;
  v->kind = TransientKind::ProjectileFlyby;
  v->bus = BusId::GameplayEffects;
  v->entity_id = entity_id;
  v->position = pos;
  v->velocity = velocity;
  v->forward = normalize_safe(velocity);
  v->age_sec = 0.0f;
  v->duration_sec = 0.32f;
  v->intensity_01 = clampf(intensity_01, 0.1f, 1.2f);
  v->spatialized = true;
  v->p0 = 0.0f;
  v->rng.seed(0xF1AB0001u ^ (++seed_counter_ * 2654435761u));
  v->body_filter.reset();
  v->body_filter.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 1600.0f, 1.8f);
  v->spatial_proc.reset();
}

void EffectsAudioEngine::trigger_interface_cue(int cue_type, float intensity_01) noexcept {
  auto* v = allocate_transient(TransientKind::InterfaceCue);
  if (!v) return;
  v->active = true;
  v->kind = TransientKind::InterfaceCue;
  v->bus = BusId::Interface;
  v->age_sec = 0.0f;
  v->duration_sec = 0.14f;
  v->subtype = cue_type;
  v->intensity_01 = clampf(intensity_01, 0.05f, 1.0f);
  v->spatialized = false;
  v->p0 = 0.0f;
}

void EffectsAudioEngine::start_or_update_fire(uint32_t entity_id, const Vec3& pos, FireKind kind,
                                              float intensity_01) noexcept {
  for (auto& f : fires_) {
    if (f.active && f.entity_id == entity_id) {
      f.position = pos;
      f.kind = kind;
      f.intensity_01 = clampf(intensity_01, 0.05f, 1.5f);
      f.extinguishing = false;
      return;
    }
  }
  for (auto& f : fires_) {
    if (!f.active) {
      f.active = true;
      f.extinguishing = false;
      f.entity_id = entity_id;
      f.kind = kind;
      f.position = pos;
      f.intensity_01 = clampf(intensity_01, 0.05f, 1.5f);
      f.fade_01 = 0.0f;
      f.crackle_env = 0.0f;
      f.metal_groan_env = 0.0f;
      f.flicker_phase = 0.0f;
      f.rng.seed(0xF1AE0001u ^ (entity_id * 2654435761u));
      f.pink.seed(0xF1AE0002u ^ (entity_id * 2246822519u));
      const float roar_fc = (kind == FireKind::SmallLocalized) ? 380.0f : 230.0f;
      f.roar_lpf.configure(dsp::BiquadFilter::Type::LowPass, sample_rate_, roar_fc, 0.85f);
      f.crackle_hpf.configure(dsp::BiquadFilter::Type::HighPass, sample_rate_, 2200.0f, 0.85f);
      f.spatial_proc.reset();
      return;
    }
  }
}

void EffectsAudioEngine::extinguish_fire(uint32_t entity_id) noexcept {
  for (auto& f : fires_) {
    if (f.active && f.entity_id == entity_id) {
      f.extinguishing = true;
    }
  }
}

void EffectsAudioEngine::remove_entity(uint32_t entity_id) noexcept {
  extinguish_fire(entity_id);
}

float EffectsAudioEngine::synth_transient_mono(TransientVoice& v,
                                               float interior_blend_01) noexcept {
  const float t = v.age_sec;
  const float w = v.rng.next_bipolar();
  const float p = v.pink.next();
  float out = 0.0f;

  switch (v.kind) {
    case TransientKind::Discharge: {
      // Layer 1: Initial sharp muzzle transient (< 25 ms)
      const float crack = std::exp(-t * 110.0f) * w * 0.95f;
      // Layer 2: Low-frequency blast punch (pitch drops rapidly with barrel pressure release)
      const float base_f = 135.0f - 22.0f * static_cast<float>(v.subtype);
      const float punch_hz = base_f * std::exp(-t * 6.0f) + 32.0f;
      v.p0 += punch_hz * inv_sr_;
      const float body = std::sin(v.p0 * kTwoPi) * std::exp(-t * 9.5f) * 0.72f +
                         v.body_filter.process(p) * std::exp(-t * 4.5f) * 0.65f;
      // Layer 3: Mechanical breech/recoil clank (delayed ~65 ms, stronger inside vehicle)
      float recoil = 0.0f;
      if (t > 0.055f && t < 0.24f) {
        const float rt = t - 0.055f;
        recoil = (std::sin(rt * kTwoPi * 410.0f) * 0.45f + w * 0.25f) * std::exp(-rt * 22.0f) *
                 (0.25f + 0.55f * interior_blend_01);
      }
      out = (crack + body + recoil) * v.intensity_01;
      if (v.sample_clip && v.sample_cursor < static_cast<double>(v.sample_clip->frame_count)) {
        const float samp = v.sample_clip->sample_linear(v.sample_cursor, false);
        v.sample_cursor += 1.0;
        out = out * 0.68f + samp * v.intensity_01 * 0.50f;
      }
      break;
    }

    case TransientKind::Impact: {
      const auto surf = static_cast<ImpactSurface>(v.subtype);
      switch (surf) {
        case ImpactSurface::Metallic: {
          // Modal ring bank (incommensurate metallic plate modes)
          v.p0 += 580.0f * inv_sr_;
          v.p1 += 1390.0f * inv_sr_;
          v.p2 += 2480.0f * inv_sr_;
          const float modes = std::sin(v.p0 * kTwoPi) * std::exp(-t * 8.0f) * 0.45f +
                              std::sin(v.p1 * kTwoPi) * std::exp(-t * 12.0f) * 0.35f +
                              std::sin(v.p2 * kTwoPi) * std::exp(-t * 18.0f) * 0.25f;
          const float strike = std::exp(-t * 90.0f) * w * 0.85f;
          out = (modes + strike) * v.intensity_01;
          break;
        }
        case ImpactSurface::Glass: {
          // High-frequency sparkling brittle shatter
          v.p0 += 3850.0f * inv_sr_;
          v.p1 += 5420.0f * inv_sr_;
          const float shards = (v.rng.next_unipolar() > 0.88f) ? (w * std::exp(-t * 5.0f)) : 0.0f;
          out = (std::sin(v.p0 * kTwoPi) * std::exp(-t * 28.0f) * 0.35f +
                 std::sin(v.p1 * kTwoPi) * std::exp(-t * 36.0f) * 0.30f +
                 shards * 0.75f + std::exp(-t * 60.0f) * w * 0.5f) * v.intensity_01;
          break;
        }
        case ImpactSurface::Wood: {
          v.p0 += 290.0f * inv_sr_;
          v.p1 += 620.0f * inv_sr_;
          const float snap = std::exp(-t * 65.0f) * w * 0.8f;
          const float splinters = (t > 0.03f && v.rng.next_unipolar() > 0.94f)
                                      ? (w * std::exp(-t * 9.0f) * 0.65f)
                                      : 0.0f;
          out = (snap + std::sin(v.p0 * kTwoPi) * std::exp(-t * 16.0f) * 0.45f +
                 std::sin(v.p1 * kTwoPi) * std::exp(-t * 22.0f) * 0.30f + splinters) * v.intensity_01;
          break;
        }
        case ImpactSurface::Water: {
          const float plop = std::sin(t * kTwoPi * (160.0f + t * 240.0f)) * std::exp(-t * 24.0f) * 0.45f;
          const float spray = v.debris_filter.process(w) * std::exp(-t * 4.5f) * 0.85f;
          out = (plop + spray) * v.intensity_01;
          break;
        }
        case ImpactSurface::Ricochet: {
          // Sharp glancing steel strike + high-Q whistling ricochet pitch sweep
          const float strike = std::exp(-t * 120.0f) * w * 0.95f;
          const float sweep_hz = 2950.0f * std::exp(-t * 3.6f) + 680.0f;
          const float ring_hz = 1780.0f;
          v.p0 += sweep_hz * inv_sr_;
          v.p1 += ring_hz * inv_sr_;
          const float whistle = std::sin(v.p0 * kTwoPi) * std::exp(-t * 3.4f) * 0.62f;
          const float ping = std::sin(v.p1 * kTwoPi) * std::exp(-t * 9.5f) * 0.45f;
          const float shimmer = v.debris_filter.process(w) * std::exp(-t * 14.0f) * 0.35f;
          out = (strike + whistle + ping + shimmer) * v.intensity_01;
          break;
        }
        case ImpactSurface::ArmorPenetration: {
          // Heavy kinetic steel punch + tearing shear + internal spall crunch
          const float punch_hz = 165.0f * std::exp(-t * 9.0f) + 46.0f;
          v.p0 += punch_hz * inv_sr_;
          v.p1 += 920.0f * inv_sr_;
          v.p2 += 2150.0f * inv_sr_;
          const float thump = std::sin(v.p0 * kTwoPi) * std::exp(-t * 7.5f) * 0.85f;
          const float shear = (std::sin(v.p1 * kTwoPi) * 0.42f +
                               std::sin(v.p2 * kTwoPi) * 0.28f) *
                              std::exp(-t * 11.0f);
          const float spall = (t > 0.025f && v.rng.next_unipolar() > 0.86f)
                                  ? (w * std::exp(-t * 7.0f) * 0.72f)
                                  : 0.0f;
          const float crunch = std::exp(-t * 70.0f) * w * 0.90f +
                               v.body_filter.process(p) * std::exp(-t * 6.5f) * 0.65f;
          out = std::tanh((thump + shear + spall + crunch) * v.intensity_01 * 0.80f);
          break;
        }
        case ImpactSurface::StructuralCollapse: {
          const float rumble = v.body_filter.process(p) * std::exp(-t * 1.1f) * 1.1f;
          const float masonry = (v.rng.next_unipolar() > 0.93f)
                                    ? (v.debris_filter.process(w) * std::exp(-t * 1.4f) * 1.5f)
                                    : 0.0f;
          out = (rumble + masonry) * v.intensity_01;
          break;
        }
        default: {  // Ground / Debris
          v.p0 += (95.0f * std::exp(-t * 8.0f) + 35.0f) * inv_sr_;
          const float thud = std::sin(v.p0 * kTwoPi) * std::exp(-t * 12.0f) * 0.65f;
          const float dirt = v.body_filter.process(p) * std::exp(-t * 5.5f) * 0.70f;
          const float grit = (t > 0.04f && v.rng.next_unipolar() > 0.92f)
                                 ? (w * std::exp(-t * 6.0f) * 0.45f)
                                 : 0.0f;
          out = (thud + dirt + grit) * v.intensity_01;
          break;
        }
      }
      break;
    }

    case TransientKind::Explosion: {
      // Multi-layer cinematic explosion (Directive Section 15):
      // 1) Initial shock transient (< 35 ms)
      const float shock = std::exp(-t * 85.0f) * w * 0.95f;
      // 2) Sub / Low-frequency body
      const float sub_hz = (78.0f - 10.0f * static_cast<float>(v.subtype)) * std::exp(-t * 2.4f) + 24.0f;
      v.p0 += sub_hz * inv_sr_;
      const float lf_body = std::sin(v.p0 * kTwoPi) * std::exp(-t * 2.2f) * 0.85f +
                            v.body_filter.process(p) * std::exp(-t * 1.4f) * 1.15f;
      // 3) Mid-frequency impact blast roar
      const float mid_blast = v.debris_filter.process(w * 0.6f + p * 0.4f) * std::exp(-t * 3.8f) * 0.75f;
      // 4) Delayed falling debris & residual crackle (0.2s .. end)
      float debris = 0.0f;
      if (t > 0.18f) {
        const float dt = t - 0.18f;
        if (v.rng.next_unipolar() > 0.95f) {
          debris = w * std::exp(-dt * 1.8f) * 0.55f;
        }
      }
      // Interior listening dampens sharp shock slightly while emphasizing hull bass thump
      const float shock_scale = 1.0f - 0.35f * interior_blend_01;
      const float yield_scale = 0.75f + 0.18f * static_cast<float>(v.subtype);
      out = std::tanh((shock * shock_scale + lf_body + mid_blast + debris) * yield_scale *
                      v.intensity_01 * 0.65f);
      if (v.sample_clip && v.sample_cursor < static_cast<double>(v.sample_clip->frame_count)) {
        const float samp = v.sample_clip->sample_linear(v.sample_cursor, false);
        v.sample_cursor += 1.0;
        out = std::tanh(out * 0.70f + samp * yield_scale * v.intensity_01 * 0.45f);
      }
      break;
    }

    case TransientKind::ProjectileFlyby: {
      // Fast Doppler sweep + supersonic snap at midpoint
      const float u = clampf(t / std::max(0.05f, v.duration_sec), 0.0f, 1.0f);
      const float env = std::sin(u * kPi);
      const float snap = std::exp(-std::fabs(u - 0.35f) * 45.0f) * w * 0.85f;
      const float hz = 2400.0f * (1.0f - 0.72f * u);
      v.p0 += hz * inv_sr_;
      const float whiz = (std::sin(v.p0 * kTwoPi) * 0.35f + v.body_filter.process(w) * 0.65f) * env;
      out = (snap + whiz) * v.intensity_01 * 0.7f;
      break;
    }

    case TransientKind::InterfaceCue: {
      const int idx = std::abs(v.subtype) % 5;
      const float base_hz = 520.0f + 160.0f * static_cast<float>(idx);
      v.p0 += base_hz * inv_sr_;
      const float env = std::exp(-t * 32.0f);
      out = (std::sin(v.p0 * kTwoPi) * 0.7f + std::sin(v.p0 * kTwoPi * 2.0f) * 0.2f) *
            env * v.intensity_01 * 0.32f;
      break;
    }
  }

  return out;
}

float EffectsAudioEngine::synth_fire_mono(PersistentFireEmitter& f) noexcept {
  // Smooth start/extinguish envelope (cleanly releases when state ends!)
  const float fade_step = inv_sr_ * (f.extinguishing ? 1.8f : 2.5f);
  if (f.extinguishing) {
    f.fade_01 = std::max(0.0f, f.fade_01 - fade_step);
    if (f.fade_01 <= 0.0005f) {
      f.active = false;
      return 0.0f;
    }
  } else {
    f.fade_01 = std::min(1.0f, f.fade_01 + fade_step);
  }

  const float w = f.rng.next_bipolar();
  const float p = f.pink.next();

  // Flickering flame LFO
  const float flick_hz = (f.kind == FireKind::SmallLocalized) ? 7.5f : 4.2f;
  f.flicker_phase += flick_hz * inv_sr_;
  if (f.flicker_phase >= 1.0f) f.flicker_phase -= 1.0f;
  const float flicker = 0.72f + 0.28f * std::sin(f.flicker_phase * kTwoPi);

  // Roaring low-frequency combustion bed
  const float roar = f.roar_lpf.process(p * 1.5f) * flicker *
                     ((f.kind == FireKind::SmallLocalized) ? 0.35f : 0.75f);

  // Sharp crackling sparks
  if (f.rng.next_unipolar() > 0.994f) {
    f.crackle_env = std::max(f.crackle_env, 0.35f + 0.65f * f.rng.next_unipolar());
  }
  const float crackle = f.crackle_hpf.process(w) * f.crackle_env * 0.55f;
  f.crackle_env *= 0.985f;

  // Intermittent heated-metal groan / debris pop for burning vehicles & structures
  float groan = 0.0f;
  if (f.kind == FireKind::BurningVehicle || f.kind == FireKind::BurningStructure) {
    if (f.rng.next_unipolar() > 0.99994f) f.metal_groan_env = 0.6f;
    if (f.metal_groan_env > 0.001f) {
      groan = std::sin(f.metal_groan_env * 140.0f) * f.metal_groan_env * 0.25f;
      f.metal_groan_env *= 0.9988f;
    }
  }

  return (roar + crackle + groan) * f.intensity_01 * f.fade_01 * 0.55f;
}

void EffectsAudioEngine::render_sample(float interior_blend_01, float& fx_l, float& fx_r,
                                       float& exp_l, float& exp_r,
                                       float& ui_l, float& ui_r) noexcept {
  fx_l = fx_r = exp_l = exp_r = ui_l = ui_r = 0.0f;

  for (auto& v : transients_) {
    if (!v.active) continue;
    const float mono = synth_transient_mono(v, interior_blend_01);
    v.age_sec += inv_sr_;
    if (v.age_sec >= v.duration_sec) {
      v.active = false;
      continue;
    }
    if (!v.spatialized) {
      ui_l += mono;
      ui_r += mono;
    } else {
      float sl = 0.0f, sr = 0.0f;
      v.spatial_proc.process_sample(mono, sl, sr);
      if (v.bus == BusId::Explosions) {
        exp_l += sl;
        exp_r += sr;
      } else {
        fx_l += sl;
        fx_r += sr;
      }
    }
  }

  for (auto& f : fires_) {
    if (!f.active) continue;
    const float mono = synth_fire_mono(f);
    if (!f.active) continue;
    float sl = 0.0f, sr = 0.0f;
    f.spatial_proc.process_sample(mono, sl, sr);
    fx_l += sl;
    fx_r += sr;
  }
}

uint32_t EffectsAudioEngine::active_transient_count() const noexcept {
  uint32_t c = 0;
  for (const auto& v : transients_) {
    if (v.active) ++c;
  }
  return c;
}

uint32_t EffectsAudioEngine::active_fire_count() const noexcept {
  uint32_t c = 0;
  for (const auto& f : fires_) {
    if (f.active) ++c;
  }
  return c;
}

}  // namespace iae::effects
