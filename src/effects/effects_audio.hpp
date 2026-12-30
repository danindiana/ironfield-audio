#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"
#include "spatial/spatializer.hpp"
#include "streaming/audio_streaming.hpp"

#include <array>
#include <cstdint>

namespace iae::effects {

enum class TransientKind : uint8_t {
  Discharge = 0,
  Impact = 1,
  Explosion = 2,
  ProjectileFlyby = 3,
  InterfaceCue = 4
};

struct TransientVoice {
  bool active = false;
  TransientKind kind = TransientKind::Impact;
  BusId bus = BusId::GameplayEffects;
  uint32_t entity_id = 0;
  Vec3 position{0.0f, 0.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  float age_sec = 0.0f;
  float duration_sec = 1.0f;
  float intensity_01 = 1.0f;
  float occlusion_01 = 0.0f;
  int subtype = 0;  // ImpactSurface / ExplosionYield / caliber_class / UI cue
  bool spatialized = true;

  // Oscillator / modal phases
  float p0 = 0.0f, p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;
  dsp::FastRng rng{0xEF11001u};
  dsp::PinkNoise pink{0xEF22002u};
  dsp::BiquadFilter body_filter;
  dsp::BiquadFilter debris_filter;
  spatial::SpatialVoiceProcessor spatial_proc;
  const streaming::AudioClip* sample_clip = nullptr;
  double sample_cursor = 0.0;
};

struct PersistentFireEmitter {
  bool active = false;
  bool extinguishing = false;
  uint32_t entity_id = 0;
  FireKind kind = FireKind::BurningVehicle;
  Vec3 position{0.0f, 0.0f, 0.0f};
  float intensity_01 = 1.0f;
  float fade_01 = 0.0f;
  float occlusion_01 = 0.0f;
  float crackle_env = 0.0f;
  float metal_groan_env = 0.0f;
  float flicker_phase = 0.0f;

  dsp::FastRng rng{0xF1AE001u};
  dsp::PinkNoise pink{0xF1AE002u};
  dsp::BiquadFilter roar_lpf;
  dsp::BiquadFilter crackle_hpf;
  spatial::SpatialVoiceProcessor spatial_proc;
};

class EffectsAudioEngine {
 public:
  static constexpr size_t kMaxTransients = 48;
  static constexpr size_t kMaxFires = 32;

  void init(float sample_rate) noexcept;
  void reset() noexcept;

  // Bind preloaded runtime WAV banks (non-owning pointers owned by AudioResourceCache)
  void set_sample_banks(const std::array<const streaming::AudioClip*, 4>& discharge_clips,
                        const std::array<const streaming::AudioClip*, 4>& explosion_clips) noexcept {
    discharge_clips_ = discharge_clips;
    explosion_clips_ = explosion_clips;
  }

  void trigger_discharge(uint32_t entity_id, const Vec3& pos, const Vec3& forward,
                         int caliber_class, float intensity_01) noexcept;
  void trigger_impact(uint32_t entity_id, const Vec3& pos, ImpactSurface surface,
                      float intensity_01) noexcept;
  void trigger_explosion(uint32_t entity_id, const Vec3& pos, ExplosionYield yield,
                         float intensity_01) noexcept;
  void trigger_flyby(uint32_t entity_id, const Vec3& pos, const Vec3& velocity,
                     float intensity_01) noexcept;
  void trigger_interface_cue(int cue_type, float intensity_01 = 0.7f) noexcept;

  void start_or_update_fire(uint32_t entity_id, const Vec3& pos, FireKind kind,
                            float intensity_01) noexcept;
  void extinguish_fire(uint32_t entity_id) noexcept;
  void remove_entity(uint32_t entity_id) noexcept;

  // Update spatial params & occlusion for active transient and fire emitters
  template <typename OcclusionFn>
  void prepare_block(const ListenerState& listener, OutputLayout layout,
                     float overview_event_boost, OcclusionFn&& occlusion_fn) noexcept {
    for (auto& v : transients_) {
      if (!v.active) continue;
      if (v.spatialized) {
        spatial::SpatialParams sp{};
        sp.position = v.position;
        sp.forward = v.forward;
        sp.velocity = v.velocity;
        const float ov_ref_scale =
            (listener.perspective == CameraPerspective::TacticalOverhead) ? 2.4f : 1.0f;
        sp.ref_distance_m = ((v.kind == TransientKind::Explosion) ? 28.0f
                             : (v.kind == TransientKind::Discharge ? 18.0f : 8.0f)) *
                            ov_ref_scale;
        sp.max_distance_m = (v.kind == TransientKind::Explosion) ? 1400.0f
                            : (v.kind == TransientKind::Discharge ? 900.0f : 420.0f);
        sp.rolloff = (v.kind == TransientKind::Explosion) ? 0.75f : 1.0f;
        sp.occlusion_01 = occlusion_fn(v.position);
        v.occlusion_01 = sp.occlusion_01;
        auto eval = spatial::evaluate_spatial(sp, listener, sample_rate_);
        eval.total_gain *= overview_event_boost;
        v.spatial_proc.configure(eval, sp.occlusion_01, layout);
      }
    }
    for (auto& f : fires_) {
      if (!f.active) continue;
      spatial::SpatialParams sp{};
      sp.position = f.position;
      sp.ref_distance_m = (f.kind == FireKind::SmallLocalized) ? 4.5f : 10.0f;
      sp.max_distance_m = (f.kind == FireKind::BurningStructure) ? 240.0f : 150.0f;
      sp.occlusion_01 = occlusion_fn(f.position);
      f.occlusion_01 = sp.occlusion_01;
      auto eval = spatial::evaluate_spatial(sp, listener, sample_rate_);
      f.spatial_proc.configure(eval, sp.occlusion_01, layout);
    }
  }

  // Render one sample across GameplayEffects, Explosions, and Interface buses
  void render_sample(float interior_blend_01, float& fx_l, float& fx_r,
                     float& exp_l, float& exp_r,
                     float& ui_l, float& ui_r) noexcept;

  uint32_t active_transient_count() const noexcept;
  uint32_t active_fire_count() const noexcept;
  const std::array<PersistentFireEmitter, kMaxFires>& fires() const noexcept { return fires_; }

 private:
  TransientVoice* allocate_transient(TransientKind kind) noexcept;
  float synth_transient_mono(TransientVoice& v, float interior_blend_01) noexcept;
  float synth_fire_mono(PersistentFireEmitter& f) noexcept;

  float sample_rate_ = 48000.0f;
  float inv_sr_ = 1.0f / 48000.0f;
  uint32_t seed_counter_ = 1;
  std::array<TransientVoice, kMaxTransients> transients_{};
  std::array<PersistentFireEmitter, kMaxFires> fires_{};
  std::array<const streaming::AudioClip*, 4> discharge_clips_{};
  std::array<const streaming::AudioClip*, 4> explosion_clips_{};
};

}  // namespace iae::effects
