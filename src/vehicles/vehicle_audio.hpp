#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"
#include "streaming/audio_streaming.hpp"
#include "vehicles/vehicle_profile.hpp"

#include <array>
#include <cstdint>
#include <memory>

namespace iae::vehicles {

enum class EngineLifecycle : uint8_t {
  Off = 0,
  Starting = 1,
  Running = 2,
  Stopping = 3
};

struct VehicleSimSnapshot {
  Vec3 position{0.0f, 0.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  float rpm = 700.0f;
  float load_01 = 0.1f;
  float throttle_01 = 0.0f;
  float speed_mps = 0.0f;
  float left_track_mps = 0.0f;
  float right_track_mps = 0.0f;
  float brake_01 = 0.0f;
  float suspension_vel = 0.0f;
  float engine_damage_01 = 0.0f;
  float chassis_damage_01 = 0.0f;
  float cooling_fan_01 = 0.3f;
  float wetness_01 = 0.0f;
  int gear = 1;
  TerrainSurface terrain = TerrainSurface::Grass;

  // Independent articulation state (active even while vehicle is stationary!)
  float turret_ang_speed = 0.0f;
  float turret_damage_01 = 0.0f;
  float elevation_ang_speed = 0.0f;
  float elevation_damage_01 = 0.0f;
};

struct VehicleAudioChannels {
  float engine = 0.0f;
  float locomotion = 0.0f;
  float mechanical = 0.0f;
};

// RT-safe multi-layer procedural vehicle synthesizer (zero allocations during render)
class VehicleAudioVoice {
 public:
  void init(uint32_t entity_id, const VehicleProfilePod& profile, float sample_rate,
            const streaming::AudioClip* idle_sample = nullptr,
            const streaming::AudioClip* load_sample = nullptr) noexcept;
  void init(uint32_t entity_id, const VehicleSoundProfile& profile, float sample_rate,
            const streaming::AudioClip* idle_sample = nullptr,
            const streaming::AudioClip* load_sample = nullptr) noexcept {
    init(entity_id, to_profile_pod(profile), sample_rate, idle_sample, load_sample);
  }

  void reset() noexcept;

  void trigger_engine_start() noexcept;
  void trigger_engine_stop() noexcept;
  void trigger_gear_shift(int prev_gear, int new_gear) noexcept;
  void trigger_mechanical_stop(ArticulationKind kind) noexcept;
  void trigger_hatch_or_door(ArticulationKind kind, bool opening) noexcept;
  void trigger_damage_jolt(float damage_01) noexcept;

  void set_snapshot(const VehicleSimSnapshot& snap) noexcept { target_ = snap; }
  const VehicleSimSnapshot& snapshot() const noexcept { return target_; }
  const VehicleProfilePod& profile() const noexcept { return profile_; }
  EngineLifecycle lifecycle() const noexcept { return lifecycle_; }
  uint32_t entity_id() const noexcept { return entity_id_; }
  bool active() const noexcept { return active_; }
  void set_active(bool a) noexcept { active_ = a; }

  // World-space emitter attachment point helpers
  Vec3 world_point(const Vec3& local_offset) const noexcept;
  Vec3 exhaust_world_pos() const noexcept { return world_point(profile_.exhaust_local_pos); }
  Vec3 turret_world_pos() const noexcept { return world_point(profile_.turret_local_pos); }

  // Synthesize one mono sample split across Engine, Locomotion, and Mechanical buses
  // doppler_pitch modulates rendered engine/transmission/track/sample frequencies smoothly
  VehicleAudioChannels render_sample(bool simplified_lod, float interior_blend_01,
                                     float doppler_pitch = 1.0f) noexcept;

 private:
  float synth_engine_sample(bool simplified_lod, float interior_blend_01,
                            float doppler_pitch) noexcept;
  float synth_locomotion_sample(bool simplified_lod, float doppler_pitch) noexcept;
  float synth_mechanical_sample(float interior_blend_01) noexcept;
  float synth_terrain_layer(float speed_norm, float wetness) noexcept;

  uint32_t entity_id_ = 0;
  bool active_ = false;
  float sample_rate_ = 48000.0f;
  float inv_sr_ = 1.0f / 48000.0f;
  VehicleProfilePod profile_{};
  VehicleSimSnapshot target_{};
  EngineLifecycle lifecycle_ = EngineLifecycle::Running;
  float lifecycle_timer_ = 0.0f;

  // Smoothed engine & motion parameters
  float smooth_rpm_ = 700.0f;
  float smooth_load_ = 0.1f;
  float smooth_speed_ = 0.0f;
  float smooth_turret_spd_ = 0.0f;
  float smooth_elev_spd_ = 0.0f;
  float smooth_doppler_ = 1.0f;
  std::array<float, kTerrainSurfaceCount> terrain_weights_{};

  // Oscillator phases
  float crank_phase_ = 0.0f;
  float trans_phase_ = 0.0f;
  float turbo_phase_ = 0.0f;
  float left_track_phase_ = 0.0f;
  float right_track_phase_ = 0.0f;
  float wheel_phase_ = 0.0f;
  float turret_phase_ = 0.0f;
  float elev_phase_ = 0.0f;
  float brake_phase_ = 0.0f;
  float misfire_phase_ = 0.0f;

  // Transient envelopes (gear clunk, mechanical stop, hatch/door, suspension bump)
  float shift_env_ = 0.0f;
  float stop_thud_env_ = 0.0f;
  float hatch_env_ = 0.0f;
  float hatch_pitch_ = 280.0f;
  float susp_bump_env_ = 0.0f;
  float damage_rattle_env_ = 0.0f;

  // Optional non-owning sample-layer pointers (zero atomic refcount overhead on RT thread)
  const streaming::AudioClip* idle_sample_ = nullptr;
  const streaming::AudioClip* load_sample_ = nullptr;
  double sample_cursor_idle_ = 0.0;
  double sample_cursor_load_ = 0.0;

  // Filters & deterministic noise
  dsp::FastRng rng_{0x5E41C1Eu};
  dsp::PinkNoise pink_{0x714C01u};
  dsp::BiquadFilter exhaust_lpf_;
  dsp::BiquadFilter intake_bpf_;
  dsp::BiquadFilter terrain_bpf_;
  dsp::BiquadFilter hull_res_eq_;
  dsp::BiquadFilter track_bpf_;
  uint32_t filter_update_counter_ = 0;
};

}  // namespace iae::vehicles
