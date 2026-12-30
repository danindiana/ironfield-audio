#pragma once

#include "core/audio_types.hpp"

#include <array>
#include <cstdint>

namespace iae::acoustics {

// Simplified AABB proxy for buildings & walls (updated on BuildingStateChanged)
struct AcousticOccluderProxy {
  uint32_t entity_id = 0;
  Vec3 center{0.0f, 0.0f, 0.0f};
  Vec3 half_extents{4.0f, 4.0f, 4.0f};
  float material_absorption = 0.72f;  // brick/stone ~0.75, wood ~0.45, rubble ~0.25
  float intact_ratio_01 = 1.0f;       // collapses to rubble => reduced occlusion!
  bool active = false;
};

// Acoustic zone defining reverberation, early reflections, and foliage attenuation
struct AcousticZone {
  uint32_t zone_id = 0;
  Vec3 center{0.0f, 0.0f, 0.0f};
  float radius_m = 60.0f;
  float reverb_t60_sec = 0.95f;
  float reverb_damping_01 = 0.35f;
  float early_reflections = 0.25f;
  float room_scale = 1.0f;
  float forest_attenuation = 0.0f;  // extra HF absorption & scattering per 100m
  bool is_interior = false;
  bool active = false;
};

// Smoothed camera-perspective acoustic parameters (never restarts active loops!)
struct PerspectiveAcoustics {
  float interior_blend_01 = 0.0f;       // 1.0 = inside armored hull, 0.0 = exterior
  float exterior_lpf_hz = 18000.0f;     // low-pass applied to external world when inside hull
  float local_engine_boost_db = 0.0f;   // extra engine/transmission prominence inside vehicle
  float hull_resonance_gain = 0.0f;     // interior chassis rattle & resonance
  float wind_exposure_01 = 1.0f;        // commander hatch open vs closed driver
  float near_detail_scale = 1.0f;       // reduced in TacticalOverhead
  float overview_event_boost = 1.0f;    // boosts explosions/discharges in TacticalOverhead
  float reverb_wet_scale = 1.0f;
};

class AcousticsEngine {
 public:
  static constexpr size_t kMaxOccluders = 256;
  static constexpr size_t kMaxZones = 32;

  void init() noexcept;
  void reset() noexcept;

  // Destructible building & proxy registration (zero heap alloc)
  void upsert_occluder(const AcousticOccluderProxy& proxy) noexcept;
  void update_building_state(uint32_t entity_id, const Vec3& pos, const Vec3& half_extents,
                             float intact_ratio_01, bool collapsed) noexcept;
  void remove_occluder(uint32_t entity_id) noexcept;

  // Acoustic zones (open field, forest, village, urban canyon, interior bunker/barn)
  void upsert_zone(const AcousticZone& zone) noexcept;

  // Simple terrain ridge height callback/parameters for terrain occlusion
  void set_terrain_ridge(bool enabled, float ridge_x, float ridge_height_m, float ridge_width_m) noexcept;

  // Update smoothed camera perspective acoustics (exponential smoothing, zero restarts)
  void update_perspective(const ListenerState& listener, float dt_sec) noexcept;

  // Compute ray-proxy + terrain + forest occlusion [0, 1] between listener and source
  float compute_occlusion(const Vec3& listener_pos, const Vec3& source_pos) const noexcept;

  // Query active acoustic zone at listener position
  AcousticZone query_listener_zone(const Vec3& listener_pos) const noexcept;

  const PerspectiveAcoustics& perspective() const noexcept { return current_persp_; }
  const std::array<AcousticOccluderProxy, kMaxOccluders>& occluders() const noexcept {
    return occluders_;
  }
  const std::array<AcousticZone, kMaxZones>& zones() const noexcept { return zones_; }
  uint32_t active_occluder_count() const noexcept;

 private:
  static bool segment_intersects_aabb(const Vec3& a, const Vec3& b, const Vec3& center,
                                      const Vec3& half_extents) noexcept;

  PerspectiveAcoustics target_for_listener(const ListenerState& listener) const noexcept;

  std::array<AcousticOccluderProxy, kMaxOccluders> occluders_{};
  std::array<AcousticZone, kMaxZones> zones_{};
  PerspectiveAcoustics current_persp_{};

  bool ridge_enabled_ = false;
  float ridge_x_ = 0.0f;
  float ridge_height_m_ = 15.0f;
  float ridge_width_m_ = 25.0f;
};

}  // namespace iae::acoustics
