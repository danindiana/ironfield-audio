#include "acoustics/acoustics_engine.hpp"

#include <algorithm>
#include <cmath>

namespace iae::acoustics {

void AcousticsEngine::init() noexcept {
  reset();
  // Default exterior open-field zone (zone 0)
  AcousticZone open_field{};
  open_field.zone_id = 0;
  open_field.radius_m = 100000.0f;
  open_field.reverb_t60_sec = 0.72f;
  open_field.reverb_damping_01 = 0.45f;
  open_field.early_reflections = 0.14f;
  open_field.room_scale = 1.15f;
  open_field.active = true;
  zones_[0] = open_field;
}

void AcousticsEngine::reset() noexcept {
  for (auto& o : occluders_) o = AcousticOccluderProxy{};
  for (auto& z : zones_) z = AcousticZone{};
  current_persp_ = PerspectiveAcoustics{};
  ridge_enabled_ = false;
}

void AcousticsEngine::upsert_occluder(const AcousticOccluderProxy& proxy) noexcept {
  for (auto& o : occluders_) {
    if (o.active && o.entity_id == proxy.entity_id) {
      o = proxy;
      o.active = true;
      return;
    }
  }
  for (auto& o : occluders_) {
    if (!o.active) {
      o = proxy;
      o.active = true;
      return;
    }
  }
}

void AcousticsEngine::update_building_state(uint32_t entity_id, const Vec3& pos,
                                            const Vec3& half_extents, float intact_ratio_01,
                                            bool collapsed) noexcept {
  AcousticOccluderProxy p{};
  p.entity_id = entity_id;
  p.center = pos;
  p.half_extents = half_extents;
  p.intact_ratio_01 = collapsed ? 0.18f : clampf(intact_ratio_01, 0.0f, 1.0f);
  // Collapsed building loses height and acoustic blocking power
  if (collapsed) {
    p.half_extents.y *= 0.25f;
    p.material_absorption = 0.22f;
  } else {
    p.material_absorption = 0.30f + 0.50f * p.intact_ratio_01;
  }
  p.active = true;
  upsert_occluder(p);
}

void AcousticsEngine::remove_occluder(uint32_t entity_id) noexcept {
  for (auto& o : occluders_) {
    if (o.active && o.entity_id == entity_id) {
      o.active = false;
      return;
    }
  }
}

void AcousticsEngine::upsert_zone(const AcousticZone& zone) noexcept {
  for (auto& z : zones_) {
    if (z.active && z.zone_id == zone.zone_id) {
      z = zone;
      z.active = true;
      return;
    }
  }
  for (auto& z : zones_) {
    if (!z.active) {
      z = zone;
      z.active = true;
      return;
    }
  }
}

void AcousticsEngine::set_terrain_ridge(bool enabled, float ridge_x, float ridge_height_m,
                                        float ridge_width_m) noexcept {
  ridge_enabled_ = enabled;
  ridge_x_ = ridge_x;
  ridge_height_m_ = ridge_height_m;
  ridge_width_m_ = std::max(1.0f, ridge_width_m);
}

PerspectiveAcoustics AcousticsEngine::target_for_listener(
    const ListenerState& listener) const noexcept {
  PerspectiveAcoustics p{};
  const float hatch = clampf(listener.hatch_open_01, 0.0f, 1.0f);

  switch (listener.perspective) {
    case CameraPerspective::FirstPersonDriver:
      p.interior_blend_01 = 0.92f;
      p.exterior_lpf_hz = 1350.0f;
      p.local_engine_boost_db = 4.5f;
      p.hull_resonance_gain = 0.85f;
      p.wind_exposure_01 = 0.12f;
      p.near_detail_scale = 1.15f;
      p.overview_event_boost = 0.85f;
      p.reverb_wet_scale = 0.45f;
      break;
    case CameraPerspective::EquipmentOperator:
      p.interior_blend_01 = 0.82f;
      p.exterior_lpf_hz = 1900.0f;
      p.local_engine_boost_db = 2.5f;
      p.hull_resonance_gain = 0.65f;
      p.wind_exposure_01 = 0.20f;
      p.near_detail_scale = 1.10f;
      p.overview_event_boost = 0.95f;
      p.reverb_wet_scale = 0.55f;
      break;
    case CameraPerspective::FirstPersonObservation:
      p.interior_blend_01 = 0.72f;
      p.exterior_lpf_hz = 2800.0f;
      p.local_engine_boost_db = 1.5f;
      p.hull_resonance_gain = 0.45f;
      p.wind_exposure_01 = 0.35f;
      p.near_detail_scale = 1.05f;
      p.overview_event_boost = 1.0f;
      p.reverb_wet_scale = 0.65f;
      break;
    case CameraPerspective::Commander:
      // Smooth hatch-dependent exterior exposure
      p.interior_blend_01 = 0.68f * (1.0f - 0.75f * hatch);
      p.exterior_lpf_hz = 2600.0f + hatch * 13500.0f;
      p.local_engine_boost_db = 1.8f * (1.0f - 0.6f * hatch);
      p.hull_resonance_gain = 0.45f * (1.0f - 0.7f * hatch);
      p.wind_exposure_01 = 0.28f + 0.72f * hatch;
      p.near_detail_scale = 1.0f;
      p.overview_event_boost = 1.0f;
      p.reverb_wet_scale = 0.65f + 0.35f * hatch;
      break;
    case CameraPerspective::ThirdPersonChase:
      p.interior_blend_01 = 0.0f;
      p.exterior_lpf_hz = 18000.0f;
      p.local_engine_boost_db = 0.0f;
      p.hull_resonance_gain = 0.0f;
      p.wind_exposure_01 = 0.85f;
      p.near_detail_scale = 1.0f;
      p.overview_event_boost = 1.0f;
      p.reverb_wet_scale = 1.0f;
      break;
    case CameraPerspective::ExternalOrbit:
      p.interior_blend_01 = 0.0f;
      p.exterior_lpf_hz = 18500.0f;
      p.local_engine_boost_db = 0.0f;
      p.hull_resonance_gain = 0.0f;
      p.wind_exposure_01 = 0.90f;
      p.near_detail_scale = 1.0f;
      p.overview_event_boost = 1.0f;
      p.reverb_wet_scale = 1.0f;
      break;
    case CameraPerspective::ElevatedFollow:
      p.interior_blend_01 = 0.0f;
      p.exterior_lpf_hz = 14000.0f;
      p.local_engine_boost_db = -2.0f;
      p.hull_resonance_gain = 0.0f;
      p.wind_exposure_01 = 1.0f;
      p.near_detail_scale = 0.78f;
      p.overview_event_boost = 1.12f;
      p.reverb_wet_scale = 1.15f;
      break;
    case CameraPerspective::FreeObserver:
      p.interior_blend_01 = 0.0f;
      p.exterior_lpf_hz = 18500.0f;
      p.local_engine_boost_db = 0.0f;
      p.hull_resonance_gain = 0.0f;
      p.wind_exposure_01 = 0.95f;
      p.near_detail_scale = 1.0f;
      p.overview_event_boost = 1.0f;
      p.reverb_wet_scale = 1.0f;
      break;
    case CameraPerspective::TacticalOverhead:
      p.interior_blend_01 = 0.0f;
      p.exterior_lpf_hz = 11500.0f;
      p.local_engine_boost_db = -3.0f;
      p.hull_resonance_gain = 0.0f;
      p.wind_exposure_01 = 0.72f;
      p.near_detail_scale = 0.68f;
      p.overview_event_boost = 1.65f;
      p.reverb_wet_scale = 1.25f;
      break;
    case CameraPerspective::Count:
      break;
  }
  return p;
}

void AcousticsEngine::update_perspective(const ListenerState& listener, float dt_sec) noexcept {
  const PerspectiveAcoustics tgt = target_for_listener(listener);
  // 120 ms smooth transition time constant -> zero clicks, zero loop restarts
  const float alpha = 1.0f - std::exp(-clampf(dt_sec, 0.0f, 0.25f) / 0.12f);
  auto lerp_f = [alpha](float& cur, float target) noexcept { cur += (target - cur) * alpha; };

  lerp_f(current_persp_.interior_blend_01, tgt.interior_blend_01);
  lerp_f(current_persp_.exterior_lpf_hz, tgt.exterior_lpf_hz);
  lerp_f(current_persp_.local_engine_boost_db, tgt.local_engine_boost_db);
  lerp_f(current_persp_.hull_resonance_gain, tgt.hull_resonance_gain);
  lerp_f(current_persp_.wind_exposure_01, tgt.wind_exposure_01);
  lerp_f(current_persp_.near_detail_scale, tgt.near_detail_scale);
  lerp_f(current_persp_.overview_event_boost, tgt.overview_event_boost);
  lerp_f(current_persp_.reverb_wet_scale, tgt.reverb_wet_scale);
}

bool AcousticsEngine::segment_intersects_aabb(const Vec3& a, const Vec3& b, const Vec3& center,
                                              const Vec3& half_extents) noexcept {
  const Vec3 d = b - a;
  float tmin = 0.0f;
  float tmax = 1.0f;

  auto slab = [&](float orig, float dir, float c, float h) noexcept -> bool {
    const float lo = c - h;
    const float hi = c + h;
    if (std::fabs(dir) < 1e-6f) {
      return (orig >= lo && orig <= hi);
    }
    float t1 = (lo - orig) / dir;
    float t2 = (hi - orig) / dir;
    if (t1 > t2) std::swap(t1, t2);
    tmin = std::max(tmin, t1);
    tmax = std::min(tmax, t2);
    return tmin <= tmax;
  };

  if (!slab(a.x, d.x, center.x, half_extents.x)) return false;
  if (!slab(a.y, d.y, center.y, half_extents.y)) return false;
  if (!slab(a.z, d.z, center.z, half_extents.z)) return false;
  return tmax >= 0.0f && tmin <= 1.0f;
}

float AcousticsEngine::compute_occlusion(const Vec3& listener_pos,
                                         const Vec3& source_pos) const noexcept {
  float occ = 0.0f;

  // 1. Building / structure AABB proxy occluders
  for (const auto& o : occluders_) {
    if (!o.active || o.material_absorption <= 1e-3f) continue;
    if (segment_intersects_aabb(listener_pos, source_pos, o.center, o.half_extents)) {
      const float contrib = o.material_absorption * (0.25f + 0.75f * o.intact_ratio_01);
      // Combine independent obstructions smoothly
      occ = 1.0f - (1.0f - occ) * (1.0f - clampf(contrib, 0.0f, 0.92f));
      if (occ > 0.94f) break;
    }
  }

  // 2. Terrain ridge occlusion
  if (ridge_enabled_) {
    const bool spans_ridge = (listener_pos.x < ridge_x_ && source_pos.x > ridge_x_) ||
                             (listener_pos.x > ridge_x_ && source_pos.x < ridge_x_);
    if (spans_ridge) {
      const float t = (ridge_x_ - listener_pos.x) / (source_pos.x - listener_pos.x);
      const float ray_y = listener_pos.y + t * (source_pos.y - listener_pos.y);
      if (ray_y < ridge_height_m_) {
        const float depth = clampf((ridge_height_m_ - ray_y) / std::max(2.0f, ridge_height_m_),
                                   0.0f, 1.0f);
        const float ridge_occ = 0.35f + 0.50f * depth;
        occ = 1.0f - (1.0f - occ) * (1.0f - ridge_occ);
      }
    }
  }

  // 3. Forest zone scattering/attenuation
  const float seg_dist = length(source_pos - listener_pos);
  for (size_t i = 1; i < kMaxZones; ++i) {
    const auto& z = zones_[i];
    if (!z.active || z.forest_attenuation <= 1e-4f) continue;
    const Vec3 mid = (listener_pos + source_pos) * 0.5f;
    if (length(mid - z.center) < z.radius_m) {
      const float f_occ = clampf(z.forest_attenuation * (seg_dist / 100.0f), 0.0f, 0.65f);
      occ = 1.0f - (1.0f - occ) * (1.0f - f_occ);
    }
  }

  return clampf(occ, 0.0f, 0.95f);
}

AcousticZone AcousticsEngine::query_listener_zone(const Vec3& listener_pos) const noexcept {
  // Prefer smallest active matching non-default zone
  const AcousticZone* best = &zones_[0];
  float best_radius = 1e9f;
  for (size_t i = 1; i < kMaxZones; ++i) {
    const auto& z = zones_[i];
    if (!z.active) continue;
    if (length(listener_pos - z.center) <= z.radius_m && z.radius_m < best_radius) {
      best = &z;
      best_radius = z.radius_m;
    }
  }
  return *best;
}

uint32_t AcousticsEngine::active_occluder_count() const noexcept {
  uint32_t c = 0;
  for (const auto& o : occluders_) {
    if (o.active) ++c;
  }
  return c;
}

}  // namespace iae::acoustics
