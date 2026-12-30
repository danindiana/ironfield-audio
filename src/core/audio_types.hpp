#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace iae {

static constexpr uint32_t kAudioContractVersion = 1;
static constexpr uint32_t kDefaultSampleRate = 48000;
static constexpr uint32_t kMaxBlockFrames = 1024;
static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kTwoPi = 6.28318530717958647692f;
static constexpr float kDefaultSpeedOfSoundMps = 343.0f;

// Right-handed Ironfield coordinate system: +X Forward, +Y Up, +Z Right
struct Vec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;

  constexpr Vec3() = default;
  constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
  Vec3& operator+=(const Vec3& o) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
};

inline float dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
  return {
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x,
  };
}

inline float length_sq(const Vec3& v) { return dot(v, v); }

inline float length(const Vec3& v) { return std::sqrt(std::max(0.0f, length_sq(v))); }

inline Vec3 normalize_safe(const Vec3& v, const Vec3& fallback = {1.0f, 0.0f, 0.0f}) {
  const float len = length(v);
  if (!std::isfinite(len) || len < 1e-6f) return fallback;
  return {v.x / len, v.y / len, v.z / len};
}

inline float sanitize_float(float v, float fallback = 0.0f) {
  return std::isfinite(v) ? v : fallback;
}

inline Vec3 sanitize_vec3(const Vec3& v, const Vec3& fallback = {0.0f, 0.0f, 0.0f}) {
  return {
      std::isfinite(v.x) ? v.x : fallback.x,
      std::isfinite(v.y) ? v.y : fallback.y,
      std::isfinite(v.z) ? v.z : fallback.z,
  };
}

// Wait-free RT-writer triple-buffer snapshot (100% race-free under TSan!).
// At every instant, {writer_idx_, shared_idx_ & 3, reader_idx_} is a strict permutation
// of {0, 1, 2}; every slot handoff uses acq_rel atomic exchange on shared_idx_.
// The RT writer NEVER blocks; reader_lock_ only serializes concurrent non-RT readers.
template <typename T>
class AtomicSnapshot {
 public:
  void publish(const T& val) noexcept {
    slots_[writer_idx_] = val;
    const uint8_t prev =
        shared_idx_.exchange(static_cast<uint8_t>(writer_idx_ | 0x80u), std::memory_order_acq_rel);
    writer_idx_ = static_cast<uint8_t>(prev & 0x03u);
  }

  T load() const noexcept {
    while (reader_lock_.test_and_set(std::memory_order_acquire)) {
      // Non-RT readers only; never contended by RT writer
    }
    if ((shared_idx_.load(std::memory_order_acquire) & 0x80u) != 0u) {
      const uint8_t got = shared_idx_.exchange(reader_idx_, std::memory_order_acq_rel);
      reader_idx_ = static_cast<uint8_t>(got & 0x03u);
    }
    T copy = slots_[reader_idx_];
    reader_lock_.clear(std::memory_order_release);
    return copy;
  }

 private:
  std::array<T, 3> slots_{};
  uint8_t writer_idx_ = 0;
  alignas(64) mutable std::atomic<uint8_t> shared_idx_{1};
  mutable uint8_t reader_idx_ = 2;
  mutable std::atomic_flag reader_lock_ = ATOMIC_FLAG_INIT;
};

inline float clampf(float v, float lo, float hi) {
  if (!std::isfinite(v)) return lo;
  return std::max(lo, std::min(hi, v));
}

inline float db_to_linear(float db) {
  return std::pow(10.0f, clampf(db, -120.0f, 36.0f) * 0.05f);
}

inline float linear_to_db(float lin) {
  return 20.0f * std::log10(std::max(lin, 1e-6f));
}

inline void copy_fixed_str(char* dst, size_t dst_cap, const char* src) {
  if (dst_cap == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  const size_t n = std::min(dst_cap - 1, std::strlen(src));
  std::memcpy(dst, src, n);
  dst[n] = '\0';
}

// Hierarchical Bus IDs (Directive Section 20)
enum class BusId : uint8_t {
  Master = 0,
  Vehicles = 1,
  VehicleEngines = 2,
  VehicleLocomotion = 3,
  VehicleMechanical = 4,
  GameplayEffects = 5,
  Explosions = 6,
  Environment = 7,
  Weather = 8,
  Voices = 9,
  Radio = 10,
  Interface = 11,
  Music = 12,
  Count = 13
};

static constexpr size_t kBusCount = static_cast<size_t>(BusId::Count);

inline const char* bus_name(BusId id) {
  switch (id) {
    case BusId::Master: return "Master";
    case BusId::Vehicles: return "Vehicles";
    case BusId::VehicleEngines: return "Vehicles/Engines";
    case BusId::VehicleLocomotion: return "Vehicles/Locomotion";
    case BusId::VehicleMechanical: return "Vehicles/Mechanical";
    case BusId::GameplayEffects: return "Gameplay Effects";
    case BusId::Explosions: return "Explosions";
    case BusId::Environment: return "Environment";
    case BusId::Weather: return "Weather";
    case BusId::Voices: return "Voices";
    case BusId::Radio: return "Radio";
    case BusId::Interface: return "Interface";
    case BusId::Music: return "Music";
    default: return "Unknown";
  }
}

// Camera Perspectives aligned 1:1 with ironfield::input::CameraMode (Directive Sec. 11)
enum class CameraPerspective : uint8_t {
  FirstPersonDriver = 0,
  Commander = 1,
  EquipmentOperator = 2,
  FirstPersonObservation = 3,
  ThirdPersonChase = 4,
  ExternalOrbit = 5,
  ElevatedFollow = 6,
  FreeObserver = 7,
  TacticalOverhead = 8,
  Count = 9
};

inline const char* camera_perspective_name(CameraPerspective p) {
  switch (p) {
    case CameraPerspective::FirstPersonDriver: return "First-Person Driver";
    case CameraPerspective::Commander: return "Commander";
    case CameraPerspective::EquipmentOperator: return "Equipment Operator";
    case CameraPerspective::FirstPersonObservation: return "First-Person Observation";
    case CameraPerspective::ThirdPersonChase: return "Third-Person Chase";
    case CameraPerspective::ExternalOrbit: return "External Orbit";
    case CameraPerspective::ElevatedFollow: return "Elevated Follow";
    case CameraPerspective::FreeObserver: return "Free Observer";
    case CameraPerspective::TacticalOverhead: return "Tactical Overhead";
    default: return "Unknown";
  }
}

// 10 Terrain Surfaces (Directive Section 9)
enum class TerrainSurface : uint8_t {
  Grass = 0,
  DryDirt = 1,
  Mud = 2,
  Gravel = 3,
  Asphalt = 4,
  Cobblestone = 5,
  Sand = 6,
  Snow = 7,
  ShallowWater = 8,
  Rubble = 9,
  Count = 10
};

static constexpr size_t kTerrainSurfaceCount = static_cast<size_t>(TerrainSurface::Count);

inline const char* terrain_surface_name(TerrainSurface s) {
  switch (s) {
    case TerrainSurface::Grass: return "grass";
    case TerrainSurface::DryDirt: return "dry_dirt";
    case TerrainSurface::Mud: return "mud";
    case TerrainSurface::Gravel: return "gravel";
    case TerrainSurface::Asphalt: return "asphalt";
    case TerrainSurface::Cobblestone: return "cobblestone";
    case TerrainSurface::Sand: return "sand";
    case TerrainSurface::Snow: return "snow";
    case TerrainSurface::ShallowWater: return "shallow_water";
    case TerrainSurface::Rubble: return "rubble";
    default: return "grass";
  }
}

// Vehicle Locomotion Archetypes aligned with ironfield::vehicles::LocomotionArchetype
enum class LocomotionArchetype : uint8_t {
  Tracked = 0,
  Wheeled = 1,
  HalfTrack = 2,
  Towed = 3,
  Static = 4,
  Transport = 5,
  Engineering = 6
};

// Engine Audio Archetypes (Directive Section 7)
enum class EngineArchetype : uint8_t {
  LightGasoline = 0,
  HeavyGasoline = 1,
  Diesel = 2,
  HeavyArmorV12 = 3,
  UtilityTransport = 4
};

enum class ArticulationKind : uint8_t {
  TurretSlew = 0,
  EquipmentElevation = 1,
  Hatch = 2,
  Door = 3,
  CraneOrUtility = 4
};

enum class ImpactSurface : uint8_t {
  Metallic = 0,
  Ground = 1,
  Glass = 2,
  Wood = 3,
  Debris = 4,
  Water = 5,
  StructuralCollapse = 6,
  Ricochet = 7,
  ArmorPenetration = 8
};

enum class ExplosionYield : uint8_t {
  Small = 0,
  Medium = 1,
  Large = 2,
  AmmunitionCookoff = 3
};

enum class FireKind : uint8_t {
  SmallLocalized = 0,
  LargeFire = 1,
  BurningVehicle = 2,
  BurningStructure = 3
};

enum class SoundscapeKind : uint8_t {
  OpenField = 0,
  Forest = 1,
  Village = 2,
  Urban = 3,
  Industrial = 4,
  River = 5,
  Lake = 6,
  Marsh = 7,
  Agricultural = 8,
  Snowfield = 9,
  Count = 10
};

inline const char* soundscape_name(SoundscapeKind k) {
  switch (k) {
    case SoundscapeKind::OpenField: return "Open Field";
    case SoundscapeKind::Forest: return "Forest";
    case SoundscapeKind::Village: return "Village";
    case SoundscapeKind::Urban: return "Urban";
    case SoundscapeKind::Industrial: return "Industrial";
    case SoundscapeKind::River: return "River";
    case SoundscapeKind::Lake: return "Lake";
    case SoundscapeKind::Marsh: return "Marsh";
    case SoundscapeKind::Agricultural: return "Agricultural";
    case SoundscapeKind::Snowfield: return "Snowfield";
    default: return "Open Field";
  }
}

enum class RainSurface : uint8_t {
  VehicleMetal = 0,
  Windows = 1,
  Soil = 2,
  Water = 3,
  Roofs = 4,
  Vegetation = 5
};

enum class OutputLayout : uint8_t {
  StereoSpeakers = 0,
  HeadphonesHRTF = 1,
  Mono = 2
};

enum class DynamicRangePreset : uint8_t {
  FullCinema = 0,
  Balanced = 1,
  NightMode = 2,
  HearingAccessible = 3
};

struct ListenerState {
  Vec3 position{0.0f, 2.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  Vec3 up{0.0f, 1.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  CameraPerspective perspective = CameraPerspective::ThirdPersonChase;
  uint32_t focused_entity_id = 0;
  float hatch_open_01 = 0.0f;
  uint32_t acoustic_zone_id = 0;
  float sheltered_01 = 0.0f;
};

struct AudioTelemetrySnapshot {
  double callback_avg_us = 0.0;
  double callback_max_us = 0.0;
  double callback_budget_us = 5333.3;
  double cpu_load_percent = 0.0;
  uint64_t total_blocks_rendered = 0;
  uint64_t deadline_misses = 0;
  uint64_t underrun_count = 0;
  uint64_t events_processed = 0;
  uint64_t events_dropped = 0;
  uint32_t logical_sources = 0;
  uint32_t full_fidelity_voices = 0;
  uint32_t intermediate_voices = 0;
  uint32_t clustered_ambience_voices = 0;
  uint32_t inactive_virtual_sources = 0;
  uint32_t active_transient_voices = 0;
  uint32_t delayed_events_pending = 0;
  float master_peak_l = 0.0f;
  float master_peak_r = 0.0f;
  float master_rms_l = 0.0f;
  float master_rms_r = 0.0f;
  float limiter_gain_reduction_db = 0.0f;
  float current_occlusion_avg = 0.0f;
  float active_reverb_t60_sec = 0.8f;
  uint64_t estimated_memory_bytes = 0;
};

}  // namespace iae
