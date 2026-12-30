#pragma once

#include "core/audio_types.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace iae::vehicles {

struct VehicleSoundProfile {
  uint32_t schema_version = 1;
  std::string profile_id = "default_medium_tank";
  std::string display_name = "Default Medium Armored";
  std::vector<std::string> compatible_engine_ids;
  EngineArchetype engine_archetype = EngineArchetype::Diesel;
  LocomotionArchetype locomotion_archetype = LocomotionArchetype::Tracked;

  // Engine synthesis parameters
  int cylinders = 8;
  int stroke_cycle = 4;
  float idle_rpm = 700.0f;
  float max_rpm = 2600.0f;
  float base_gain_db = 0.0f;
  std::array<float, 6> harmonic_weights{0.45f, 1.0f, 0.65f, 0.42f, 0.25f, 0.14f};
  float exhaust_cutoff_hz = 620.0f;
  float intake_brightness = 0.35f;
  float mechanical_clatter = 0.40f;
  float cooling_fan_gain = 0.22f;
  float turbo_whine_gain = 0.08f;
  std::string sample_idle_path;
  std::string sample_load_path;

  // Transmission
  float trans_whine_gain = 0.24f;
  float trans_whine_base_hz = 460.0f;
  float shift_clunk_gain = 0.55f;
  float brake_squeal_hz = 1650.0f;

  // Locomotion
  float track_clatter_gain = 0.65f;
  float track_pitch_m = 0.16f;
  float wheel_roll_gain = 0.15f;
  float suspension_creak_gain = 0.38f;
  float terrain_interaction_gain = 0.52f;

  // Articulation
  float turret_motor_hz = 210.0f;
  float turret_gain = 0.45f;
  float elevation_motor_hz = 310.0f;
  float elevation_gain = 0.32f;
  float hatch_clank_gain = 0.50f;

  // Interior acoustic perspective shaping
  float interior_exterior_lpf_hz = 1400.0f;
  float interior_hull_res_hz = 115.0f;
  float interior_hull_res_q = 2.4f;
  float interior_engine_boost_db = 4.0f;

  // Local attachment offsets (+X forward, +Y up, +Z right)
  Vec3 engine_local_pos{-1.6f, 1.0f, 0.0f};
  Vec3 exhaust_local_pos{-2.8f, 1.1f, 0.5f};
  Vec3 turret_local_pos{0.2f, 2.2f, 0.0f};
  Vec3 left_track_local_pos{0.0f, 0.45f, -1.35f};
  Vec3 right_track_local_pos{0.0f, 0.45f, 1.35f};
};

// Strictly POD RT-safe snapshot of VehicleSoundProfile (ZERO std::string / std::vector / heap!)
struct VehicleProfilePod {
  char profile_id[48]{};
  EngineArchetype engine_archetype = EngineArchetype::Diesel;
  LocomotionArchetype locomotion_archetype = LocomotionArchetype::Tracked;
  int cylinders = 8;
  int stroke_cycle = 4;
  float idle_rpm = 700.0f;
  float max_rpm = 2600.0f;
  float base_gain_db = 0.0f;
  std::array<float, 6> harmonic_weights{0.45f, 1.0f, 0.65f, 0.42f, 0.25f, 0.14f};
  float exhaust_cutoff_hz = 620.0f;
  float intake_brightness = 0.35f;
  float mechanical_clatter = 0.40f;
  float cooling_fan_gain = 0.22f;
  float turbo_whine_gain = 0.08f;
  float trans_whine_gain = 0.24f;
  float trans_whine_base_hz = 460.0f;
  float shift_clunk_gain = 0.55f;
  float brake_squeal_hz = 1650.0f;
  float track_clatter_gain = 0.65f;
  float track_pitch_m = 0.16f;
  float wheel_roll_gain = 0.15f;
  float suspension_creak_gain = 0.38f;
  float terrain_interaction_gain = 0.52f;
  float turret_motor_hz = 210.0f;
  float turret_gain = 0.45f;
  float elevation_motor_hz = 310.0f;
  float elevation_gain = 0.32f;
  float hatch_clank_gain = 0.50f;
  float interior_exterior_lpf_hz = 1400.0f;
  float interior_hull_res_hz = 115.0f;
  float interior_hull_res_q = 2.4f;
  float interior_engine_boost_db = 4.0f;
  Vec3 engine_local_pos{-1.6f, 1.0f, 0.0f};
  Vec3 exhaust_local_pos{-2.8f, 1.1f, 0.5f};
  Vec3 turret_local_pos{0.2f, 2.2f, 0.0f};
  Vec3 left_track_local_pos{0.0f, 0.45f, -1.35f};
  Vec3 right_track_local_pos{0.0f, 0.45f, 1.35f};
};

VehicleProfilePod to_profile_pod(const VehicleSoundProfile& p) noexcept;

// Fixed-capacity RT-safe POD profile table (baked before audio thread starts -> zero allocs!)
class RtProfileTable {
 public:
  static constexpr size_t kMaxEntries = 64;
  struct Entry {
    char key[48]{};
    VehicleProfilePod pod{};
    bool active = false;
  };

  void clear() noexcept { count_ = 0; }
  void set_fallback(const VehicleProfilePod& pod) noexcept { fallback_ = pod; }
  bool insert(const char* key, const VehicleProfilePod& pod) noexcept;
  const VehicleProfilePod& resolve_rt(const char* key) const noexcept;

 private:
  VehicleProfilePod fallback_{};
  std::array<Entry, kMaxEntries> entries_{};
  size_t count_ = 0;
};

// Validates a vehicle profile JSON object and parses into VehicleSoundProfile
bool parse_and_validate_vehicle_profile_json(const std::string& json_text,
                                             VehicleSoundProfile& out,
                                             std::string* err = nullptr);

class VehicleProfileRegistry {
 public:
  VehicleProfileRegistry();

  // Register built-in canonical profiles for all 5 engine archetypes & Ironfield vehicles
  void register_defaults();

  // Load all *.json vehicle profiles from a directory
  size_t load_directory(const std::string& dir_path, std::vector<std::string>* errors = nullptr);

  bool register_profile(const VehicleSoundProfile& profile);

  // Lookup by profile_id or compatible_engine_id (returns fallback default if not found)
  const VehicleSoundProfile& resolve(const std::string& id_or_engine_loop_id) const;
  bool has_exact(const std::string& id) const;
  std::vector<std::string> list_profile_ids() const;

  // Bake all registered profiles & aliases into an RT-safe zero-allocation POD table
  void bake_rt_table(RtProfileTable& out) const noexcept;

 private:
  VehicleSoundProfile fallback_{};
  std::unordered_map<std::string, VehicleSoundProfile> profiles_;
  std::unordered_map<std::string, std::string> engine_id_alias_;
};

}  // namespace iae::vehicles
