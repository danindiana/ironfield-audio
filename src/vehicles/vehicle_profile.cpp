#include "vehicles/vehicle_profile.hpp"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>

namespace iae::vehicles {

namespace {

EngineArchetype parse_engine_archetype(const std::string& s, bool& ok) {
  ok = true;
  if (s == "light_gasoline") return EngineArchetype::LightGasoline;
  if (s == "heavy_gasoline") return EngineArchetype::HeavyGasoline;
  if (s == "diesel") return EngineArchetype::Diesel;
  if (s == "heavy_armor_v12") return EngineArchetype::HeavyArmorV12;
  if (s == "utility_transport") return EngineArchetype::UtilityTransport;
  ok = false;
  return EngineArchetype::Diesel;
}

LocomotionArchetype parse_locomotion_archetype(const std::string& s, bool& ok) {
  ok = true;
  if (s == "tracked") return LocomotionArchetype::Tracked;
  if (s == "wheeled") return LocomotionArchetype::Wheeled;
  if (s == "halftrack") return LocomotionArchetype::HalfTrack;
  if (s == "towed") return LocomotionArchetype::Towed;
  if (s == "static") return LocomotionArchetype::Static;
  if (s == "transport") return LocomotionArchetype::Transport;
  if (s == "engineering") return LocomotionArchetype::Engineering;
  ok = false;
  return LocomotionArchetype::Tracked;
}

Vec3 read_vec3(const nlohmann::json& j, const char* key, Vec3 def) {
  if (!j.contains(key) || !j[key].is_array() || j[key].size() != 3) return def;
  if (!j[key][0].is_number() || !j[key][1].is_number() || !j[key][2].is_number()) return def;
  return sanitize_vec3({j[key][0].get<float>(), j[key][1].get<float>(), j[key][2].get<float>()},
                       def);
}

}  // namespace

bool parse_and_validate_vehicle_profile_json(const std::string& json_text,
                                             VehicleSoundProfile& out, std::string* err) {
  try {
  nlohmann::json j = nlohmann::json::parse(json_text);

  if (!j.is_object()) {
    if (err) *err = "Root must be a JSON object";
    return false;
  }
  if (!j.contains("schema_version") || !j["schema_version"].is_number_integer() ||
      j["schema_version"].get<int>() != 1) {
    if (err) *err = "Unsupported or missing schema_version (expected 1)";
    return false;
  }
  if (!j.contains("profile_id") || !j["profile_id"].is_string() ||
      j["profile_id"].get<std::string>().empty()) {
    if (err) *err = "Missing or empty profile_id";
    return false;
  }
  if (!j.contains("engine") || !j["engine"].is_object()) {
    if (err) *err = "Missing engine object";
    return false;
  }

  VehicleSoundProfile p{};
  p.schema_version = 1;
  p.profile_id = j["profile_id"].get<std::string>();
  p.display_name = j.value("display_name", p.profile_id);

  bool ok_eng = false, ok_loc = false;
  p.engine_archetype = parse_engine_archetype(j.value("engine_archetype", ""), ok_eng);
  p.locomotion_archetype = parse_locomotion_archetype(j.value("locomotion_archetype", ""), ok_loc);
  if (!ok_eng) {
    if (err) *err = "Invalid engine_archetype";
    return false;
  }
  if (!ok_loc) {
    if (err) *err = "Invalid locomotion_archetype";
    return false;
  }

  if (j.contains("compatible_engine_ids") && j["compatible_engine_ids"].is_array()) {
    for (const auto& item : j["compatible_engine_ids"]) {
      if (item.is_string()) p.compatible_engine_ids.push_back(item.get<std::string>());
    }
  }

  const auto& eng = j["engine"];
  p.cylinders = eng.value("cylinders", 8);
  p.stroke_cycle = eng.value("stroke_cycle", 4);
  p.idle_rpm = eng.value("idle_rpm", 700.0f);
  p.max_rpm = eng.value("max_rpm", 2600.0f);
  p.base_gain_db = eng.value("base_gain_db", 0.0f);

  if (p.cylinders < 2 || p.cylinders > 16 || p.idle_rpm < 200.0f || p.max_rpm <= p.idle_rpm) {
    if (err) *err = "Invalid engine cylinders or RPM range";
    return false;
  }
  if (eng.contains("harmonic_weights") && eng["harmonic_weights"].is_array() &&
      eng["harmonic_weights"].size() == 6) {
    for (size_t i = 0; i < 6; ++i) {
      p.harmonic_weights[i] = clampf(eng["harmonic_weights"][i].get<float>(), 0.0f, 2.0f);
    }
  }
  p.exhaust_cutoff_hz = clampf(eng.value("exhaust_cutoff_hz", 620.0f), 80.0f, 6000.0f);
  p.intake_brightness = clampf(eng.value("intake_brightness", 0.35f), 0.0f, 1.0f);
  p.mechanical_clatter = clampf(eng.value("mechanical_clatter", 0.40f), 0.0f, 1.0f);
  p.cooling_fan_gain = clampf(eng.value("cooling_fan_gain", 0.22f), 0.0f, 1.0f);
  p.turbo_whine_gain = clampf(eng.value("turbo_whine_gain", 0.08f), 0.0f, 1.0f);
  p.sample_idle_path = eng.value("sample_idle_path", "");
  p.sample_load_path = eng.value("sample_load_path", "");

  if (j.contains("transmission") && j["transmission"].is_object()) {
    const auto& tr = j["transmission"];
    p.trans_whine_gain = clampf(tr.value("whine_gain", p.trans_whine_gain), 0.0f, 1.0f);
    p.trans_whine_base_hz = clampf(tr.value("whine_base_hz", p.trans_whine_base_hz), 120.0f, 3200.0f);
    p.shift_clunk_gain = clampf(tr.value("shift_clunk_gain", p.shift_clunk_gain), 0.0f, 1.0f);
    p.brake_squeal_hz = clampf(tr.value("brake_squeal_hz", p.brake_squeal_hz), 300.0f, 6500.0f);
  }

  if (j.contains("locomotion") && j["locomotion"].is_object()) {
    const auto& loc = j["locomotion"];
    p.track_clatter_gain = clampf(loc.value("track_clatter_gain", p.track_clatter_gain), 0.0f, 1.0f);
    p.track_pitch_m = clampf(loc.value("track_pitch_m", p.track_pitch_m), 0.05f, 0.6f);
    p.wheel_roll_gain = clampf(loc.value("wheel_roll_gain", p.wheel_roll_gain), 0.0f, 1.0f);
    p.suspension_creak_gain =
        clampf(loc.value("suspension_creak_gain", p.suspension_creak_gain), 0.0f, 1.0f);
    p.terrain_interaction_gain =
        clampf(loc.value("terrain_interaction_gain", p.terrain_interaction_gain), 0.0f, 1.0f);
  }

  if (j.contains("articulation") && j["articulation"].is_object()) {
    const auto& art = j["articulation"];
    p.turret_motor_hz = clampf(art.value("turret_motor_hz", p.turret_motor_hz), 50.0f, 2200.0f);
    p.turret_gain = clampf(art.value("turret_gain", p.turret_gain), 0.0f, 1.0f);
    p.elevation_motor_hz =
        clampf(art.value("elevation_motor_hz", p.elevation_motor_hz), 50.0f, 2400.0f);
    p.elevation_gain = clampf(art.value("elevation_gain", p.elevation_gain), 0.0f, 1.0f);
    p.hatch_clank_gain = clampf(art.value("hatch_clank_gain", p.hatch_clank_gain), 0.0f, 1.0f);
  }

  if (j.contains("interior_filter") && j["interior_filter"].is_object()) {
    const auto& inf = j["interior_filter"];
    p.interior_exterior_lpf_hz =
        clampf(inf.value("exterior_lowpass_hz", p.interior_exterior_lpf_hz), 200.0f, 12000.0f);
    p.interior_hull_res_hz =
        clampf(inf.value("hull_resonance_hz", p.interior_hull_res_hz), 40.0f, 400.0f);
    p.interior_hull_res_q =
        clampf(inf.value("hull_resonance_q", p.interior_hull_res_q), 0.5f, 8.0f);
    p.interior_engine_boost_db =
        clampf(inf.value("interior_engine_boost_db", p.interior_engine_boost_db), -12.0f, 12.0f);
  }

  if (j.contains("emitters") && j["emitters"].is_object()) {
    const auto& em = j["emitters"];
    p.engine_local_pos = read_vec3(em, "engine_local_pos", p.engine_local_pos);
    p.exhaust_local_pos = read_vec3(em, "exhaust_local_pos", p.exhaust_local_pos);
    p.turret_local_pos = read_vec3(em, "turret_local_pos", p.turret_local_pos);
    p.left_track_local_pos = read_vec3(em, "left_track_local_pos", p.left_track_local_pos);
    p.right_track_local_pos = read_vec3(em, "right_track_local_pos", p.right_track_local_pos);
  }

  out = std::move(p);
  return true;
  } catch (const std::exception& e) {
    if (err) *err = std::string("JSON validation/type error: ") + e.what();
    return false;
  }
}

VehicleProfileRegistry::VehicleProfileRegistry() { register_defaults(); }

void VehicleProfileRegistry::register_defaults() {
  // 1. Heavy Armored V12 Diesel Tracked (e.g., Behemoth / Bastion / Casemate)
  {
    VehicleSoundProfile p{};
    p.profile_id = "heavy_tracked_v12";
    p.display_name = "Heavy Armored V12 Tracked";
    p.compatible_engine_ids = {"engine_v12_heavy", "engine_v12_diesel"};
    p.engine_archetype = EngineArchetype::HeavyArmorV12;
    p.locomotion_archetype = LocomotionArchetype::Tracked;
    p.cylinders = 12;
    p.idle_rpm = 540.0f;
    p.max_rpm = 2250.0f;
    p.base_gain_db = 1.5f;
    p.harmonic_weights = {0.72f, 1.0f, 0.80f, 0.52f, 0.30f, 0.16f};
    p.exhaust_cutoff_hz = 420.0f;
    p.intake_brightness = 0.28f;
    p.mechanical_clatter = 0.65f;
    p.cooling_fan_gain = 0.32f;
    p.turbo_whine_gain = 0.14f;
    p.trans_whine_gain = 0.34f;
    p.trans_whine_base_hz = 380.0f;
    p.track_clatter_gain = 0.85f;
    p.track_pitch_m = 0.18f;
    p.wheel_roll_gain = 0.08f;
    p.suspension_creak_gain = 0.55f;
    p.turret_motor_hz = 165.0f;
    p.turret_gain = 0.58f;
    p.elevation_motor_hz = 250.0f;
    p.elevation_gain = 0.42f;
    register_profile(p);
  }

  // 2. Medium Tank V8 Gasoline Tracked (e.g., Sentinel / Fast TD / Twin V8 Light)
  {
    VehicleSoundProfile p{};
    p.profile_id = "medium_tracked_v8";
    p.display_name = "Medium Tracked V8 Gasoline";
    p.compatible_engine_ids = {"engine_v8_medium", "engine_twin_v8_light", "engine_radial_fast_td"};
    p.engine_archetype = EngineArchetype::HeavyGasoline;
    p.locomotion_archetype = LocomotionArchetype::Tracked;
    p.cylinders = 8;
    p.idle_rpm = 680.0f;
    p.max_rpm = 2750.0f;
    p.base_gain_db = 0.0f;
    p.harmonic_weights = {0.48f, 1.0f, 0.72f, 0.48f, 0.28f, 0.18f};
    p.exhaust_cutoff_hz = 740.0f;
    p.intake_brightness = 0.44f;
    p.mechanical_clatter = 0.46f;
    p.cooling_fan_gain = 0.26f;
    p.turbo_whine_gain = 0.05f;
    p.trans_whine_gain = 0.28f;
    p.trans_whine_base_hz = 520.0f;
    p.track_clatter_gain = 0.68f;
    p.track_pitch_m = 0.15f;
    p.wheel_roll_gain = 0.10f;
    p.suspension_creak_gain = 0.42f;
    p.turret_motor_hz = 225.0f;
    p.turret_gain = 0.48f;
    p.elevation_motor_hz = 320.0f;
    p.elevation_gain = 0.35f;
    register_profile(p);
    fallback_ = p;
  }

  // 3. Wheeled Armored Recon Car (6-Cyl Gasoline, 6x6 / 4x4)
  {
    VehicleSoundProfile p{};
    p.profile_id = "wheeled_recon_6cyl";
    p.display_name = "Wheeled Recon 6-Cylinder";
    p.compatible_engine_ids = {"engine_6cyl_armored_car", "engine_4cyl_scout", "engine_inline_light"};
    p.engine_archetype = EngineArchetype::LightGasoline;
    p.locomotion_archetype = LocomotionArchetype::Wheeled;
    p.cylinders = 6;
    p.idle_rpm = 780.0f;
    p.max_rpm = 3400.0f;
    p.base_gain_db = -2.0f;
    p.harmonic_weights = {0.32f, 1.0f, 0.60f, 0.44f, 0.30f, 0.20f};
    p.exhaust_cutoff_hz = 1050.0f;
    p.intake_brightness = 0.58f;
    p.mechanical_clatter = 0.22f;
    p.cooling_fan_gain = 0.16f;
    p.turbo_whine_gain = 0.04f;
    p.trans_whine_gain = 0.18f;
    p.trans_whine_base_hz = 640.0f;
    p.track_clatter_gain = 0.0f;
    p.wheel_roll_gain = 0.72f;
    p.suspension_creak_gain = 0.28f;
    p.terrain_interaction_gain = 0.65f;
    p.turret_motor_hz = 290.0f;
    p.turret_gain = 0.36f;
    p.elevation_motor_hz = 390.0f;
    p.elevation_gain = 0.25f;
    p.interior_exterior_lpf_hz = 2100.0f;
    register_profile(p);
  }

  // 4. Half-Track Armored Personnel Carrier
  {
    VehicleSoundProfile p{};
    p.profile_id = "halftrack_6cyl";
    p.display_name = "Half-Track 6-Cylinder";
    p.compatible_engine_ids = {"engine_halftrack_6cyl"};
    p.engine_archetype = EngineArchetype::HeavyGasoline;
    p.locomotion_archetype = LocomotionArchetype::HalfTrack;
    p.cylinders = 6;
    p.idle_rpm = 700.0f;
    p.max_rpm = 2900.0f;
    p.base_gain_db = -1.5f;
    p.harmonic_weights = {0.42f, 1.0f, 0.64f, 0.42f, 0.24f, 0.14f};
    p.exhaust_cutoff_hz = 860.0f;
    p.mechanical_clatter = 0.42f;
    p.track_clatter_gain = 0.46f;
    p.track_pitch_m = 0.13f;
    p.wheel_roll_gain = 0.42f;
    p.suspension_creak_gain = 0.36f;
    p.turret_motor_hz = 340.0f;
    p.turret_gain = 0.22f;
    p.interior_exterior_lpf_hz = 3600.0f;  // Open-top halftrack
    register_profile(p);
  }

  // 5. Heavy Multi-Axle Transport / Engineering Diesel
  {
    VehicleSoundProfile p{};
    p.profile_id = "heavy_diesel_transport";
    p.display_name = "Heavy Diesel Transport & Engineering";
    p.compatible_engine_ids = {"engine_6cyl_truck", "engine_6cyl_truck_heavy",
                               "engine_diesel_torque"};
    p.engine_archetype = EngineArchetype::Diesel;
    p.locomotion_archetype = LocomotionArchetype::Transport;
    p.cylinders = 6;
    p.idle_rpm = 580.0f;
    p.max_rpm = 2300.0f;
    p.base_gain_db = -1.0f;
    p.harmonic_weights = {0.62f, 1.0f, 0.78f, 0.56f, 0.35f, 0.22f};
    p.exhaust_cutoff_hz = 520.0f;
    p.mechanical_clatter = 0.72f;  // Characteristic diesel injection knock
    p.cooling_fan_gain = 0.30f;
    p.turbo_whine_gain = 0.22f;
    p.trans_whine_gain = 0.26f;
    p.track_clatter_gain = 0.12f;
    p.wheel_roll_gain = 0.78f;
    p.suspension_creak_gain = 0.48f;
    p.turret_motor_hz = 190.0f;
    p.turret_gain = 0.35f;
    register_profile(p);
  }

  // 6. Light Utility 4-Cylinder
  {
    VehicleSoundProfile p{};
    p.profile_id = "light_utility_4cyl";
    p.display_name = "Light 4-Cylinder Utility";
    p.compatible_engine_ids = {"engine_4cyl_utility"};
    p.engine_archetype = EngineArchetype::UtilityTransport;
    p.locomotion_archetype = LocomotionArchetype::Wheeled;
    p.cylinders = 4;
    p.idle_rpm = 850.0f;
    p.max_rpm = 4200.0f;
    p.base_gain_db = -4.0f;
    p.harmonic_weights = {0.25f, 1.0f, 0.55f, 0.40f, 0.28f, 0.18f};
    p.exhaust_cutoff_hz = 1350.0f;
    p.intake_brightness = 0.65f;
    p.mechanical_clatter = 0.18f;
    p.cooling_fan_gain = 0.12f;
    p.track_clatter_gain = 0.0f;
    p.wheel_roll_gain = 0.62f;
    p.suspension_creak_gain = 0.22f;
    p.interior_exterior_lpf_hz = 5200.0f;
    register_profile(p);
  }
}

bool VehicleProfileRegistry::register_profile(const VehicleSoundProfile& profile) {
  if (profile.profile_id.empty()) return false;
  profiles_[profile.profile_id] = profile;
  for (const auto& alias : profile.compatible_engine_ids) {
    engine_id_alias_[alias] = profile.profile_id;
  }
  return true;
}

size_t VehicleProfileRegistry::load_directory(const std::string& dir_path,
                                              std::vector<std::string>* errors) {
  namespace fs = std::filesystem;
  if (!fs::exists(dir_path) || !fs::is_directory(dir_path)) return 0;
  size_t loaded = 0;
  for (const auto& entry : fs::directory_iterator(dir_path)) {
    if (!entry.is_regular_file() || entry.path().extension() != ".json") continue;
    std::ifstream f(entry.path());
    if (!f.is_open()) continue;
    std::stringstream ss;
    ss << f.rdbuf();
    VehicleSoundProfile p{};
    std::string err;
    if (parse_and_validate_vehicle_profile_json(ss.str(), p, &err)) {
      register_profile(p);
      ++loaded;
    } else if (errors) {
      errors->push_back(entry.path().string() + ": " + err);
    }
  }
  return loaded;
}

const VehicleSoundProfile& VehicleProfileRegistry::resolve(
    const std::string& id_or_engine_loop_id) const {
  auto it = profiles_.find(id_or_engine_loop_id);
  if (it != profiles_.end()) return it->second;
  auto ait = engine_id_alias_.find(id_or_engine_loop_id);
  if (ait != engine_id_alias_.end()) {
    auto pit = profiles_.find(ait->second);
    if (pit != profiles_.end()) return pit->second;
  }
  return fallback_;
}

bool VehicleProfileRegistry::has_exact(const std::string& id) const {
  return profiles_.find(id) != profiles_.end() ||
         engine_id_alias_.find(id) != engine_id_alias_.end();
}

std::vector<std::string> VehicleProfileRegistry::list_profile_ids() const {
  std::vector<std::string> ids;
  ids.reserve(profiles_.size());
  for (const auto& [k, v] : profiles_) ids.push_back(k);
  std::sort(ids.begin(), ids.end());
  return ids;
}

VehicleProfilePod to_profile_pod(const VehicleSoundProfile& p) noexcept {
  VehicleProfilePod pod{};
  copy_fixed_str(pod.profile_id, sizeof(pod.profile_id), p.profile_id.c_str());
  pod.engine_archetype = p.engine_archetype;
  pod.locomotion_archetype = p.locomotion_archetype;
  pod.cylinders = p.cylinders;
  pod.stroke_cycle = p.stroke_cycle;
  pod.idle_rpm = p.idle_rpm;
  pod.max_rpm = p.max_rpm;
  pod.base_gain_db = p.base_gain_db;
  pod.harmonic_weights = p.harmonic_weights;
  pod.exhaust_cutoff_hz = p.exhaust_cutoff_hz;
  pod.intake_brightness = p.intake_brightness;
  pod.mechanical_clatter = p.mechanical_clatter;
  pod.cooling_fan_gain = p.cooling_fan_gain;
  pod.turbo_whine_gain = p.turbo_whine_gain;
  pod.trans_whine_gain = p.trans_whine_gain;
  pod.trans_whine_base_hz = p.trans_whine_base_hz;
  pod.shift_clunk_gain = p.shift_clunk_gain;
  pod.brake_squeal_hz = p.brake_squeal_hz;
  pod.track_clatter_gain = p.track_clatter_gain;
  pod.track_pitch_m = p.track_pitch_m;
  pod.wheel_roll_gain = p.wheel_roll_gain;
  pod.suspension_creak_gain = p.suspension_creak_gain;
  pod.terrain_interaction_gain = p.terrain_interaction_gain;
  pod.turret_motor_hz = p.turret_motor_hz;
  pod.turret_gain = p.turret_gain;
  pod.elevation_motor_hz = p.elevation_motor_hz;
  pod.elevation_gain = p.elevation_gain;
  pod.hatch_clank_gain = p.hatch_clank_gain;
  pod.interior_exterior_lpf_hz = p.interior_exterior_lpf_hz;
  pod.interior_hull_res_hz = p.interior_hull_res_hz;
  pod.interior_hull_res_q = p.interior_hull_res_q;
  pod.interior_engine_boost_db = p.interior_engine_boost_db;
  pod.engine_local_pos = p.engine_local_pos;
  pod.exhaust_local_pos = p.exhaust_local_pos;
  pod.turret_local_pos = p.turret_local_pos;
  pod.left_track_local_pos = p.left_track_local_pos;
  pod.right_track_local_pos = p.right_track_local_pos;
  return pod;
}

bool RtProfileTable::insert(const char* key, const VehicleProfilePod& pod) noexcept {
  if (!key || !key[0]) return false;
  for (size_t i = 0; i < count_; ++i) {
    if (std::strncmp(entries_[i].key, key, sizeof(entries_[i].key)) == 0) {
      entries_[i].pod = pod;
      return true;
    }
  }
  if (count_ >= kMaxEntries) return false;
  copy_fixed_str(entries_[count_].key, sizeof(entries_[count_].key), key);
  entries_[count_].pod = pod;
  entries_[count_].active = true;
  ++count_;
  return true;
}

const VehicleProfilePod& RtProfileTable::resolve_rt(const char* key) const noexcept {
  if (!key || !key[0]) return fallback_;
  for (size_t i = 0; i < count_; ++i) {
    if (entries_[i].active && std::strncmp(entries_[i].key, key, sizeof(entries_[i].key)) == 0) {
      return entries_[i].pod;
    }
  }
  return fallback_;
}

void VehicleProfileRegistry::bake_rt_table(RtProfileTable& out) const noexcept {
  out.clear();
  out.set_fallback(to_profile_pod(fallback_));
  for (const auto& [pid, prof] : profiles_) {
    const auto pod = to_profile_pod(prof);
    out.insert(pid.c_str(), pod);
    for (const auto& alias : prof.compatible_engine_ids) {
      out.insert(alias.c_str(), pod);
    }
  }
}

}  // namespace iae::vehicles
