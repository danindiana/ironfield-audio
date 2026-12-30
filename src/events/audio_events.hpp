#pragma once

#include "core/audio_types.hpp"

#include <nlohmann/json.hpp>

#include <array>
#include <cstdint>
#include <cstring>

namespace iae {

// All 20 versioned Audio Event Types (Directive Section 24)
enum class AudioEventType : uint16_t {
  None = 0,
  EntitySpawned = 1,
  EntityRemoved = 2,
  EngineStarted = 3,
  EngineStopped = 4,
  EngineStateUpdated = 5,
  VehicleMotionUpdated = 6,
  TerrainMaterialChanged = 7,
  GearChanged = 8,
  ArticulationStarted = 9,
  ArticulationStopped = 10,
  GameplayDischarge = 11,
  GameplayImpact = 12,
  ExplosionVisualCreated = 13,
  BuildingStateChanged = 14,
  VehicleComponentDamaged = 15,
  VehicleIgnited = 16,
  VehicleFireExtinguished = 17,
  WeatherStateChanged = 18,
  ListenerChanged = 19,
  DialogueRequested = 20,
  ProjectileFlyby = 21,
  InterfaceCue = 22,
  // RT-safe control events (eliminates UI/sim thread data races on live RT engine)
  MixerBusControl = 23,
  AccessibilityControl = 24,
  SoundscapeChanged = 25,
  ReverbZoneUpdated = 26,
  ThunderTriggered = 27
};

// Fixed-size POD-compatible event struct: zero heap allocations, safe for LockFreeSpscQueue!
struct AudioEvent {
  uint32_t contract_version = kAudioContractVersion;
  uint64_t sequence_id = 0;
  double sim_time_sec = 0.0;
  AudioEventType type = AudioEventType::None;
  uint32_t entity_id = 0;
  uint32_t component_id = 0;
  Vec3 position{0.0f, 0.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  Vec3 up{0.0f, 1.0f, 0.0f};
  Vec3 half_extents{0.0f, 0.0f, 0.0f};

  char profile_id[48]{};
  char tag_id[48]{};

  // Generic numeric payload slots (interpreted by event type)
  float f0 = 0.0f;  // rpm / speed / intensity / wind_speed / intact_ratio / hatch_open
  float f1 = 0.0f;  // idle_rpm / left_track_mps / wind_dir / load
  float f2 = 0.0f;  // max_rpm / right_track_mps / rain_intensity / angular_speed
  float f3 = 0.0f;  // load_01 / brake_01 / thunder_activity
  float f4 = 0.0f;  // throttle_01 / suspension_vel / wetness_01
  float f5 = 0.0f;  // damage_01 / time_of_day_hours
  float f6 = 0.0f;  // cooling_fan_01 / temperature_c
  float f7 = 0.0f;  // sheltered_01 / snow_01

  int32_t i0 = 0;   // prev_gear / enum subtype / priority
  int32_t i1 = 0;   // new_gear / second enum subtype
  uint8_t flags = 0; // bit0: bool flag (engine_running / hit_stop / collapsed / radio_filtered)
                     // bit1: interrupt_lower / enable_propagation_delay
};

inline void set_event_profile(AudioEvent& ev, const char* profile) {
  copy_fixed_str(ev.profile_id, sizeof(ev.profile_id), profile);
}

inline void set_event_tag(AudioEvent& ev, const char* tag) {
  copy_fixed_str(ev.tag_id, sizeof(ev.tag_id), tag);
}

inline const char* audio_event_type_name(AudioEventType t) {
  switch (t) {
    case AudioEventType::EntitySpawned: return "EntitySpawned";
    case AudioEventType::EntityRemoved: return "EntityRemoved";
    case AudioEventType::EngineStarted: return "EngineStarted";
    case AudioEventType::EngineStopped: return "EngineStopped";
    case AudioEventType::EngineStateUpdated: return "EngineStateUpdated";
    case AudioEventType::VehicleMotionUpdated: return "VehicleMotionUpdated";
    case AudioEventType::TerrainMaterialChanged: return "TerrainMaterialChanged";
    case AudioEventType::GearChanged: return "GearChanged";
    case AudioEventType::ArticulationStarted: return "ArticulationStarted";
    case AudioEventType::ArticulationStopped: return "ArticulationStopped";
    case AudioEventType::GameplayDischarge: return "GameplayDischarge";
    case AudioEventType::GameplayImpact: return "GameplayImpact";
    case AudioEventType::ExplosionVisualCreated: return "ExplosionVisualCreated";
    case AudioEventType::BuildingStateChanged: return "BuildingStateChanged";
    case AudioEventType::VehicleComponentDamaged: return "VehicleComponentDamaged";
    case AudioEventType::VehicleIgnited: return "VehicleIgnited";
    case AudioEventType::VehicleFireExtinguished: return "VehicleFireExtinguished";
    case AudioEventType::WeatherStateChanged: return "WeatherStateChanged";
    case AudioEventType::ListenerChanged: return "ListenerChanged";
    case AudioEventType::DialogueRequested: return "DialogueRequested";
    case AudioEventType::ProjectileFlyby: return "ProjectileFlyby";
    case AudioEventType::InterfaceCue: return "InterfaceCue";
    case AudioEventType::MixerBusControl: return "MixerBusControl";
    case AudioEventType::AccessibilityControl: return "AccessibilityControl";
    case AudioEventType::SoundscapeChanged: return "SoundscapeChanged";
    case AudioEventType::ReverbZoneUpdated: return "ReverbZoneUpdated";
    case AudioEventType::ThunderTriggered: return "ThunderTriggered";
    default: return "None";
  }
}

inline nlohmann::json audio_event_to_json(const AudioEvent& ev) {
  const auto safe_str = [](const char* buf, size_t cap) {
    return std::string(buf, ::strnlen(buf, cap));
  };
  return nlohmann::json{
      {"contract_version", ev.contract_version},
      {"sequence_id", ev.sequence_id},
      {"sim_time_sec", ev.sim_time_sec},
      {"event_type", audio_event_type_name(ev.type)},
      {"entity_id", ev.entity_id},
      {"component_id", ev.component_id},
      {"position", {ev.position.x, ev.position.y, ev.position.z}},
      {"velocity", {ev.velocity.x, ev.velocity.y, ev.velocity.z}},
      {"forward", {ev.forward.x, ev.forward.y, ev.forward.z}},
      {"profile_id", safe_str(ev.profile_id, sizeof(ev.profile_id))},
      {"tag_id", safe_str(ev.tag_id, sizeof(ev.tag_id))},
      {"payload",
       {{"f", {ev.f0, ev.f1, ev.f2, ev.f3, ev.f4, ev.f5, ev.f6, ev.f7}},
        {"i", {ev.i0, ev.i1}},
        {"flags", ev.flags}}}};
}

// Fixed-capacity RT-safe scheduler for Sound Propagation Delay (Directive Section 13)
template <size_t MaxPending = 256>
class PropagationDelayQueue {
 public:
  struct Entry {
    bool active = false;
    double emission_sim_time = 0.0;
    double arrival_sim_time = 0.0;
    AudioEvent event{};
  };

  void clear() noexcept {
    for (auto& e : entries_) e.active = false;
    active_count_ = 0;
  }

  bool schedule(const AudioEvent& ev, double emission_time, float distance_m,
                float speed_of_sound_mps) noexcept {
    const float c = std::max(50.0f, speed_of_sound_mps);
    const double delay = static_cast<double>(std::max(0.0f, distance_m) / c);
    for (auto& e : entries_) {
      if (!e.active) {
        e.active = true;
        e.emission_sim_time = emission_time;
        e.arrival_sim_time = emission_time + delay;
        e.event = ev;
        ++active_count_;
        return true;
      }
    }
    return false;
  }

  // Dynamically updates arrival times as listener moves closer/farther from emission origin
  void update_listener_distance(const Vec3& listener_pos, double current_sim_time,
                                float speed_of_sound_mps) noexcept {
    const float c = std::max(50.0f, speed_of_sound_mps);
    for (auto& e : entries_) {
      if (!e.active) continue;
      const float dist = length(e.event.position - listener_pos);
      const double target_arrival = e.emission_sim_time + static_cast<double>(dist / c);
      e.arrival_sim_time = std::max(current_sim_time, target_arrival);
    }
  }

  void cancel_for_entity(uint32_t entity_id) noexcept {
    for (auto& e : entries_) {
      if (e.active && e.event.entity_id == entity_id) {
        e.active = false;
        if (active_count_ > 0) --active_count_;
      }
    }
  }

  template <typename Fn>
  uint32_t dispatch_due(double current_sim_time, Fn&& fn) noexcept {
    uint32_t dispatched = 0;
    for (auto& e : entries_) {
      if (e.active && current_sim_time >= e.arrival_sim_time) {
        e.active = false;
        if (active_count_ > 0) --active_count_;
        fn(e.event);
        ++dispatched;
      }
    }
    return dispatched;
  }

  uint32_t pending_count() const noexcept { return active_count_; }

 private:
  std::array<Entry, MaxPending> entries_{};
  uint32_t active_count_ = 0;
};

}  // namespace iae
