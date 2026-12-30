#include "core/audio_engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>

namespace iae {

AudioEngine::AudioEngine() : resource_cache_(kDefaultSampleRate), virtualizer_(12000) {}

AudioEngine::~AudioEngine() { shutdown(); }

bool AudioEngine::initialize(const EngineConfig& cfg, std::string* err) {
  shutdown();
  cfg_ = cfg;
  cfg_.sample_rate = std::max(8000u, cfg.sample_rate);
  cfg_.block_frames = std::clamp(cfg.block_frames, 64u, kMaxBlockFrames);
  prop_delay_enabled_.store(cfg.enable_propagation_delay, std::memory_order_relaxed);
  sim_time_sec_ = 0.0;

  if (!cfg.profiles_dir.empty()) {
    profile_registry_.load_directory(cfg.profiles_dir);
  }
  // Bake all registered vehicle profiles into fixed POD table BEFORE starting audio thread!
  profile_registry_.bake_rt_table(rt_profiles_);

  // Preload optional runtime WAV sample layers before starting RT thread (zero RT allocs!)
  std::string assets_root = cfg.assets_dir;
  if (assets_root.empty() && !cfg.profiles_dir.empty()) {
    namespace fs = std::filesystem;
    const fs::path candidate = fs::path(cfg.profiles_dir).parent_path() / "assets";
    if (fs::exists(candidate)) assets_root = candidate.string();
  }
  preload_runtime_assets(assets_root);

  acoustics_.init();
  mixer_.init(static_cast<float>(cfg_.sample_rate));
  env_audio_.init(static_cast<float>(cfg_.sample_rate));
  effects_.init(static_cast<float>(cfg_.sample_rate));
  dialogue_.init(static_cast<float>(cfg_.sample_rate));
  pause_gain_rt_ = 1.0f;
  world_paused_.store(false, std::memory_order_relaxed);
  virtualizer_.clear();
  event_queue_.clear();
  delay_queue_.clear();

  for (size_t i = 0; i < kMaxPhysicalVehicleVoices; ++i) {
    vehicle_slots_[i].voice.set_active(false);
    vehicle_slots_[i].engine_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].loco_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].mech_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].cached_occlusion = 0.0f;
    vehicle_slots_[i].cached_fade = 1.0f;
    vehicle_slots_[i].cached_doppler = 1.0f;
  }

  for (size_t s = 0; s < spatial::SourceVirtualizer::kClusterSectors; ++s) {
    cluster_noise_[s].seed(0xC1050001u + static_cast<uint32_t>(s * 7919u));
    cluster_lpf_[s].configure(dsp::BiquadFilter::Type::LowPass,
                              static_cast<float>(cfg_.sample_rate), 420.0f, 0.8f);
  }

  blocks_rendered_ = 0;
  deadline_misses_ = 0;
  events_processed_ = 0;
  callback_us_ema_ = 0.0;
  callback_us_max_ = 0.0;
  telemetry_rt_ = AudioTelemetrySnapshot{};
  telemetry_snap_.publish(telemetry_rt_);
  subtitle_snap_.publish(dialogue::SubtitleRecord{});
  scope_ring_rt_.fill(0.0f);
  scope_write_rt_ = 0;
  scope_snap_.publish(scope_ring_rt_);

  core::DeviceConfig dcfg{};
  dcfg.backend = cfg_.backend;
  dcfg.sample_rate = cfg_.sample_rate;
  dcfg.block_frames = cfg_.block_frames;
  dcfg.simulate_init_failure = cfg_.simulate_device_failure;

  const bool dev_ok = device_.open(
      dcfg,
      [this](float* out, uint32_t frames) noexcept { render_audio_block_rt(out, frames); },
      err);

  initialized_ = dev_ok;
  return dev_ok;
}

void AudioEngine::shutdown() {
  device_.close();
  initialized_ = false;
}

bool AudioEngine::push_event(const AudioEvent& ev) noexcept {
  return event_queue_.try_push(ev);
}

bool AudioEngine::post_bus_control(BusId bus, float gain_linear, bool muted) noexcept {
  AudioEvent ev{};
  ev.type = AudioEventType::MixerBusControl;
  ev.i0 = static_cast<int32_t>(bus);
  ev.f0 = gain_linear;
  ev.flags = muted ? 1u : 0u;
  return push_event(ev);
}

bool AudioEngine::post_accessibility(const mixer::AccessibilitySettings& settings) noexcept {
  AudioEvent ev{};
  ev.type = AudioEventType::AccessibilityControl;
  ev.i0 = static_cast<int32_t>(settings.output_layout);
  ev.i1 = static_cast<int32_t>(settings.dynamic_range);
  ev.flags = static_cast<uint8_t>((settings.reduced_transient_intensity ? 1u : 0u) |
                                  (settings.subtitles_enabled ? 2u : 0u) |
                                  (settings.visual_notifications_enabled ? 4u : 0u));
  return push_event(ev);
}

bool AudioEngine::post_soundscape(SoundscapeKind kind) noexcept {
  AudioEvent ev{};
  ev.type = AudioEventType::SoundscapeChanged;
  ev.i0 = static_cast<int32_t>(kind);
  return push_event(ev);
}

bool AudioEngine::post_reverb_zone(const acoustics::AcousticZone& zone) noexcept {
  AudioEvent ev{};
  ev.type = AudioEventType::ReverbZoneUpdated;
  ev.entity_id = zone.zone_id;
  ev.position = zone.center;
  ev.f0 = zone.radius_m;
  ev.f1 = zone.reverb_t60_sec;
  ev.f2 = zone.reverb_damping_01;
  ev.f3 = zone.early_reflections;
  ev.f4 = zone.room_scale;
  ev.f5 = zone.forest_attenuation;
  ev.flags = zone.is_interior ? 1u : 0u;
  return push_event(ev);
}

bool AudioEngine::post_thunder(float intensity) noexcept {
  AudioEvent ev{};
  ev.type = AudioEventType::ThunderTriggered;
  ev.f0 = intensity;
  return push_event(ev);
}

void AudioEngine::preload_runtime_assets(const std::string& assets_root) {
  for (auto& e : rt_engine_samples_) e = RtEngineSampleEntry{};
  std::array<const streaming::AudioClip*, 4> dis_clips{};
  std::array<const streaming::AudioClip*, 4> exp_clips{};

  if (assets_root.empty()) {
    effects_.set_sample_banks(dis_clips, exp_clips);
    return;
  }

  namespace fs = std::filesystem;
  const fs::path root(assets_root);

  // 1. Preload engine idle & high-load loops for every engine package directory
  const fs::path eng_dir = root / "engines";
  size_t slot = 0;
  if (fs::exists(eng_dir) && fs::is_directory(eng_dir)) {
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(eng_dir, ec)) {
      if (slot >= kMaxRtEngineSamples) break;
      if (!entry.is_directory()) continue;
      const std::string key = entry.path().filename().string();
      const fs::path idle_p = entry.path() / "v1" / "runtime" / "engine_idle.wav";
      const fs::path load_p = entry.path() / "v1" / "runtime" / "engine_load_high.wav";
      const streaming::AudioClip* ic =
          fs::exists(idle_p) ? resource_cache_.load_clip(key + "_idle", idle_p.string()).get()
                             : nullptr;
      const streaming::AudioClip* lc =
          fs::exists(load_p) ? resource_cache_.load_clip(key + "_load", load_p.string()).get()
                             : nullptr;
      if (ic || lc) {
        copy_fixed_str(rt_engine_samples_[slot].key, sizeof(rt_engine_samples_[slot].key),
                       key.c_str());
        rt_engine_samples_[slot].idle_clip = ic;
        rt_engine_samples_[slot].load_clip = lc;
        rt_engine_samples_[slot].active = true;
        ++slot;
      }
    }
  }

  // 2. Preload 4 discharge calibers & 4 explosion yields for hybrid FX synthesis
  const int dis_ids[4] = {1, 5, 10, 15};
  const int exp_ids[4] = {1, 4, 9, 13};
  for (size_t i = 0; i < 4; ++i) {
    const std::string dname = "discharge_profile_" + std::to_string(dis_ids[i]);
    const fs::path dp = root / "effects" / dname / "v1" / "runtime" / (dname + ".wav");
    if (fs::exists(dp)) {
      dis_clips[i] = resource_cache_.load_clip(dname, dp.string()).get();
    }
    const std::string ename = "explosion_profile_" + std::to_string(exp_ids[i]);
    const fs::path ep = root / "explosions" / ename / "v1" / "runtime" / (ename + ".wav");
    if (fs::exists(ep)) {
      exp_clips[i] = resource_cache_.load_clip(ename, ep.string()).get();
    }
  }
  effects_.set_sample_banks(dis_clips, exp_clips);
}

void AudioEngine::lookup_engine_samples_rt(const char* profile_or_engine_id,
                                           const streaming::AudioClip*& out_idle,
                                           const streaming::AudioClip*& out_load) const noexcept {
  out_idle = nullptr;
  out_load = nullptr;
  if (!profile_or_engine_id || !profile_or_engine_id[0]) return;

  // Direct match (e.g. "engine_v8_medium", "engine_v12_heavy", "engine_v12_diesel")
  for (const auto& e : rt_engine_samples_) {
    if (e.active && std::strncmp(e.key, profile_or_engine_id, sizeof(e.key)) == 0) {
      out_idle = e.idle_clip;
      out_load = e.load_clip;
      return;
    }
  }

  // Fallback mapping from canonical profile IDs to engine asset families
  const char* mapped = nullptr;
  if (std::strcmp(profile_or_engine_id, "heavy_tracked_v12") == 0) mapped = "engine_v12_heavy";
  else if (std::strcmp(profile_or_engine_id, "medium_tracked_v8") == 0) mapped = "engine_v8_medium";
  else if (std::strcmp(profile_or_engine_id, "wheeled_recon_6cyl") == 0) mapped = "engine_6cyl_armored_car";
  else if (std::strcmp(profile_or_engine_id, "halftrack_6cyl") == 0) mapped = "engine_halftrack_6cyl";
  else if (std::strcmp(profile_or_engine_id, "heavy_diesel_transport") == 0) mapped = "engine_6cyl_truck_heavy";
  else if (std::strcmp(profile_or_engine_id, "light_utility_4cyl") == 0) mapped = "engine_4cyl_utility";

  if (mapped) {
    for (const auto& e : rt_engine_samples_) {
      if (e.active && std::strncmp(e.key, mapped, sizeof(e.key)) == 0) {
        out_idle = e.idle_clip;
        out_load = e.load_clip;
        return;
      }
    }
  }
}

vehicles::VehicleAudioVoice* AudioEngine::find_vehicle_voice(uint32_t entity_id) noexcept {
  for (auto& slot : vehicle_slots_) {
    if (slot.voice.active() && slot.voice.entity_id() == entity_id) {
      return &slot.voice;
    }
  }
  return nullptr;
}

vehicles::VehicleAudioVoice* AudioEngine::allocate_vehicle_voice(uint32_t entity_id,
                                                                 const char* profile_id,
                                                                 const Vec3& spawn_pos) noexcept {
  if (auto* existing = find_vehicle_voice(entity_id)) return existing;

  // 1. Prefer an unused physical slot (ZERO heap allocation via rt_profiles_ POD table!)
  VehicleVoiceSlot* chosen = nullptr;
  for (auto& slot : vehicle_slots_) {
    if (!slot.voice.active()) {
      chosen = &slot;
      break;
    }
  }

  // 2. Priority/distance-based voice eviction when all 32 physical slots are occupied
  if (!chosen) {
    const float new_dist = length(spawn_pos - listener_.position);
    float worst_dist = new_dist;
    for (auto& slot : vehicle_slots_) {
      if (slot.voice.entity_id() == listener_.focused_entity_id) continue;
      const float d = length(slot.voice.snapshot().position - listener_.position);
      // Strongly prefer evicting distant/virtualized slots
      const float effective_d = d + (slot.cached_fade < 0.05f ? 500.0f : 0.0f);
      if (effective_d > worst_dist) {
        worst_dist = effective_d;
        chosen = &slot;
      }
    }
  }

  if (!chosen) return nullptr;

  const auto& pod = rt_profiles_.resolve_rt(profile_id);
  const streaming::AudioClip* idle_clip = nullptr;
  const streaming::AudioClip* load_clip = nullptr;
  lookup_engine_samples_rt(profile_id, idle_clip, load_clip);
  if (!idle_clip && !load_clip) {
    lookup_engine_samples_rt(pod.profile_id, idle_clip, load_clip);
  }
  chosen->voice.init(entity_id, pod, static_cast<float>(cfg_.sample_rate), idle_clip, load_clip);
  chosen->engine_sp.reset();
  chosen->loco_sp.reset();
  chosen->mech_sp.reset();
  chosen->cached_occlusion = 0.0f;
  chosen->cached_fade = 1.0f;
  chosen->cached_doppler = 1.0f;
  return &chosen->voice;
}

void AudioEngine::process_single_event_rt(const AudioEvent& raw_ev, bool from_delay_queue) noexcept {
  if (raw_ev.contract_version != kAudioContractVersion) return;

  // Sanitize all spatial vectors & fixed strings up-front so untrusted input can never poison DSP or OOB-read!
  AudioEvent ev = raw_ev;
  ev.profile_id[sizeof(ev.profile_id) - 1] = '\0';
  ev.tag_id[sizeof(ev.tag_id) - 1] = '\0';
  ev.position = sanitize_vec3(ev.position);
  ev.velocity = sanitize_vec3(ev.velocity);
  ev.forward = normalize_safe(sanitize_vec3(ev.forward, {1.0f, 0.0f, 0.0f}));
  ev.up = normalize_safe(sanitize_vec3(ev.up, {0.0f, 1.0f, 0.0f}), {0.0f, 1.0f, 0.0f});
  ev.half_extents = sanitize_vec3(ev.half_extents, {1.0f, 1.0f, 1.0f});

  // Optional Sound Propagation Delay scheduled relative to audio engine's monotonic sim_time_sec_
  if (!from_delay_queue && prop_delay_enabled_.load(std::memory_order_relaxed) &&
      (ev.type == AudioEventType::ExplosionVisualCreated ||
       ev.type == AudioEventType::GameplayDischarge ||
       ev.type == AudioEventType::GameplayImpact)) {
    const float dist = length(ev.position - listener_.position);
    if (dist > 12.0f) {
      if (delay_queue_.schedule(ev, sim_time_sec_, dist, cfg_.speed_of_sound_mps)) {
        return;
      }
    }
  }

  switch (ev.type) {
    case AudioEventType::EntitySpawned: {
      const float spawn_dist = length(ev.position - listener_.position);
      if (spawn_dist <= virtualizer_.budgets().intermediate_dist_m) {
        auto* v = allocate_vehicle_voice(ev.entity_id, ev.profile_id, ev.position);
        if (v) {
          auto snap = v->snapshot();
          snap.position = ev.position;
          snap.velocity = ev.velocity;
          snap.forward = ev.forward;
          snap.rpm = v->profile().idle_rpm;
          v->set_snapshot(snap);
          if ((ev.flags & 1u) == 0u) {
            v->trigger_engine_stop();
          }
        }
      }
      spatial::VirtualSourceState vs{};
      vs.entity_id = ev.entity_id;
      vs.category = spatial::SourceCategory::Vehicle;
      vs.position = ev.position;
      vs.velocity = ev.velocity;
      vs.forward = ev.forward;
      vs.base_priority = 1.0f;
      vs.max_audible_dist_m = 450.0f;
      vs.activity_energy = 0.6f;
      vs.engine_running = (ev.flags & 1u) != 0u;
      copy_fixed_str(vs.profile_id, sizeof(vs.profile_id), ev.profile_id);
      virtualizer_.upsert_source(vs);
      break;
    }

    case AudioEventType::EntityRemoved: {
      for (auto& slot : vehicle_slots_) {
        if (slot.voice.active() && slot.voice.entity_id() == ev.entity_id) {
          slot.voice.set_active(false);
        }
      }
      effects_.remove_entity(ev.entity_id);
      virtualizer_.remove_source(ev.entity_id);
      delay_queue_.cancel_for_entity(ev.entity_id);
      break;
    }

    case AudioEventType::EngineStarted: {
      if (auto* vs = virtualizer_.find_source(ev.entity_id, spatial::SourceCategory::Vehicle)) {
        vs->engine_running = true;
      }
      auto* v = allocate_vehicle_voice(ev.entity_id, ev.profile_id, ev.position);
      if (v) {
        auto snap = v->snapshot();
        snap.position = ev.position;
        v->set_snapshot(snap);
        v->trigger_engine_start();
      }
      break;
    }

    case AudioEventType::EngineStopped: {
      if (auto* vs = virtualizer_.find_source(ev.entity_id, spatial::SourceCategory::Vehicle)) {
        vs->engine_running = false;
      }
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        v->trigger_engine_stop();
      }
      break;
    }

    case AudioEventType::EngineStateUpdated: {
      auto* v = find_vehicle_voice(ev.entity_id);
      auto* vs = virtualizer_.find_source(ev.entity_id, spatial::SourceCategory::Vehicle);
      if (v) {
        auto snap = v->snapshot();
        snap.rpm = sanitize_float(ev.f0, v->profile().idle_rpm);
        snap.load_01 = clampf(ev.f3, 0.0f, 1.0f);
        snap.throttle_01 = clampf(ev.f4, 0.0f, 1.0f);
        snap.engine_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
        snap.cooling_fan_01 = clampf(ev.f6, 0.0f, 1.0f);
        v->set_snapshot(snap);
        if (vs) vs->activity_energy = 0.4f + 0.8f * snap.load_01;
      } else if (vs) {
        vs->activity_energy = 0.4f + 0.8f * clampf(ev.f3, 0.0f, 1.0f);
      }
      break;
    }

    case AudioEventType::VehicleMotionUpdated: {
      auto* vs = virtualizer_.find_source(ev.entity_id, spatial::SourceCategory::Vehicle);
      if (vs) {
        vs->position = ev.position;
        vs->velocity = ev.velocity;
        vs->forward = ev.forward;
      }
      auto* v = find_vehicle_voice(ev.entity_id);
      // Smoothly promote a previously distant virtualized vehicle once it enters audible range!
      if (!v && vs && length(ev.position - listener_.position) <= virtualizer_.budgets().intermediate_dist_m) {
        v = allocate_vehicle_voice(ev.entity_id, vs->profile_id, ev.position);
        if (v && !vs->engine_running) {
          v->trigger_engine_stop();
        }
      }
      if (v) {
        auto snap = v->snapshot();
        snap.position = ev.position;
        snap.velocity = ev.velocity;
        snap.forward = ev.forward;
        snap.speed_mps = sanitize_float(ev.f0, 0.0f);
        snap.left_track_mps = sanitize_float(ev.f1, snap.speed_mps);
        snap.right_track_mps = sanitize_float(ev.f2, snap.speed_mps);
        snap.brake_01 = clampf(ev.f3, 0.0f, 1.0f);
        snap.suspension_vel = sanitize_float(ev.f4, 0.0f);
        snap.chassis_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
        snap.wetness_01 = clampf(ev.f6, 0.0f, 1.0f);
        v->set_snapshot(snap);
      }
      break;
    }

    case AudioEventType::TerrainMaterialChanged: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        auto snap = v->snapshot();
        const int idx = std::clamp(ev.i0, 0, static_cast<int>(kTerrainSurfaceCount - 1));
        snap.terrain = static_cast<TerrainSurface>(idx);
        snap.wetness_01 = clampf(ev.f4, 0.0f, 1.0f);
        v->set_snapshot(snap);
      }
      break;
    }

    case AudioEventType::GearChanged: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        v->trigger_gear_shift(ev.i0, ev.i1);
      }
      break;
    }

    case AudioEventType::ArticulationStarted: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        auto snap = v->snapshot();
        const auto kind = static_cast<ArticulationKind>(std::clamp(ev.i0, 0, 4));
        if (kind == ArticulationKind::TurretSlew) {
          snap.turret_ang_speed = sanitize_float(ev.f2, 0.0f);
          snap.turret_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
          v->set_snapshot(snap);
        } else if (kind == ArticulationKind::EquipmentElevation) {
          snap.elevation_ang_speed = sanitize_float(ev.f2, 0.0f);
          snap.elevation_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
          v->set_snapshot(snap);
        } else if (kind == ArticulationKind::Hatch || kind == ArticulationKind::Door) {
          v->trigger_hatch_or_door(kind, (ev.flags & 1u) != 0u);
        } else {
          snap.turret_ang_speed = sanitize_float(ev.f2, 0.0f);
          v->set_snapshot(snap);
        }
      }
      break;
    }

    case AudioEventType::ArticulationStopped: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        auto snap = v->snapshot();
        const auto kind = static_cast<ArticulationKind>(std::clamp(ev.i0, 0, 4));
        if (kind == ArticulationKind::TurretSlew || kind == ArticulationKind::CraneOrUtility) {
          snap.turret_ang_speed = 0.0f;
        } else if (kind == ArticulationKind::EquipmentElevation) {
          snap.elevation_ang_speed = 0.0f;
        }
        v->set_snapshot(snap);
        if ((ev.flags & 1u) != 0u) {
          v->trigger_mechanical_stop(kind);
        }
      }
      break;
    }

    case AudioEventType::GameplayDischarge:
      effects_.trigger_discharge(ev.entity_id, ev.position, ev.forward, ev.i0,
                                 ev.f0 > 0.0f ? ev.f0 : 1.0f);
      break;

    case AudioEventType::GameplayImpact:
      effects_.trigger_impact(ev.entity_id, ev.position,
                              static_cast<ImpactSurface>(std::clamp(ev.i0, 0, 8)),
                              ev.f0 > 0.0f ? ev.f0 : 1.0f);
      break;

    case AudioEventType::ExplosionVisualCreated:
      effects_.trigger_explosion(ev.entity_id, ev.position,
                                 static_cast<ExplosionYield>(std::clamp(ev.i0, 0, 3)),
                                 ev.f0 > 0.0f ? ev.f0 : 1.0f);
      break;

    case AudioEventType::ProjectileFlyby:
      effects_.trigger_flyby(ev.entity_id, ev.position, ev.velocity, ev.f0 > 0.0f ? ev.f0 : 0.9f);
      break;

    case AudioEventType::InterfaceCue:
      effects_.trigger_interface_cue(ev.i0, ev.f0 > 0.0f ? ev.f0 : 0.7f);
      break;

    case AudioEventType::BuildingStateChanged:
      acoustics_.update_building_state(ev.entity_id, ev.position, ev.half_extents, ev.f0,
                                       (ev.flags & 1u) != 0u);
      if ((ev.flags & 1u) != 0u) {
        effects_.trigger_impact(ev.entity_id, ev.position, ImpactSurface::StructuralCollapse, 1.0f);
      }
      break;

    case AudioEventType::VehicleComponentDamaged:
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        v->trigger_damage_jolt(ev.f0);
      }
      effects_.trigger_impact(ev.entity_id, ev.position, ImpactSurface::Metallic,
                              clampf(ev.f0, 0.3f, 1.2f));
      break;

    case AudioEventType::VehicleIgnited:
      effects_.start_or_update_fire(ev.entity_id, ev.position,
                                    static_cast<FireKind>(std::clamp(ev.i0, 0, 3)),
                                    ev.f0 > 0.0f ? ev.f0 : 0.85f);
      break;

    case AudioEventType::VehicleFireExtinguished:
      effects_.extinguish_fire(ev.entity_id);
      break;

    case AudioEventType::WeatherStateChanged: {
      environment::WeatherAudioState w{};
      w.wind_speed_mps = sanitize_float(ev.f0, 4.5f);
      w.wind_dir_rad = sanitize_float(ev.f1, 0.65f);
      w.rain_intensity_01 = clampf(ev.f2, 0.0f, 1.0f);
      w.thunder_activity_01 = clampf(ev.f3, 0.0f, 1.0f);
      w.wetness_01 = clampf(ev.f4, 0.0f, 1.0f);
      w.time_of_day_hours = clampf(ev.f5, 0.0f, 24.0f);
      w.temperature_c = sanitize_float(ev.f6, 18.0f);
      w.sheltered_01 = clampf(ev.f7, 0.0f, 1.0f);
      w.rain_surface = static_cast<RainSurface>(std::clamp(ev.i0, 0, 5));
      w.snow_01 =
          (w.temperature_c <= 0.5f && w.rain_intensity_01 > 0.05f) ? w.rain_intensity_01 : 0.0f;
      env_audio_.set_weather(w);
      break;
    }

    case AudioEventType::ListenerChanged: {
      listener_.position = ev.position;
      listener_.forward = ev.forward;
      listener_.up = ev.up;
      listener_.velocity = ev.velocity;
      listener_.perspective = static_cast<CameraPerspective>(
          std::clamp(ev.i0, 0, static_cast<int>(CameraPerspective::Count) - 1));
      listener_.focused_entity_id = ev.entity_id;
      listener_.hatch_open_01 = clampf(ev.f0, 0.0f, 1.0f);
      listener_.sheltered_01 = clampf(ev.f7, 0.0f, 1.0f);
      delay_queue_.update_listener_distance(listener_.position, sim_time_sec_,
                                            cfg_.speed_of_sound_mps);
      break;
    }

    case AudioEventType::DialogueRequested: {
      dialogue::DialogueRequest dr{};
      dr.sequence_id = ev.sequence_id;
      dr.entity_id = ev.entity_id;
      dr.priority = ev.i0;
      dr.language = static_cast<dialogue::FactionLanguage>(std::clamp(ev.i1, 0, 3));
      dr.radio_filtered = (ev.flags & 1u) != 0u;
      dr.interrupt_lower = (ev.flags & 2u) != 0u;
      dr.sim_time_sec = sim_time_sec_;
      copy_fixed_str(dr.speaker_id, sizeof(dr.speaker_id), ev.profile_id);
      copy_fixed_str(dr.cue_id, sizeof(dr.cue_id), ev.tag_id);
      dialogue_.request_line(dr);
      break;
    }

    // RT-safe live control events (eliminates UI/sim data races!)
    case AudioEventType::MixerBusControl: {
      const int idx = std::clamp(ev.i0, 0, static_cast<int>(kBusCount) - 1);
      const auto bus = static_cast<BusId>(idx);
      mixer_.set_bus_gain(bus, ev.f0);
      mixer_.set_bus_mute(bus, (ev.flags & 1u) != 0u);
      break;
    }

    case AudioEventType::AccessibilityControl: {
      mixer::AccessibilitySettings as{};
      as.output_layout = static_cast<OutputLayout>(std::clamp(ev.i0, 0, 2));
      as.dynamic_range = static_cast<DynamicRangePreset>(std::clamp(ev.i1, 0, 3));
      as.reduced_transient_intensity = (ev.flags & 1u) != 0u;
      as.subtitles_enabled = (ev.flags & 2u) != 0u;
      as.visual_notifications_enabled = (ev.flags & 4u) != 0u;
      mixer_.set_accessibility(as);
      break;
    }

    case AudioEventType::SoundscapeChanged: {
      const int idx = std::clamp(ev.i0, 0, static_cast<int>(SoundscapeKind::Count) - 1);
      env_audio_.set_soundscape(static_cast<SoundscapeKind>(idx));
      break;
    }

    case AudioEventType::ReverbZoneUpdated: {
      acoustics::AcousticZone z{};
      z.zone_id = ev.entity_id;
      z.center = ev.position;
      z.radius_m = std::max(1.0f, sanitize_float(ev.f0, 60.0f));
      z.reverb_t60_sec = clampf(ev.f1, 0.12f, 6.0f);
      z.reverb_damping_01 = clampf(ev.f2, 0.05f, 0.85f);
      z.early_reflections = clampf(ev.f3, 0.0f, 1.0f);
      z.room_scale = clampf(ev.f4, 0.25f, 2.0f);
      z.forest_attenuation = clampf(ev.f5, 0.0f, 1.0f);
      z.is_interior = (ev.flags & 1u) != 0u;
      z.active = true;
      acoustics_.upsert_zone(z);
      break;
    }

    case AudioEventType::ThunderTriggered:
      env_audio_.trigger_thunder(clampf(ev.f0, 0.1f, 1.0f));
      break;

    case AudioEventType::None:
      break;
  }
}

void AudioEngine::render_distant_clusters_rt(uint32_t frames) noexcept {
  const auto& clusters = virtualizer_.clusters();
  for (size_t s = 0; s < spatial::SourceVirtualizer::kClusterSectors; ++s) {
    const auto& c = clusters[s];
    if (c.source_count == 0 || c.total_energy < 1e-4f) continue;

    const float pan = std::sin(c.azimuth_rad);
    const float ang = (pan + 1.0f) * 0.25f * kPi;
    const float amp = std::tanh(c.total_energy * 0.22f) * 0.085f;
    const float gl = std::cos(ang) * amp;
    const float gr = std::sin(ang) * amp;

    for (uint32_t f = 0; f < frames; ++f) {
      const float rumble = cluster_lpf_[s].process(cluster_noise_[s].next());
      mixer_.add_sample_to_bus(BusId::Environment, f, rumble * gl, rumble * gr, 0.25f);
    }
  }
}

void AudioEngine::render_offline_block(float* out_interleaved_stereo, uint32_t frames) noexcept {
  render_audio_block_rt(out_interleaved_stereo, frames);
}

void AudioEngine::render_audio_block_rt(float* out_interleaved_stereo, uint32_t frames) noexcept {
  const auto t0 = std::chrono::steady_clock::now();
  const uint32_t n = std::min(frames, kMaxBlockFrames);
  const float sr = static_cast<float>(cfg_.sample_rate);
  const float dt_real = static_cast<float>(n) / sr;
  const float tscale = time_scale_.load(std::memory_order_relaxed);
  sim_time_sec_ += static_cast<double>(dt_real * tscale);

  // 1. Bounded drain of lock-free simulation event queue (max 256 events/block)
  AudioEvent ev{};
  uint32_t drained = 0;
  while (drained < 256u && event_queue_.try_pop(ev)) {
    process_single_event_rt(ev, false);
    ++drained;
    ++events_processed_;
  }

  // 2. Dispatch propagation-delayed events whose acoustic wavefront arrived
  delay_queue_.dispatch_due(sim_time_sec_, [this](const AudioEvent& delayed_ev) noexcept {
    process_single_event_rt(delayed_ev, true);
  });

  // 3. Update perspective acoustics & active acoustic zone reverberation
  acoustics_.update_perspective(listener_, dt_real);
  const auto& persp = acoustics_.perspective();
  const auto zone = acoustics_.query_listener_zone(listener_.position);
  mixer_.set_reverb_params(zone.reverb_t60_sec, zone.reverb_damping_01,
                           zone.early_reflections * persp.reverb_wet_scale, zone.room_scale);

  // 4. Update large-scale source virtualizer (O(N) + O(K log K), O(1) lookup, zero RT allocs!)
  virtualizer_.update(listener_, dt_real);

  // 4b. Auto-promote stationary/distant vehicles promoted by camera fly-over into physical slots
  // Strictly O(1) via virtualizer_.promoted_indices() (at most 2 promotions per block)
  {
    uint32_t promotions = 0;
    const auto& all_sources = virtualizer_.sources();
    for (uint32_t idx : virtualizer_.promoted_indices()) {
      if (promotions >= 2u) break;
      if (idx >= all_sources.size()) continue;
      const auto& vs = all_sources[idx];
      if (!vs.active || vs.category != spatial::SourceCategory::Vehicle || !vs.profile_id[0]) {
        continue;
      }
      if (!find_vehicle_voice(vs.entity_id)) {
        auto* v = allocate_vehicle_voice(vs.entity_id, vs.profile_id, vs.position);
        if (v) {
          auto snap = v->snapshot();
          snap.position = vs.position;
          snap.velocity = vs.velocity;
          snap.forward = vs.forward;
          v->set_snapshot(snap);
          if (!vs.engine_running) v->trigger_engine_stop();
        }
        ++promotions;
      }
    }
  }

  // 5. Amortized proxy-mesh occlusion update
  const float manual_occ = manual_occ_override_.load(std::memory_order_relaxed);
  auto eval_occ = [&](const Vec3& pos) noexcept -> float {
    if (manual_occ >= 0.0f) return clampf(manual_occ, 0.0f, 0.95f);
    return acoustics_.compute_occlusion(listener_.position, pos);
  };

  uint32_t occ_budget = 4;
  float occ_sum = 0.0f;
  uint32_t active_veh = 0;
  const OutputLayout layout = mixer_.accessibility().output_layout;

  for (size_t i = 0; i < kMaxPhysicalVehicleVoices; ++i) {
    auto& slot = vehicle_slots_[i];
    if (!slot.voice.active()) continue;

    const bool is_focused = (slot.voice.entity_id() == listener_.focused_entity_id);
    const auto& snap = slot.voice.snapshot();

    slot.simplified_lod = false;
    slot.cached_fade = 1.0f;
    if (auto* vs = virtualizer_.find_source(slot.voice.entity_id(), spatial::SourceCategory::Vehicle)) {
      slot.cached_fade = vs->fade_gain_01;  // Click-free smooth fade on BOTH promotion and demotion!
      if (vs->tier == spatial::VirtualizationTier::Intermediate) {
        slot.simplified_lod = true;
      } else if ((vs->tier == spatial::VirtualizationTier::InactiveVirtual ||
                  vs->tier == spatial::VirtualizationTier::DistantClustered) &&
                 vs->fade_gain_01 <= 0.0005f && !is_focused) {
        // Recycle physical DSP slot cleanly once fully faded out into virtualized tier
        slot.voice.set_active(false);
        continue;
      }
    }
    ++active_veh;

    if (is_focused || (occ_budget > 0 && ((i + occlusion_rr_cursor_) % 4u == 0u))) {
      slot.cached_occlusion = (is_focused && persp.interior_blend_01 > 0.5f)
                                  ? 0.0f
                                  : eval_occ(snap.position);
      if (occ_budget > 0) --occ_budget;
    }
    occ_sum += slot.cached_occlusion;

    const float ext_occ =
        (!is_focused && persp.interior_blend_01 > 0.1f)
            ? std::max(slot.cached_occlusion, persp.interior_blend_01 * 0.72f)
            : slot.cached_occlusion;

    // Engine / Exhaust spatial params (exhaust points rearward: -forward)
    const float ov_ref_scale =
        (listener_.perspective == CameraPerspective::TacticalOverhead) ? 2.4f : 1.0f;
    spatial::SpatialParams sp_eng{};
    sp_eng.position = slot.voice.exhaust_world_pos();
    sp_eng.forward = snap.forward * -1.0f;
    sp_eng.velocity = snap.velocity;
    sp_eng.ref_distance_m = 7.0f * ov_ref_scale;
    sp_eng.max_distance_m = 450.0f;
    sp_eng.inner_cone_cos = 0.25f;
    sp_eng.outer_cone_cos = -0.65f;
    sp_eng.outer_cone_gain = 0.72f;
    sp_eng.occlusion_01 = ext_occ;
    auto eval_eng = spatial::evaluate_spatial(sp_eng, listener_, sr, cfg_.speed_of_sound_mps);
    slot.cached_doppler = eval_eng.doppler_pitch;  // Actually apply Doppler pitch to vehicle audio!
    eval_eng.total_gain *= slot.cached_fade * (is_focused ? 1.0f : persp.near_detail_scale);
    slot.engine_sp.configure(eval_eng, ext_occ, layout);

    spatial::SpatialParams sp_loc = sp_eng;
    sp_loc.position = snap.position;
    sp_loc.inner_cone_cos = -1.0f;
    auto eval_loc = spatial::evaluate_spatial(sp_loc, listener_, sr, cfg_.speed_of_sound_mps);
    eval_loc.total_gain *= slot.cached_fade * persp.near_detail_scale;
    slot.loco_sp.configure(eval_loc, ext_occ, layout);

    spatial::SpatialParams sp_mech = sp_loc;
    sp_mech.position = slot.voice.turret_world_pos();
    auto eval_mech = spatial::evaluate_spatial(sp_mech, listener_, sr, cfg_.speed_of_sound_mps);
    eval_mech.total_gain *= slot.cached_fade * (is_focused ? 1.0f : persp.near_detail_scale);
    slot.mech_sp.configure(eval_mech, ext_occ, layout);
  }
  ++occlusion_rr_cursor_;

  // 6. Prepare effects spatializers
  effects_.prepare_block(listener_, layout, persp.overview_event_boost, eval_occ);

  // 7. Begin mixer block & render all voices
  mixer_.begin_block(n);

  // Smooth click-free world-pause ducking (keeps UI cues & voices crisp while silencing roaring engines)
  const float pause_target = world_paused_.load(std::memory_order_relaxed) ? 0.0f : 1.0f;
  const float pause_alpha = 1.0f - std::exp(-(static_cast<float>(n) / sr) / 0.06f);
  pause_gain_rt_ += (pause_target - pause_gain_rt_) * pause_alpha;
  const float wg = pause_gain_rt_;

  if (wg > 0.0005f) {
    for (auto& slot : vehicle_slots_) {
      if (!slot.voice.active() || slot.cached_fade < 0.001f) continue;
      const bool is_focused = (slot.voice.entity_id() == listener_.focused_entity_id);
      const float local_interior = is_focused ? persp.interior_blend_01 : 0.0f;
      for (uint32_t f = 0; f < n; ++f) {
        const auto ch = slot.voice.render_sample(slot.simplified_lod, local_interior,
                                                 slot.cached_doppler);
        float el = 0.0f, er = 0.0f, ll = 0.0f, lr = 0.0f, ml = 0.0f, mr = 0.0f;
        slot.engine_sp.process_sample(ch.engine * wg, el, er);
        slot.loco_sp.process_sample(ch.locomotion * wg, ll, lr);
        slot.mech_sp.process_sample(ch.mechanical * wg, ml, mr);
        mixer_.add_sample_to_bus(BusId::VehicleEngines, f, el, er);
        mixer_.add_sample_to_bus(BusId::VehicleLocomotion, f, ll, lr);
        mixer_.add_sample_to_bus(BusId::VehicleMechanical, f, ml, mr);
      }
    }

    render_distant_clusters_rt(n);
  }

  for (uint32_t f = 0; f < n; ++f) {
    float env_l = 0.0f, env_r = 0.0f, wx_l = 0.0f, wx_r = 0.0f;
    env_audio_.render_sample(persp.wind_exposure_01, persp.exterior_lpf_hz,
                             env_l, env_r, wx_l, wx_r);
    const float env_pause = 0.25f + 0.75f * wg;
    mixer_.add_sample_to_bus(BusId::Environment, f, env_l * env_pause, env_r * env_pause);
    mixer_.add_sample_to_bus(BusId::Weather, f, wx_l * env_pause, wx_r * env_pause);

    float fx_l = 0.0f, fx_r = 0.0f, exp_l = 0.0f, exp_r = 0.0f, ui_l = 0.0f, ui_r = 0.0f;
    effects_.render_sample(persp.interior_blend_01, fx_l, fx_r, exp_l, exp_r, ui_l, ui_r);
    mixer_.add_sample_to_bus(BusId::GameplayEffects, f, fx_l * wg, fx_r * wg);
    mixer_.add_sample_to_bus(BusId::Explosions, f, exp_l * wg, exp_r * wg);
    mixer_.add_sample_to_bus(BusId::Interface, f, ui_l, ui_r);

    float vox_l = 0.0f, vox_r = 0.0f, rad_l = 0.0f, rad_r = 0.0f;
    dialogue_.render_sample(vox_l, vox_r, rad_l, rad_r);
    mixer_.add_sample_to_bus(BusId::Voices, f, vox_l, vox_r);
    mixer_.add_sample_to_bus(BusId::Radio, f, rad_l, rad_r);
  }

  // 8. Finalize hierarchical mix, FDN reverb, sidechain ducking, compressor, lookahead limiter
  mixer_.finalize_block(out_interleaved_stereo, n);

  // 9. Publish TSan-clean lock-free waveform scope snapshot
  for (uint32_t f = 0; f < n; ++f) {
    scope_ring_rt_[scope_write_rt_] =
        0.5f * (out_interleaved_stereo[f * 2] + out_interleaved_stereo[f * 2 + 1]);
    scope_write_rt_ = (scope_write_rt_ + 1u) & (kWaveformScopeSize - 1u);
  }
  std::array<float, kWaveformScopeSize> ordered_scope{};
  for (size_t i = 0; i < kWaveformScopeSize; ++i) {
    ordered_scope[i] = scope_ring_rt_[(scope_write_rt_ + i) & (kWaveformScopeSize - 1u)];
  }
  scope_snap_.publish(ordered_scope);

  // 10. Publish TSan-clean lock-free telemetry & subtitle snapshots
  const auto t1 = std::chrono::steady_clock::now();
  const double elapsed_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
  const double budget_us = static_cast<double>(n) / static_cast<double>(cfg_.sample_rate) * 1e6;
  ++blocks_rendered_;
  if (elapsed_us > budget_us) ++deadline_misses_;
  callback_us_ema_ =
      (blocks_rendered_ == 1) ? elapsed_us : (0.95 * callback_us_ema_ + 0.05 * elapsed_us);
  callback_us_max_ = std::max(callback_us_max_, elapsed_us);

  const auto& vstats = virtualizer_.stats();
  telemetry_rt_.callback_avg_us = callback_us_ema_;
  telemetry_rt_.callback_max_us = callback_us_max_;
  telemetry_rt_.callback_budget_us = budget_us;
  telemetry_rt_.cpu_load_percent = (budget_us > 0.0) ? (callback_us_ema_ / budget_us) * 100.0 : 0.0;
  telemetry_rt_.total_blocks_rendered = blocks_rendered_;
  telemetry_rt_.deadline_misses = deadline_misses_;
  telemetry_rt_.underrun_count = device_.device_underruns();
  telemetry_rt_.events_processed = events_processed_;
  telemetry_rt_.events_dropped = event_queue_.dropped_count();
  telemetry_rt_.logical_sources = vstats.total_logical;
  telemetry_rt_.full_fidelity_voices = vstats.full_fidelity;
  telemetry_rt_.intermediate_voices = vstats.intermediate;
  telemetry_rt_.clustered_ambience_voices = vstats.active_clusters;
  telemetry_rt_.inactive_virtual_sources = vstats.inactive_virtual;
  telemetry_rt_.active_transient_voices =
      effects_.active_transient_count() + effects_.active_fire_count();
  telemetry_rt_.delayed_events_pending = delay_queue_.pending_count();
  telemetry_rt_.master_peak_l = mixer_.master_peak_l();
  telemetry_rt_.master_peak_r = mixer_.master_peak_r();
  telemetry_rt_.master_rms_l = mixer_.master_rms_l();
  telemetry_rt_.master_rms_r = mixer_.master_rms_r();
  telemetry_rt_.limiter_gain_reduction_db = mixer_.limiter_gr_db();
  telemetry_rt_.current_occlusion_avg = (active_veh > 0) ? (occ_sum / active_veh) : 0.0f;
  telemetry_rt_.active_reverb_t60_sec = mixer_.active_reverb_t60();
  telemetry_rt_.estimated_memory_bytes =
      sizeof(*this) + virtualizer_.estimated_memory_bytes() + resource_cache_.total_memory_bytes();

  telemetry_snap_.publish(telemetry_rt_);
  subtitle_snap_.publish(dialogue_.active_subtitle());
}

AudioTelemetrySnapshot AudioEngine::telemetry() const noexcept { return telemetry_snap_.load(); }

void AudioEngine::copy_scope_waveform(
    std::array<float, kWaveformScopeSize>& out_mono) const noexcept {
  out_mono = scope_snap_.load();
}

dialogue::SubtitleRecord AudioEngine::latest_subtitle() const noexcept {
  return subtitle_snap_.load();
}

nlohmann::json AudioEngine::serialize_state_json() const {
  nlohmann::json j;
  j["contract_version"] = kAudioContractVersion;
  j["sim_time_sec"] = sim_time_sec_;
  j["time_scale"] = time_scale_.load(std::memory_order_relaxed);
  j["soundscape"] = static_cast<int>(env_audio_.soundscape());
  j["listener"] = {
      {"pos", {listener_.position.x, listener_.position.y, listener_.position.z}},
      {"forward", {listener_.forward.x, listener_.forward.y, listener_.forward.z}},
      {"up", {listener_.up.x, listener_.up.y, listener_.up.z}},
      {"perspective", static_cast<int>(listener_.perspective)},
      {"focused_entity_id", listener_.focused_entity_id},
      {"hatch_open_01", listener_.hatch_open_01}};

  const auto& w = env_audio_.weather();
  j["weather"] = {
      {"wind_speed_mps", w.wind_speed_mps},
      {"rain_intensity_01", w.rain_intensity_01},
      {"thunder_activity_01", w.thunder_activity_01},
      {"wetness_01", w.wetness_01},
      {"time_of_day_hours", w.time_of_day_hours},
      {"temperature_c", w.temperature_c},
      {"sheltered_01", w.sheltered_01},
      {"rain_surface", static_cast<int>(w.rain_surface)}};

  const auto& acc = mixer_.accessibility();
  j["accessibility"] = {
      {"output_layout", static_cast<int>(acc.output_layout)},
      {"dynamic_range", static_cast<int>(acc.dynamic_range)},
      {"reduced_transient_intensity", acc.reduced_transient_intensity},
      {"subtitles_enabled", acc.subtitles_enabled},
      {"visual_notifications_enabled", acc.visual_notifications_enabled}};

  nlohmann::json buses = nlohmann::json::array();
  for (size_t i = 0; i < kBusCount; ++i) {
    const auto& b = mixer_.bus_config(static_cast<BusId>(i));
    buses.push_back({{"id", i},
                     {"gain", b.gain_linear},
                     {"muted", b.muted},
                     {"low_shelf_db", b.low_shelf_db},
                     {"high_shelf_db", b.high_shelf_db},
                     {"reverb_send", b.reverb_send}});
  }
  j["buses"] = buses;

  nlohmann::json vehs = nlohmann::json::array();
  for (const auto& slot : vehicle_slots_) {
    if (!slot.voice.active()) continue;
    const auto& s = slot.voice.snapshot();
    vehs.push_back({{"entity_id", slot.voice.entity_id()},
                    {"profile_id", std::string(slot.voice.profile().profile_id)},
                    {"pos", {s.position.x, s.position.y, s.position.z}},
                    {"rpm", s.rpm},
                    {"load_01", s.load_01},
                    {"speed_mps", s.speed_mps},
                    {"gear", s.gear},
                    {"terrain", static_cast<int>(s.terrain)}});
  }
  j["vehicles"] = vehs;

  // Also persist distant virtualized vehicles (without physical slots) so full battlefield restores!
  nlohmann::json virt_vehs = nlohmann::json::array();
  for (const auto& vs : virtualizer_.sources()) {
    if (!vs.active || vs.category != spatial::SourceCategory::Vehicle || !vs.profile_id[0]) {
      continue;
    }
    bool has_physical = false;
    for (const auto& slot : vehicle_slots_) {
      if (slot.voice.active() && slot.voice.entity_id() == vs.entity_id) {
        has_physical = true;
        break;
      }
    }
    if (!has_physical) {
      virt_vehs.push_back({{"entity_id", vs.entity_id},
                           {"profile_id", std::string(vs.profile_id, ::strnlen(vs.profile_id, sizeof(vs.profile_id)))},
                           {"pos", {vs.position.x, vs.position.y, vs.position.z}},
                           {"engine_running", vs.engine_running}});
    }
  }
  j["virtual_vehicles"] = virt_vehs;

  nlohmann::json occs = nlohmann::json::array();
  for (const auto& o : acoustics_.occluders()) {
    if (!o.active) continue;
    occs.push_back({{"entity_id", o.entity_id},
                    {"center", {o.center.x, o.center.y, o.center.z}},
                    {"half_extents", {o.half_extents.x, o.half_extents.y, o.half_extents.z}},
                    {"intact_ratio_01", o.intact_ratio_01},
                    {"material_absorption", o.material_absorption}});
  }
  j["occluders"] = occs;

  nlohmann::json zones = nlohmann::json::array();
  for (const auto& z : acoustics_.zones()) {
    if (!z.active) continue;
    zones.push_back({{"zone_id", z.zone_id},
                     {"center", {z.center.x, z.center.y, z.center.z}},
                     {"radius_m", z.radius_m},
                     {"reverb_t60_sec", z.reverb_t60_sec},
                     {"reverb_damping_01", z.reverb_damping_01},
                     {"early_reflections", z.early_reflections},
                     {"room_scale", z.room_scale},
                     {"forest_attenuation", z.forest_attenuation},
                     {"is_interior", z.is_interior}});
  }
  j["zones"] = zones;

  nlohmann::json fires = nlohmann::json::array();
  for (const auto& f : effects_.fires()) {
    if (!f.active || f.extinguishing) continue;
    fires.push_back({{"entity_id", f.entity_id},
                     {"pos", {f.position.x, f.position.y, f.position.z}},
                     {"kind", static_cast<int>(f.kind)},
                     {"intensity_01", f.intensity_01}});
  }
  j["fires"] = fires;
  return j;
}

bool AudioEngine::restore_state_json(const nlohmann::json& j) {
  try {
  if (!j.is_object() || j.value("contract_version", 0u) != kAudioContractVersion) return false;
  sim_time_sec_ = j.value("sim_time_sec", 0.0);
  set_time_scale(j.value("time_scale", 1.0f));
  env_audio_.set_soundscape(static_cast<SoundscapeKind>(
      std::clamp(j.value("soundscape", 0), 0, static_cast<int>(SoundscapeKind::Count) - 1)));

  if (j.contains("listener") && j["listener"].is_object()) {
    const auto& l = j["listener"];
    if (l.contains("pos") && l["pos"].size() == 3) {
      listener_.position = sanitize_vec3({l["pos"][0], l["pos"][1], l["pos"][2]});
    }
    if (l.contains("forward") && l["forward"].size() == 3) {
      listener_.forward = normalize_safe(sanitize_vec3({l["forward"][0], l["forward"][1], l["forward"][2]}));
    }
    if (l.contains("up") && l["up"].size() == 3) {
      listener_.up = normalize_safe(sanitize_vec3({l["up"][0], l["up"][1], l["up"][2]}, {0.0f, 1.0f, 0.0f}),
                                    {0.0f, 1.0f, 0.0f});
    }
    listener_.perspective = static_cast<CameraPerspective>(
        std::clamp(l.value("perspective", 4), 0, static_cast<int>(CameraPerspective::Count) - 1));
    listener_.focused_entity_id = l.value("focused_entity_id", 0u);
    listener_.hatch_open_01 = clampf(l.value("hatch_open_01", 0.0f), 0.0f, 1.0f);
  }

  if (j.contains("weather") && j["weather"].is_object()) {
    const auto& wj = j["weather"];
    environment::WeatherAudioState w{};
    w.wind_speed_mps = sanitize_float(wj.value("wind_speed_mps", 4.5f), 4.5f);
    w.rain_intensity_01 = clampf(wj.value("rain_intensity_01", 0.0f), 0.0f, 1.0f);
    w.thunder_activity_01 = clampf(wj.value("thunder_activity_01", 0.0f), 0.0f, 1.0f);
    w.wetness_01 = clampf(wj.value("wetness_01", 0.1f), 0.0f, 1.0f);
    w.time_of_day_hours = clampf(wj.value("time_of_day_hours", 14.0f), 0.0f, 24.0f);
    w.temperature_c = sanitize_float(wj.value("temperature_c", 18.0f), 18.0f);
    w.sheltered_01 = clampf(wj.value("sheltered_01", 0.0f), 0.0f, 1.0f);
    w.rain_surface = static_cast<RainSurface>(std::clamp(wj.value("rain_surface", 2), 0, 5));
    env_audio_.set_weather(w);
  }

  if (j.contains("accessibility") && j["accessibility"].is_object()) {
    const auto& aj = j["accessibility"];
    mixer::AccessibilitySettings as{};
    as.output_layout = static_cast<OutputLayout>(std::clamp(aj.value("output_layout", 1), 0, 2));
    as.dynamic_range = static_cast<DynamicRangePreset>(std::clamp(aj.value("dynamic_range", 1), 0, 3));
    as.reduced_transient_intensity = aj.value("reduced_transient_intensity", false);
    as.subtitles_enabled = aj.value("subtitles_enabled", true);
    as.visual_notifications_enabled = aj.value("visual_notifications_enabled", true);
    mixer_.set_accessibility(as);
  }

  if (j.contains("buses") && j["buses"].is_array()) {
    for (const auto& b : j["buses"]) {
      const size_t id = b.value("id", size_t{999});
      if (id < kBusCount) {
        const auto bid = static_cast<BusId>(id);
        mixer_.set_bus_gain(bid, b.value("gain", 1.0f));
        mixer_.set_bus_mute(bid, b.value("muted", false));
        if (b.contains("low_shelf_db") || b.contains("high_shelf_db")) {
          mixer_.set_bus_eq(bid, b.value("low_shelf_db", 0.0f), b.value("high_shelf_db", 0.0f));
        }
        if (b.contains("reverb_send")) {
          mixer_.set_bus_reverb_send(bid, b.value("reverb_send", 0.15f));
        }
      }
    }
  }

  for (auto& slot : vehicle_slots_) slot.voice.set_active(false);
  virtualizer_.clear();
  if (j.contains("vehicles") && j["vehicles"].is_array()) {
    for (const auto& vj : j["vehicles"]) {
      const uint32_t eid = vj.value("entity_id", 0u);
      const std::string pid = vj.value("profile_id", std::string("medium_tracked_v8"));
      Vec3 pos{0.0f, 0.0f, 0.0f};
      if (vj.contains("pos") && vj["pos"].size() == 3) {
        pos = sanitize_vec3({vj["pos"][0], vj["pos"][1], vj["pos"][2]});
      }
      auto* v = allocate_vehicle_voice(eid, pid.c_str(), pos);
      if (v) {
        auto s = v->snapshot();
        s.position = pos;
        s.rpm = sanitize_float(vj.value("rpm", v->profile().idle_rpm), v->profile().idle_rpm);
        s.load_01 = clampf(vj.value("load_01", 0.1f), 0.0f, 1.0f);
        s.speed_mps = sanitize_float(vj.value("speed_mps", 0.0f), 0.0f);
        s.gear = vj.value("gear", 1);
        s.terrain = static_cast<TerrainSurface>(
            std::clamp(vj.value("terrain", 0), 0, static_cast<int>(kTerrainSurfaceCount) - 1));
        v->set_snapshot(s);
      }
      // Re-register restored vehicle in virtualizer WITH profile_id preserved for future re-promotion!
      spatial::VirtualSourceState vs{};
      vs.entity_id = eid;
      vs.category = spatial::SourceCategory::Vehicle;
      vs.position = pos;
      vs.base_priority = 1.0f;
      vs.max_audible_dist_m = 450.0f;
      vs.activity_energy = 0.6f;
      vs.engine_running = true;
      copy_fixed_str(vs.profile_id, sizeof(vs.profile_id), pid.c_str());
      virtualizer_.upsert_source(vs);
    }
  }
  if (j.contains("virtual_vehicles") && j["virtual_vehicles"].is_array()) {
    for (const auto& vv : j["virtual_vehicles"]) {
      spatial::VirtualSourceState vs{};
      vs.entity_id = vv.value("entity_id", 0u);
      vs.category = spatial::SourceCategory::Vehicle;
      if (vv.contains("pos") && vv["pos"].size() == 3) {
        vs.position = sanitize_vec3({vv["pos"][0], vv["pos"][1], vv["pos"][2]});
      }
      vs.base_priority = 1.0f;
      vs.max_audible_dist_m = 450.0f;
      vs.activity_energy = 0.6f;
      vs.engine_running = vv.value("engine_running", true);
      const std::string pid = vv.value("profile_id", std::string("medium_tracked_v8"));
      copy_fixed_str(vs.profile_id, sizeof(vs.profile_id), pid.c_str());
      virtualizer_.upsert_source(vs);
    }
  }

  acoustics_.init();
  if (j.contains("occluders") && j["occluders"].is_array()) {
    for (const auto& oj : j["occluders"]) {
      acoustics::AcousticOccluderProxy p{};
      p.entity_id = oj.value("entity_id", 0u);
      if (oj.contains("center") && oj["center"].size() == 3) {
        p.center = sanitize_vec3({oj["center"][0], oj["center"][1], oj["center"][2]});
      }
      if (oj.contains("half_extents") && oj["half_extents"].size() == 3) {
        p.half_extents =
            sanitize_vec3({oj["half_extents"][0], oj["half_extents"][1], oj["half_extents"][2]});
      }
      p.intact_ratio_01 = clampf(oj.value("intact_ratio_01", 1.0f), 0.0f, 1.0f);
      p.material_absorption = clampf(oj.value("material_absorption", 0.72f), 0.0f, 1.0f);
      p.active = true;
      acoustics_.upsert_occluder(p);
    }
  }
  if (j.contains("zones") && j["zones"].is_array()) {
    for (const auto& zj : j["zones"]) {
      acoustics::AcousticZone z{};
      z.zone_id = zj.value("zone_id", 0u);
      if (zj.contains("center") && zj["center"].size() == 3) {
        z.center = sanitize_vec3({zj["center"][0], zj["center"][1], zj["center"][2]});
      }
      z.radius_m = std::max(1.0f, sanitize_float(zj.value("radius_m", 60.0f), 60.0f));
      z.reverb_t60_sec = clampf(zj.value("reverb_t60_sec", 0.95f), 0.12f, 6.0f);
      z.reverb_damping_01 = clampf(zj.value("reverb_damping_01", 0.35f), 0.05f, 0.85f);
      z.early_reflections = clampf(zj.value("early_reflections", 0.25f), 0.0f, 1.0f);
      z.room_scale = clampf(zj.value("room_scale", 1.0f), 0.25f, 2.0f);
      z.forest_attenuation = clampf(zj.value("forest_attenuation", 0.0f), 0.0f, 1.0f);
      z.is_interior = zj.value("is_interior", false);
      z.active = true;
      acoustics_.upsert_zone(z);
    }
  }

  effects_.reset();
  if (j.contains("fires") && j["fires"].is_array()) {
    for (const auto& fj : j["fires"]) {
      Vec3 pos{0.0f, 0.0f, 0.0f};
      if (fj.contains("pos") && fj["pos"].size() == 3) {
        pos = sanitize_vec3({fj["pos"][0], fj["pos"][1], fj["pos"][2]});
      }
      effects_.start_or_update_fire(
          fj.value("entity_id", 0u), pos,
          static_cast<FireKind>(std::clamp(fj.value("kind", 2), 0, 3)),
          clampf(fj.value("intensity_01", 0.85f), 0.05f, 1.5f));
    }
  }

  return true;
  } catch (const std::exception&) {
    return false;
  }
}

}  // namespace iae
