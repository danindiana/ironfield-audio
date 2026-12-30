#include "core/audio_engine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace iae {

AudioEngine::AudioEngine() : resource_cache_(kDefaultSampleRate), virtualizer_(12000) {}

AudioEngine::~AudioEngine() { shutdown(); }

bool AudioEngine::initialize(const EngineConfig& cfg, std::string* err) {
  shutdown();
  cfg_ = cfg;
  cfg_.sample_rate = std::max(8000u, cfg.sample_rate);
  cfg_.block_frames = std::clamp(cfg.block_frames, 64u, kMaxBlockFrames);
  prop_delay_enabled_.store(cfg.enable_propagation_delay);
  sim_time_sec_ = 0.0;

  if (!cfg.profiles_dir.empty()) {
    profile_registry_.load_directory(cfg.profiles_dir);
  }

  acoustics_.init();
  mixer_.init(static_cast<float>(cfg_.sample_rate));
  env_audio_.init(static_cast<float>(cfg_.sample_rate));
  effects_.init(static_cast<float>(cfg_.sample_rate));
  dialogue_.init(static_cast<float>(cfg_.sample_rate));
  virtualizer_.clear();
  event_queue_.clear();
  delay_queue_.clear();

  for (size_t i = 0; i < kMaxPhysicalVehicleVoices; ++i) {
    vehicle_slots_[i].voice.set_active(false);
    vehicle_slots_[i].engine_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].loco_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].mech_sp.init(static_cast<float>(cfg_.sample_rate));
    vehicle_slots_[i].cached_occlusion = 0.0f;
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
  scope_buf_.fill(0.0f);
  scope_write_.store(0);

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

vehicles::VehicleAudioVoice* AudioEngine::find_vehicle_voice(uint32_t entity_id) noexcept {
  for (auto& slot : vehicle_slots_) {
    if (slot.voice.active() && slot.voice.entity_id() == entity_id) {
      return &slot.voice;
    }
  }
  return nullptr;
}

vehicles::VehicleAudioVoice* AudioEngine::allocate_vehicle_voice(uint32_t entity_id,
                                                                 const char* profile_id) noexcept {
  if (auto* existing = find_vehicle_voice(entity_id)) return existing;
  for (auto& slot : vehicle_slots_) {
    if (!slot.voice.active()) {
      const auto& prof = profile_registry_.resolve(profile_id ? profile_id : "");
      slot.voice.init(entity_id, prof, static_cast<float>(cfg_.sample_rate));
      slot.engine_sp.reset();
      slot.loco_sp.reset();
      slot.mech_sp.reset();
      slot.cached_occlusion = 0.0f;
      return &slot.voice;
    }
  }
  return nullptr;
}

void AudioEngine::process_single_event_rt(const AudioEvent& ev, bool from_delay_queue) noexcept {
  if (ev.contract_version != kAudioContractVersion) return;

  // Optional Sound Propagation Delay for distant impulsive gameplay events (Directive Sec. 13)
  if (!from_delay_queue && prop_delay_enabled_.load(std::memory_order_relaxed) &&
      (ev.type == AudioEventType::ExplosionVisualCreated ||
       ev.type == AudioEventType::GameplayDischarge ||
       ev.type == AudioEventType::GameplayImpact)) {
    const float dist = length(ev.position - listener_.position);
    if (dist > 12.0f) {
      const double emit_t = (ev.sim_time_sec > 0.0) ? ev.sim_time_sec : sim_time_sec_;
      if (delay_queue_.schedule(ev, emit_t, dist, cfg_.speed_of_sound_mps)) {
        return;
      }
    }
  }

  switch (ev.type) {
    case AudioEventType::EntitySpawned: {
      auto* v = allocate_vehicle_voice(ev.entity_id, ev.profile_id);
      if (v) {
        auto snap = v->snapshot();
        snap.position = ev.position;
        snap.velocity = ev.velocity;
        snap.forward = normalize_safe(ev.forward);
        snap.rpm = v->profile().idle_rpm;
        v->set_snapshot(snap);
        if ((ev.flags & 1u) == 0u) {
          v->trigger_engine_stop();
        }
      }
      spatial::VirtualSourceState vs{};
      vs.entity_id = ev.entity_id;
      vs.category = spatial::SourceCategory::Vehicle;
      vs.position = ev.position;
      vs.velocity = ev.velocity;
      vs.base_priority = 1.0f;
      vs.max_audible_dist_m = 450.0f;
      vs.activity_energy = 0.6f;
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
      auto* v = allocate_vehicle_voice(ev.entity_id, ev.profile_id);
      if (v) {
        auto snap = v->snapshot();
        snap.position = ev.position;
        v->set_snapshot(snap);
        v->trigger_engine_start();
      }
      break;
    }

    case AudioEventType::EngineStopped: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        v->trigger_engine_stop();
      }
      break;
    }

    case AudioEventType::EngineStateUpdated: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        auto snap = v->snapshot();
        snap.rpm = sanitize_float(ev.f0, v->profile().idle_rpm);
        snap.load_01 = clampf(ev.f3, 0.0f, 1.0f);
        snap.throttle_01 = clampf(ev.f4, 0.0f, 1.0f);
        snap.engine_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
        snap.cooling_fan_01 = clampf(ev.f6, 0.0f, 1.0f);
        v->set_snapshot(snap);
        if (auto* vs = virtualizer_.find_source(ev.entity_id)) {
          vs->activity_energy = 0.4f + 0.8f * snap.load_01;
        }
      }
      break;
    }

    case AudioEventType::VehicleMotionUpdated: {
      if (auto* v = find_vehicle_voice(ev.entity_id)) {
        auto snap = v->snapshot();
        snap.position = ev.position;
        snap.velocity = ev.velocity;
        snap.forward = normalize_safe(ev.forward);
        snap.speed_mps = sanitize_float(ev.f0, 0.0f);
        snap.left_track_mps = sanitize_float(ev.f1, snap.speed_mps);
        snap.right_track_mps = sanitize_float(ev.f2, snap.speed_mps);
        snap.brake_01 = clampf(ev.f3, 0.0f, 1.0f);
        snap.suspension_vel = sanitize_float(ev.f4, 0.0f);
        snap.chassis_damage_01 = clampf(ev.f5, 0.0f, 1.0f);
        snap.wetness_01 = clampf(ev.f6, 0.0f, 1.0f);
        v->set_snapshot(snap);
      }
      if (auto* vs = virtualizer_.find_source(ev.entity_id)) {
        vs->position = ev.position;
        vs->velocity = ev.velocity;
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
      effects_.trigger_discharge(ev.entity_id, ev.position, normalize_safe(ev.forward), ev.i0,
                                 ev.f0 > 0.0f ? ev.f0 : 1.0f);
      break;

    case AudioEventType::GameplayImpact:
      effects_.trigger_impact(ev.entity_id, ev.position,
                              static_cast<ImpactSurface>(std::clamp(ev.i0, 0, 6)),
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
      w.snow_01 = (w.temperature_c <= 0.5f && w.rain_intensity_01 > 0.05f) ? w.rain_intensity_01 : 0.0f;
      env_audio_.set_weather(w);
      break;
    }

    case AudioEventType::ListenerChanged: {
      listener_.position = ev.position;
      listener_.forward = normalize_safe(ev.forward);
      listener_.up = normalize_safe(ev.up, {0.0f, 1.0f, 0.0f});
      listener_.velocity = ev.velocity;
      listener_.perspective =
          static_cast<CameraPerspective>(std::clamp(ev.i0, 0, static_cast<int>(CameraPerspective::Count) - 1));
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

    case AudioEventType::None:
      break;
  }
}

void AudioEngine::render_distant_clusters_rt(uint32_t frames) noexcept {
  const auto& clusters = virtualizer_.clusters();
  for (size_t s = 0; s < spatial::SourceVirtualizer::kClusterSectors; ++s) {
    const auto& c = clusters[s];
    if (c.source_count == 0 || c.total_energy < 1e-4f) continue;

    // Constant-power pan from cluster azimuth sector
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

  // 4. Update large-scale source virtualizer (O(N) + O(K log K), zero heap allocs!)
  virtualizer_.update(listener_, dt_real);

  // 5. Amortized proxy-mesh occlusion update (at most 4 vehicles per block + manual override)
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
    ++active_veh;

    const bool is_focused = (slot.voice.entity_id() == listener_.focused_entity_id);
    const auto& snap = slot.voice.snapshot();

    // Update virtualization tier / fade from virtualizer if registered
    slot.simplified_lod = false;
    slot.cached_fade = 1.0f;
    if (auto* vs = virtualizer_.find_source(slot.voice.entity_id())) {
      if (vs->tier == spatial::VirtualizationTier::Intermediate) {
        slot.simplified_lod = true;
      } else if (vs->tier == spatial::VirtualizationTier::InactiveVirtual ||
                 vs->tier == spatial::VirtualizationTier::DistantClustered) {
        slot.cached_fade = vs->fade_gain_01;
      }
    }

    // Amortized occlusion raycast (focused vehicle always immediate; others round-robin)
    if (is_focused || (occ_budget > 0 && ((i + occlusion_rr_cursor_) % 4u == 0u))) {
      slot.cached_occlusion = (is_focused && persp.interior_blend_01 > 0.5f)
                                  ? 0.0f
                                  : eval_occ(snap.position);
      if (occ_budget > 0) --occ_budget;
    }
    occ_sum += slot.cached_occlusion;

    // Configure directional exhaust emitter, chassis locomotion, and turret emitter
    const float local_interior = is_focused ? persp.interior_blend_01 : 0.0f;
    const float ext_occ =
        (!is_focused && persp.interior_blend_01 > 0.1f)
            ? std::max(slot.cached_occlusion, persp.interior_blend_01 * 0.72f)
            : slot.cached_occlusion;

    // Engine / Exhaust spatial params (exhaust points rearward: -forward)
    spatial::SpatialParams sp_eng{};
    sp_eng.position = slot.voice.exhaust_world_pos();
    sp_eng.forward = snap.forward * -1.0f;
    sp_eng.velocity = snap.velocity;
    sp_eng.ref_distance_m = 7.0f;
    sp_eng.max_distance_m = 450.0f;
    sp_eng.inner_cone_cos = 0.25f;
    sp_eng.outer_cone_cos = -0.65f;
    sp_eng.outer_cone_gain = 0.72f;
    sp_eng.occlusion_01 = ext_occ;
    auto eval_eng = spatial::evaluate_spatial(sp_eng, listener_, sr, cfg_.speed_of_sound_mps);
    eval_eng.total_gain *= slot.cached_fade * (is_focused ? 1.0f : persp.near_detail_scale);
    slot.engine_sp.configure(eval_eng, ext_occ, layout);

    // Locomotion spatial params
    spatial::SpatialParams sp_loc = sp_eng;
    sp_loc.position = snap.position;
    sp_loc.inner_cone_cos = -1.0f;
    auto eval_loc = spatial::evaluate_spatial(sp_loc, listener_, sr, cfg_.speed_of_sound_mps);
    eval_loc.total_gain *= slot.cached_fade * persp.near_detail_scale;
    slot.loco_sp.configure(eval_loc, ext_occ, layout);

    // Turret / Mechanical emitter at turret world position
    spatial::SpatialParams sp_mech = sp_loc;
    sp_mech.position = slot.voice.turret_world_pos();
    auto eval_mech = spatial::evaluate_spatial(sp_mech, listener_, sr, cfg_.speed_of_sound_mps);
    eval_mech.total_gain *= slot.cached_fade * (is_focused ? 1.0f : persp.near_detail_scale);
    slot.mech_sp.configure(eval_mech, ext_occ, layout);
    (void)local_interior;
  }
  ++occlusion_rr_cursor_;

  // 6. Prepare effects spatializers
  effects_.prepare_block(listener_, layout, persp.overview_event_boost, eval_occ);

  // 7. Begin mixer block & render all voices
  mixer_.begin_block(n);

  // 7a. Render physical vehicle voices into Vehicles/{Engines, Locomotion, Mechanical}
  for (auto& slot : vehicle_slots_) {
    if (!slot.voice.active() || slot.cached_fade < 0.001f) continue;
    const bool is_focused = (slot.voice.entity_id() == listener_.focused_entity_id);
    const float local_interior = is_focused ? persp.interior_blend_01 : 0.0f;
    for (uint32_t f = 0; f < n; ++f) {
      const auto ch = slot.voice.render_sample(slot.simplified_lod, local_interior);
      float el = 0.0f, er = 0.0f, ll = 0.0f, lr = 0.0f, ml = 0.0f, mr = 0.0f;
      slot.engine_sp.process_sample(ch.engine, el, er);
      slot.loco_sp.process_sample(ch.locomotion, ll, lr);
      slot.mech_sp.process_sample(ch.mechanical, ml, mr);
      mixer_.add_sample_to_bus(BusId::VehicleEngines, f, el, er);
      mixer_.add_sample_to_bus(BusId::VehicleLocomotion, f, ll, lr);
      mixer_.add_sample_to_bus(BusId::VehicleMechanical, f, ml, mr);
    }
  }

  // 7b. Distant spatially-clustered battlefield ambience (from 10,000-source virtualizer)
  render_distant_clusters_rt(n);

  // 7c. Render environment soundscapes, dynamic weather, gameplay effects, explosions, fires, dialogue
  for (uint32_t f = 0; f < n; ++f) {
    float env_l = 0.0f, env_r = 0.0f, wx_l = 0.0f, wx_r = 0.0f;
    env_audio_.render_sample(persp.wind_exposure_01, persp.exterior_lpf_hz,
                             env_l, env_r, wx_l, wx_r);
    mixer_.add_sample_to_bus(BusId::Environment, f, env_l, env_r);
    mixer_.add_sample_to_bus(BusId::Weather, f, wx_l, wx_r);

    float fx_l = 0.0f, fx_r = 0.0f, exp_l = 0.0f, exp_r = 0.0f, ui_l = 0.0f, ui_r = 0.0f;
    effects_.render_sample(persp.interior_blend_01, fx_l, fx_r, exp_l, exp_r, ui_l, ui_r);
    mixer_.add_sample_to_bus(BusId::GameplayEffects, f, fx_l, fx_r);
    mixer_.add_sample_to_bus(BusId::Explosions, f, exp_l, exp_r);
    mixer_.add_sample_to_bus(BusId::Interface, f, ui_l, ui_r);

    float vox_l = 0.0f, vox_r = 0.0f, rad_l = 0.0f, rad_r = 0.0f;
    dialogue_.render_sample(vox_l, vox_r, rad_l, rad_r);
    mixer_.add_sample_to_bus(BusId::Voices, f, vox_l, vox_r);
    mixer_.add_sample_to_bus(BusId::Radio, f, rad_l, rad_r);
  }

  // 8. Finalize hierarchical mix, FDN reverb, sidechain ducking, compressor, lookahead limiter
  mixer_.finalize_block(out_interleaved_stereo, n);

  // 9. Update oscilloscope ring buffer for Audio Lab visualization
  uint32_t wpos = scope_write_.load(std::memory_order_relaxed);
  for (uint32_t f = 0; f < n; ++f) {
    scope_buf_[wpos] = 0.5f * (out_interleaved_stereo[f * 2] + out_interleaved_stereo[f * 2 + 1]);
    wpos = (wpos + 1) & (kWaveformScopeSize - 1);
  }
  scope_write_.store(wpos, std::memory_order_release);

  // 10. Real-time performance instrumentation
  const auto t1 = std::chrono::steady_clock::now();
  const double elapsed_us =
      std::chrono::duration<double, std::micro>(t1 - t0).count();
  const double budget_us = static_cast<double>(n) / static_cast<double>(cfg_.sample_rate) * 1e6;
  ++blocks_rendered_;
  if (elapsed_us > budget_us) ++deadline_misses_;
  callback_us_ema_ = (blocks_rendered_ == 1) ? elapsed_us : (0.95 * callback_us_ema_ + 0.05 * elapsed_us);
  callback_us_max_ = std::max(callback_us_max_, elapsed_us);

  const auto& vstats = virtualizer_.stats();
  telemetry_.callback_avg_us = callback_us_ema_;
  telemetry_.callback_max_us = callback_us_max_;
  telemetry_.callback_budget_us = budget_us;
  telemetry_.cpu_load_percent = (budget_us > 0.0) ? (callback_us_ema_ / budget_us) * 100.0 : 0.0;
  telemetry_.total_blocks_rendered = blocks_rendered_;
  telemetry_.deadline_misses = deadline_misses_;
  telemetry_.underrun_count = device_.device_underruns();
  telemetry_.events_processed = events_processed_;
  telemetry_.events_dropped = event_queue_.dropped_count();
  telemetry_.logical_sources = vstats.total_logical;
  telemetry_.full_fidelity_voices = vstats.full_fidelity;
  telemetry_.intermediate_voices = vstats.intermediate;
  telemetry_.clustered_ambience_voices = vstats.active_clusters;
  telemetry_.inactive_virtual_sources = vstats.inactive_virtual;
  telemetry_.active_transient_voices = effects_.active_transient_count() + effects_.active_fire_count();
  telemetry_.delayed_events_pending = delay_queue_.pending_count();
  telemetry_.master_peak_l = mixer_.master_peak_l();
  telemetry_.master_peak_r = mixer_.master_peak_r();
  telemetry_.master_rms_l = mixer_.master_rms_l();
  telemetry_.master_rms_r = mixer_.master_rms_r();
  telemetry_.limiter_gain_reduction_db = mixer_.limiter_gr_db();
  telemetry_.current_occlusion_avg = (active_veh > 0) ? (occ_sum / active_veh) : 0.0f;
  telemetry_.active_reverb_t60_sec = mixer_.active_reverb_t60();
  telemetry_.estimated_memory_bytes =
      sizeof(*this) + virtualizer_.estimated_memory_bytes() + resource_cache_.total_memory_bytes();
}

AudioTelemetrySnapshot AudioEngine::telemetry() const noexcept { return telemetry_; }

void AudioEngine::copy_scope_waveform(
    std::array<float, kWaveformScopeSize>& out_mono) const noexcept {
  const uint32_t wpos = scope_write_.load(std::memory_order_acquire);
  for (size_t i = 0; i < kWaveformScopeSize; ++i) {
    out_mono[i] = scope_buf_[(wpos + i) & (kWaveformScopeSize - 1)];
  }
}

dialogue::SubtitleRecord AudioEngine::latest_subtitle() const noexcept {
  return dialogue_.active_subtitle();
}

nlohmann::json AudioEngine::serialize_state_json() const {
  nlohmann::json j;
  j["contract_version"] = kAudioContractVersion;
  j["sim_time_sec"] = sim_time_sec_;
  j["time_scale"] = time_scale_.load();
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

  nlohmann::json buses = nlohmann::json::array();
  for (size_t i = 0; i < kBusCount; ++i) {
    const auto& b = mixer_.bus_config(static_cast<BusId>(i));
    buses.push_back({{"id", i}, {"gain", b.gain_linear}, {"muted", b.muted}});
  }
  j["buses"] = buses;

  nlohmann::json vehs = nlohmann::json::array();
  for (const auto& slot : vehicle_slots_) {
    if (!slot.voice.active()) continue;
    const auto& s = slot.voice.snapshot();
    vehs.push_back({{"entity_id", slot.voice.entity_id()},
                    {"profile_id", slot.voice.profile().profile_id},
                    {"pos", {s.position.x, s.position.y, s.position.z}},
                    {"rpm", s.rpm},
                    {"load_01", s.load_01},
                    {"speed_mps", s.speed_mps},
                    {"gear", s.gear},
                    {"terrain", static_cast<int>(s.terrain)}});
  }
  j["vehicles"] = vehs;
  return j;
}

bool AudioEngine::restore_state_json(const nlohmann::json& j) {
  if (!j.is_object() || j.value("contract_version", 0u) != kAudioContractVersion) return false;
  sim_time_sec_ = j.value("sim_time_sec", 0.0);
  set_time_scale(j.value("time_scale", 1.0f));
  set_soundscape(static_cast<SoundscapeKind>(
      std::clamp(j.value("soundscape", 0), 0, static_cast<int>(SoundscapeKind::Count) - 1)));

  if (j.contains("listener") && j["listener"].is_object()) {
    const auto& l = j["listener"];
    if (l.contains("pos") && l["pos"].size() == 3) {
      listener_.position = {l["pos"][0], l["pos"][1], l["pos"][2]};
    }
    if (l.contains("forward") && l["forward"].size() == 3) {
      listener_.forward = normalize_safe({l["forward"][0], l["forward"][1], l["forward"][2]});
    }
    listener_.perspective = static_cast<CameraPerspective>(
        std::clamp(l.value("perspective", 4), 0, static_cast<int>(CameraPerspective::Count) - 1));
    listener_.focused_entity_id = l.value("focused_entity_id", 0u);
    listener_.hatch_open_01 = l.value("hatch_open_01", 0.0f);
  }

  if (j.contains("weather") && j["weather"].is_object()) {
    const auto& wj = j["weather"];
    environment::WeatherAudioState w{};
    w.wind_speed_mps = wj.value("wind_speed_mps", 4.5f);
    w.rain_intensity_01 = wj.value("rain_intensity_01", 0.0f);
    w.thunder_activity_01 = wj.value("thunder_activity_01", 0.0f);
    w.wetness_01 = wj.value("wetness_01", 0.1f);
    w.time_of_day_hours = wj.value("time_of_day_hours", 14.0f);
    w.temperature_c = wj.value("temperature_c", 18.0f);
    w.sheltered_01 = wj.value("sheltered_01", 0.0f);
    w.rain_surface = static_cast<RainSurface>(std::clamp(wj.value("rain_surface", 2), 0, 5));
    env_audio_.set_weather(w);
  }

  if (j.contains("buses") && j["buses"].is_array()) {
    for (const auto& b : j["buses"]) {
      const size_t id = b.value("id", size_t{999});
      if (id < kBusCount) {
        mixer_.set_bus_gain(static_cast<BusId>(id), b.value("gain", 1.0f));
        mixer_.set_bus_mute(static_cast<BusId>(id), b.value("muted", false));
      }
    }
  }

  for (auto& slot : vehicle_slots_) slot.voice.set_active(false);
  virtualizer_.clear();
  if (j.contains("vehicles") && j["vehicles"].is_array()) {
    for (const auto& vj : j["vehicles"]) {
      const uint32_t eid = vj.value("entity_id", 0u);
      const std::string pid = vj.value("profile_id", std::string("medium_tracked_v8"));
      auto* v = allocate_vehicle_voice(eid, pid.c_str());
      if (v) {
        auto s = v->snapshot();
        if (vj.contains("pos") && vj["pos"].size() == 3) {
          s.position = {vj["pos"][0], vj["pos"][1], vj["pos"][2]};
        }
        s.rpm = vj.value("rpm", v->profile().idle_rpm);
        s.load_01 = vj.value("load_01", 0.1f);
        s.speed_mps = vj.value("speed_mps", 0.0f);
        s.gear = vj.value("gear", 1);
        s.terrain = static_cast<TerrainSurface>(
            std::clamp(vj.value("terrain", 0), 0, static_cast<int>(kTerrainSurfaceCount) - 1));
        v->set_snapshot(s);
      }
    }
  }
  return true;
}

}  // namespace iae
