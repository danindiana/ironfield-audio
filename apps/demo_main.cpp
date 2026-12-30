#include "core/audio_engine.hpp"
#include "streaming/wav_io.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

void drive_synthetic_scenario(iae::AudioEngine& engine, double t, double dt, uint64_t& seq,
                              bool& fired_discharge, bool& fired_explosion, bool& ignited_fire,
                              bool& extinguished_fire, bool& collapsed_bldg,
                              bool& spoke_radio) {
  auto next_ev = [&](iae::AudioEventType type, uint32_t eid) {
    iae::AudioEvent ev{};
    ev.sequence_id = ++seq;
    ev.sim_time_sec = t;
    ev.type = type;
    ev.entity_id = eid;
    return ev;
  };

  // Vehicle 1: Heavy V12 Tracked Tank driving along +X, crossing Asphalt -> Gravel -> Mud -> ShallowWater
  const float x1 = -18.0f + static_cast<float>(t) * 6.5f;
  const float v1_speed = (t < 1.5) ? 0.0f : ((t < 11.5) ? 6.5f : 0.0f);
  const float v1_rpm = 560.0f + (v1_speed / 8.0f) * 1450.0f + 160.0f * std::sin(static_cast<float>(t) * 1.4f);
  const float v1_load = (v1_speed > 0.1f) ? (0.45f + 0.40f * std::fabs(std::sin(static_cast<float>(t)))) : 0.12f;

  {
    auto ev = next_ev(iae::AudioEventType::EngineStateUpdated, 1);
    ev.f0 = v1_rpm;
    ev.f3 = v1_load;
    ev.f4 = (v1_speed > 0.1f) ? 0.72f : 0.0f;
    ev.f5 = (t > 9.0) ? 0.35f : 0.0f;  // Engine takes light damage late in demo
    ev.f6 = 0.45f;
    engine.push_event(ev);

    auto mv = next_ev(iae::AudioEventType::VehicleMotionUpdated, 1);
    mv.position = {x1, 0.0f, 0.0f};
    mv.velocity = {v1_speed, 0.0f, 0.0f};
    mv.forward = {1.0f, 0.0f, 0.0f};
    mv.f0 = v1_speed;
    mv.f1 = v1_speed * 1.05f;
    mv.f2 = v1_speed * 0.95f;
    mv.f3 = (t > 11.2 && t < 11.7) ? 0.85f : 0.0f;
    mv.f4 = (t > 5.0 && t < 7.0) ? 0.45f : 0.05f;
    mv.f6 = (t > 7.0) ? 0.65f : 0.1f;
    engine.push_event(mv);

    // Terrain transitions across surfaces
    iae::TerrainSurface surf = iae::TerrainSurface::Asphalt;
    if (t > 3.0 && t <= 5.5) surf = iae::TerrainSurface::Gravel;
    else if (t > 5.5 && t <= 8.0) surf = iae::TerrainSurface::Mud;
    else if (t > 8.0 && t <= 10.0) surf = iae::TerrainSurface::ShallowWater;
    else if (t > 10.0) surf = iae::TerrainSurface::Cobblestone;
    auto tv = next_ev(iae::AudioEventType::TerrainMaterialChanged, 1);
    tv.i0 = static_cast<int32_t>(surf);
    tv.f4 = (t > 7.0) ? 0.7f : 0.15f;
    engine.push_event(tv);

    // Independent turret rotation during t=[0.5, 2.5] (while stationary!) and t=[5.0, 7.5]
    if ((t > 0.5 && t < 2.5) || (t > 5.0 && t < 7.5)) {
      auto art = next_ev(iae::AudioEventType::ArticulationStarted, 1);
      art.i0 = static_cast<int32_t>(iae::ArticulationKind::TurretSlew);
      art.f2 = 0.85f;
      engine.push_event(art);
    } else {
      auto art = next_ev(iae::AudioEventType::ArticulationStopped, 1);
      art.i0 = static_cast<int32_t>(iae::ArticulationKind::TurretSlew);
      engine.push_event(art);
    }
  }

  // Vehicle 2: Medium V8 Tracked Tank passing laterally on left flank
  {
    const float z2 = -16.0f + static_cast<float>(t) * 2.2f;
    auto ev = next_ev(iae::AudioEventType::EngineStateUpdated, 2);
    ev.f0 = 1550.0f;
    ev.f3 = 0.55f;
    ev.f4 = 0.6f;
    engine.push_event(ev);

    auto mv = next_ev(iae::AudioEventType::VehicleMotionUpdated, 2);
    mv.position = {x1 + 14.0f, 0.0f, z2};
    mv.velocity = {4.0f, 0.0f, 2.2f};
    mv.forward = iae::normalize_safe({4.0f, 0.0f, 2.2f});
    mv.f0 = 4.5f;
    mv.f1 = 4.5f;
    mv.f2 = 4.5f;
    engine.push_event(mv);
  }

  // Vehicle 3: Fast Wheeled 6-Cyl Recon Car doing a high-speed Doppler pass on right flank
  {
    const float x3 = 85.0f - static_cast<float>(t) * 16.0f;
    auto ev = next_ev(iae::AudioEventType::EngineStateUpdated, 3);
    ev.f0 = 2650.0f;
    ev.f3 = 0.72f;
    ev.f4 = 0.82f;
    engine.push_event(ev);

    auto mv = next_ev(iae::AudioEventType::VehicleMotionUpdated, 3);
    mv.position = {x3, 0.0f, 14.0f};
    mv.velocity = {-16.0f, 0.0f, 0.0f};
    mv.forward = {-1.0f, 0.0f, 0.0f};
    mv.f0 = 16.0f;
    mv.f1 = 16.0f;
    mv.f2 = 16.0f;
    engine.push_event(mv);
  }

  // Camera perspective progression (smooth crossfades, never restarting loops!)
  {
    auto lv = next_ev(iae::AudioEventType::ListenerChanged, 1);
    if (t < 3.0) {
      lv.i0 = static_cast<int32_t>(iae::CameraPerspective::ThirdPersonChase);
      lv.position = {x1 - 11.0f, 4.2f, 3.0f};
      lv.forward = iae::normalize_safe({11.0f, -2.5f, -3.0f});
    } else if (t < 6.0) {
      // Orbit around vehicle 1 (tests directional exhaust rear vs front)
      const float ang = static_cast<float>((t - 3.0) * 2.0);
      lv.i0 = static_cast<int32_t>(iae::CameraPerspective::ExternalOrbit);
      lv.position = {x1 + std::cos(ang) * 9.5f, 3.0f, std::sin(ang) * 9.5f};
      lv.forward = iae::normalize_safe({-std::cos(ang), -0.2f, -std::sin(ang)});
    } else if (t < 9.0) {
      lv.i0 = static_cast<int32_t>(iae::CameraPerspective::FirstPersonDriver);
      lv.position = {x1 + 1.5f, 1.8f, 0.0f};
      lv.forward = {1.0f, 0.0f, 0.0f};
    } else if (t < 11.2) {
      lv.i0 = static_cast<int32_t>(iae::CameraPerspective::Commander);
      lv.position = {x1, 2.9f, 0.0f};
      lv.forward = {1.0f, 0.0f, 0.0f};
      lv.f0 = 0.85f;  // Open hatch exposure
    } else {
      lv.i0 = static_cast<int32_t>(iae::CameraPerspective::TacticalOverhead);
      lv.position = {x1, 48.0f, 22.0f};
      lv.forward = iae::normalize_safe({0.0f, -48.0f, -22.0f});
    }
    lv.up = {0.0f, 1.0f, 0.0f};
    lv.velocity = {v1_speed, 0.0f, 0.0f};
    engine.push_event(lv);
  }

  // Dynamic weather sweep (calm -> rain on vehicle metal -> thunder)
  {
    auto wv = next_ev(iae::AudioEventType::WeatherStateChanged, 0);
    wv.f0 = 4.5f + static_cast<float>(t) * 0.9f;
    wv.f2 = (t > 6.0) ? iae::clampf(static_cast<float>((t - 6.0) / 3.0), 0.0f, 0.85f) : 0.0f;
    wv.f3 = (t > 8.5) ? 0.6f : 0.0f;
    wv.f4 = wv.f2;
    wv.f5 = 15.0f;
    wv.f6 = 14.0f;
    wv.i0 = static_cast<int32_t>(iae::RainSurface::VehicleMetal);
    engine.push_event(wv);
  }

  // Scripted gameplay events
  if (!fired_discharge && t >= 4.2) {
    fired_discharge = true;
    auto ev = next_ev(iae::AudioEventType::GameplayDischarge, 1);
    ev.position = {x1 + 3.0f, 2.2f, 0.0f};
    ev.forward = {1.0f, 0.0f, 0.0f};
    ev.i0 = 3;
    ev.f0 = 1.0f;
    engine.push_event(ev);

    auto imp = next_ev(iae::AudioEventType::GameplayImpact, 99);
    imp.position = {x1 + 42.0f, 2.0f, 4.0f};
    imp.i0 = static_cast<int32_t>(iae::ImpactSurface::Metallic);
    imp.f0 = 1.0f;
    engine.push_event(imp);
  }

  if (!fired_explosion && t >= 7.2) {
    fired_explosion = true;
    auto ex = next_ev(iae::AudioEventType::ExplosionVisualCreated, 200);
    ex.position = {x1 + 58.0f, 1.5f, -12.0f};  // ~60 m away -> ~175 ms propagation delay
    ex.i0 = static_cast<int32_t>(iae::ExplosionYield::Large);
    ex.f0 = 1.15f;
    engine.push_event(ex);
  }

  if (!collapsed_bldg && t >= 8.2) {
    collapsed_bldg = true;
    auto b = next_ev(iae::AudioEventType::BuildingStateChanged, 500);
    b.position = {x1 + 25.0f, 4.0f, 8.0f};
    b.half_extents = {6.0f, 5.0f, 6.0f};
    b.f0 = 0.1f;
    b.flags = 1;  // collapsed
    engine.push_event(b);
  }

  if (!ignited_fire && t >= 8.6) {
    ignited_fire = true;
    auto f = next_ev(iae::AudioEventType::VehicleIgnited, 2);
    f.position = {x1 + 14.0f, 1.5f, 4.0f};
    f.i0 = static_cast<int32_t>(iae::FireKind::BurningVehicle);
    f.f0 = 0.9f;
    engine.push_event(f);
  }

  if (!spoke_radio && t >= 9.4) {
    spoke_radio = true;
    auto dl = next_ev(iae::AudioEventType::DialogueRequested, 1);
    dl.i0 = 2;
    dl.i1 = static_cast<int32_t>(iae::dialogue::FactionLanguage::VanguardEn);
    dl.flags = 3;  // radio + interrupt lower
    iae::set_event_profile(dl, "Commander-1");
    iae::set_event_tag(dl, "engine_warn");
    engine.push_event(dl);
  }

  if (!extinguished_fire && t >= 12.2) {
    extinguished_fire = true;
    auto f = next_ev(iae::AudioEventType::VehicleFireExtinguished, 2);
    engine.push_event(f);
  }
  (void)dt;
}

}  // namespace

int main(int argc, char** argv) {
  std::string offline_wav = "reports/demo_mix.wav";
  bool live_mode = false;
  double duration_sec = 14.0;
  uint32_t extra_virtual_sources = 120;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--offline-wav" && i + 1 < argc) {
      offline_wav = argv[++i];
      live_mode = false;
    } else if (a == "--live") {
      live_mode = true;
    } else if (a == "--duration" && i + 1 < argc) {
      duration_sec = std::stod(argv[++i]);
    } else if (a == "--virtual-sources" && i + 1 < argc) {
      extra_virtual_sources = static_cast<uint32_t>(std::stoul(argv[++i]));
    }
  }

  iae::AudioEngine engine;
  iae::EngineConfig cfg{};
  cfg.sample_rate = 48000;
  cfg.block_frames = 256;
  cfg.backend = live_mode ? iae::core::DeviceBackend::AutoLinux : iae::core::DeviceBackend::Offline;
  cfg.enable_propagation_delay = true;
  cfg.profiles_dir = "profiles";

  std::string err;
  if (!engine.initialize(cfg, &err)) {
    std::cerr << "Failed to initialize IAE: " << err << "\n";
    return 1;
  }

  std::cout << "IAE Demo initialized (backend=" << engine.device().active_driver_name()
            << ", sr=" << cfg.sample_rate << " Hz, block=" << cfg.block_frames << ")\n";

  // Spawn 3 distinct vehicle archetypes + building occluder + background virtualized sources
  uint64_t seq = 0;
  auto spawn = [&](uint32_t eid, const char* prof, iae::Vec3 pos) {
    iae::AudioEvent ev{};
    ev.sequence_id = ++seq;
    ev.type = iae::AudioEventType::EntitySpawned;
    ev.entity_id = eid;
    ev.position = pos;
    ev.forward = {1.0f, 0.0f, 0.0f};
    ev.flags = 1;  // engine running
    iae::set_event_profile(ev, prof);
    engine.push_event(ev);

    iae::AudioEvent st = ev;
    st.sequence_id = ++seq;
    st.type = iae::AudioEventType::EngineStarted;
    engine.push_event(st);
  };
  spawn(1, "heavy_tracked_v12", {-18.0f, 0.0f, 0.0f});
  spawn(2, "medium_tracked_v8", {-4.0f, 0.0f, -16.0f});
  spawn(3, "wheeled_recon_6cyl", {85.0f, 0.0f, 14.0f});

  // Register distant virtualized battlefield vehicles & building occluder via lock-free events (TSan-clean!)
  for (uint32_t k = 0; k < extra_virtual_sources; ++k) {
    iae::AudioEvent ev{};
    ev.sequence_id = ++seq;
    ev.type = iae::AudioEventType::EntitySpawned;
    ev.entity_id = 1000 + k;
    const float ang = static_cast<float>(k) * 0.6180339f * iae::kTwoPi;
    const float rad = 180.0f + static_cast<float>(k % 45) * 11.0f;
    ev.position = {std::cos(ang) * rad, 0.0f, std::sin(ang) * rad};
    ev.forward = {1.0f, 0.0f, 0.0f};
    ev.flags = 1;
    iae::set_event_profile(ev, "medium_tracked_v8");
    engine.push_event(ev);
  }

  // Register an acoustic occluder building via lock-free event
  {
    iae::AudioEvent b{};
    b.sequence_id = ++seq;
    b.type = iae::AudioEventType::BuildingStateChanged;
    b.entity_id = 500;
    b.position = {32.0f, 4.0f, 8.0f};
    b.half_extents = {6.0f, 5.0f, 6.0f};
    b.f0 = 1.0f;
    b.flags = 0;
    engine.push_event(b);
  }

  bool fired_discharge = false, fired_explosion = false, ignited_fire = false;
  bool extinguished_fire = false, collapsed_bldg = false, spoke_radio = false;

  if (live_mode) {
    const auto start = std::chrono::steady_clock::now();
    double t = 0.0;
    while (t < duration_sec) {
      drive_synthetic_scenario(engine, t, 0.02, seq, fired_discharge, fired_explosion,
                               ignited_fire, extinguished_fire, collapsed_bldg, spoke_radio);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }
  } else {
    const uint32_t total_frames = static_cast<uint32_t>(duration_sec * cfg.sample_rate);
    iae::streaming::WavData out_wav{};
    out_wav.sample_rate = cfg.sample_rate;
    out_wav.channels = 2;
    out_wav.samples.resize(static_cast<size_t>(total_frames) * 2);

    uint32_t done = 0;
    double sim_t = 0.0;
    double next_ctrl_t = 0.0;
    while (done < total_frames) {
      const uint32_t blk = std::min(cfg.block_frames, total_frames - done);
      if (sim_t >= next_ctrl_t) {
        drive_synthetic_scenario(engine, sim_t, 0.02, seq, fired_discharge, fired_explosion,
                                 ignited_fire, extinguished_fire, collapsed_bldg, spoke_radio);
        next_ctrl_t += 0.02;
      }
      engine.render_offline_block(out_wav.samples.data() + static_cast<size_t>(done) * 2, blk);
      done += blk;
      sim_t = static_cast<double>(done) / cfg.sample_rate;
    }

    if (!iae::streaming::write_wav_file(offline_wav, out_wav, false, &err)) {
      std::cerr << "Failed to write WAV: " << err << "\n";
      return 1;
    }

    // Measure actual peak & RMS of the rendered demo WAV
    float peak = 0.0f;
    double sq = 0.0;
    for (float s : out_wav.samples) {
      peak = std::max(peak, std::fabs(s));
      sq += static_cast<double>(s) * s;
    }
    const float rms = static_cast<float>(std::sqrt(sq / std::max<size_t>(1, out_wav.samples.size())));
    std::cout << "Offline WAV exported: " << offline_wav << " (" << duration_sec << " s, "
              << "peak=" << std::fixed << std::setprecision(2) << iae::linear_to_db(peak)
              << " dBFS, rms=" << iae::linear_to_db(rms) << " dBFS, clipped="
              << (peak > 0.999f ? "YES" : "NO") << ")\n";
  }

  const auto tel = engine.telemetry();
  std::cout << "Telemetry: blocks=" << tel.total_blocks_rendered
            << " avg_cb=" << std::fixed << std::setprecision(1) << tel.callback_avg_us << " us"
            << " max_cb=" << tel.callback_max_us << " us"
            << " budget=" << tel.callback_budget_us << " us"
            << " cpu=" << std::setprecision(2) << tel.cpu_load_percent << "%"
            << " misses=" << tel.deadline_misses
            << " logical=" << tel.logical_sources
            << " full=" << tel.full_fidelity_voices
            << " inter=" << tel.intermediate_voices
            << " clusters=" << tel.clustered_ambience_voices
            << " events=" << tel.events_processed << "\n";

  engine.shutdown();
  return 0;
}
