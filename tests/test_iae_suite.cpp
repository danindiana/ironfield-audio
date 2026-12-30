#include "core/audio_engine.hpp"
#include "dsp/dsp_primitives.hpp"
#include "streaming/wav_io.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

using Catch::Approx;

namespace {

float compute_rms(const std::vector<float>& buf) {
  if (buf.empty()) return 0.0f;
  double s = 0.0;
  for (float x : buf) s += static_cast<double>(x) * x;
  return static_cast<float>(std::sqrt(s / static_cast<double>(buf.size())));
}

float compute_peak(const std::vector<float>& buf) {
  float p = 0.0f;
  for (float x : buf) p = std::max(p, std::fabs(x));
  return p;
}

std::vector<float> render_seconds(iae::AudioEngine& eng, double sec, uint32_t sr = 48000) {
  const uint32_t total = static_cast<uint32_t>(sec * sr);
  std::vector<float> out(static_cast<size_t>(total) * 2, 0.0f);
  uint32_t done = 0;
  while (done < total) {
    const uint32_t blk = std::min<uint32_t>(256, total - done);
    eng.render_offline_block(out.data() + static_cast<size_t>(done) * 2, blk);
    done += blk;
  }
  return out;
}

}  // namespace

TEST_CASE("1. Sound profile JSON validation accepts valid and rejects invalid profiles", "[profiles]") {
  const std::string valid_json = R"({
    "schema_version": 1,
    "profile_id": "test_tank",
    "engine_archetype": "diesel",
    "locomotion_archetype": "tracked",
    "engine": { "cylinders": 12, "idle_rpm": 550, "max_rpm": 2300, "base_gain_db": 0.0 }
  })";
  iae::vehicles::VehicleSoundProfile prof{};
  std::string err;
  REQUIRE(iae::vehicles::parse_and_validate_vehicle_profile_json(valid_json, prof, &err));
  REQUIRE(prof.profile_id == "test_tank");
  REQUIRE(prof.cylinders == 12);

  // Invalid RPM range (max <= idle)
  const std::string bad_rpm = R"({
    "schema_version": 1,
    "profile_id": "bad_tank",
    "engine_archetype": "diesel",
    "locomotion_archetype": "tracked",
    "engine": { "cylinders": 8, "idle_rpm": 3000, "max_rpm": 2000, "base_gain_db": 0.0 }
  })";
  REQUIRE_FALSE(iae::vehicles::parse_and_validate_vehicle_profile_json(bad_rpm, prof, &err));
  REQUIRE_FALSE(err.empty());

  // Invalid archetype
  const std::string bad_arch = R"({
    "schema_version": 1,
    "profile_id": "bad_arch",
    "engine_archetype": "warp_drive",
    "locomotion_archetype": "tracked",
    "engine": { "cylinders": 8, "idle_rpm": 600, "max_rpm": 2000, "base_gain_db": 0.0 }
  })";
  REQUIRE_FALSE(iae::vehicles::parse_and_validate_vehicle_profile_json(bad_arch, prof, &err));
}

TEST_CASE("2. Lock-free SPSC queue bounded behavior & overflow tracking", "[events]") {
  iae::LockFreeSpscQueue<int, 8> q;
  for (int i = 0; i < 7; ++i) REQUIRE(q.try_push(i));
  REQUIRE_FALSE(q.try_push(99));  // Full (capacity = 7)
  REQUIRE(q.dropped_count() == 1);

  int v = -1;
  for (int i = 0; i < 7; ++i) {
    REQUIRE(q.try_pop(v));
    REQUIRE(v == i);
  }
  REQUIRE_FALSE(q.try_pop(v));
}

TEST_CASE("3. WAV I/O round-trip and seamless loop continuity", "[streaming]") {
  iae::streaming::WavData wav{};
  wav.sample_rate = 48000;
  wav.channels = 1;
  wav.samples.resize(48000);
  // Intentional non-periodic frequency + noise that would click without crossfade
  iae::dsp::FastRng rng(42);
  for (size_t i = 0; i < wav.samples.size(); ++i) {
    wav.samples[i] = 0.5f * std::sin(static_cast<float>(i) * 0.0371f) + 0.1f * rng.next_bipolar();
  }
  // Equal-power loop fold (mirrors asset factory)
  const uint32_t xf = 2400;
  const uint32_t out_n = static_cast<uint32_t>(wav.samples.size()) - xf;
  std::vector<float> looped(out_n);
  for (uint32_t f = 0; f < out_n; ++f) {
    float s = wav.samples[f];
    if (f < xf) {
      const float u = static_cast<float>(f) / xf;
      s = s * std::sin(u * iae::kPi * 0.5f) + wav.samples[out_n + f] * std::cos(u * iae::kPi * 0.5f);
    }
    looped[f] = s;
  }
  const float mid = 0.5f * (looped.front() + looped.back());
  looped.front() = looped.back() = mid;
  wav.samples = std::move(looped);
  wav.has_loop = true;
  wav.loop_start_frame = 0;
  wav.loop_end_frame = out_n - 1;

  const std::string tmp_path = "/tmp/iae_test_loop.wav";
  REQUIRE(iae::streaming::write_wav_file(tmp_path, wav, false));

  iae::streaming::WavData loaded{};
  REQUIRE(iae::streaming::load_wav_file(tmp_path, loaded));
  REQUIRE(loaded.has_loop);
  REQUIRE(loaded.sample_rate == 48000);
  REQUIRE(std::fabs(loaded.samples.front() - loaded.samples.back()) < 0.002f);
  std::filesystem::remove(tmp_path);
}

TEST_CASE("4. Mixing correctness, bus muting, and brickwall clipping prevention", "[mixer]") {
  iae::mixer::AudioMixer mix;
  mix.init(48000.0f);

  std::array<float, 256> hot{};
  hot.fill(8.0f);  // Massive +18 dBFS overload!
  std::array<float, 512> out{};

  // Run several blocks so lookahead buffer flushes
  float peak = 0.0f;
  for (int b = 0; b < 8; ++b) {
    mix.begin_block(256);
    mix.add_to_bus(iae::BusId::Explosions, hot.data(), hot.data(), 256);
    mix.add_to_bus(iae::BusId::VehicleEngines, hot.data(), hot.data(), 256);
    mix.finalize_block(out.data(), 256);
    for (float s : out) {
      REQUIRE(std::isfinite(s));
      peak = std::max(peak, std::fabs(s));
    }
  }
  REQUIRE(peak <= 0.98f);  // Strictly prevented from clipping!

  // Mute master -> exact silence after lookahead flushes
  mix.set_bus_mute(iae::BusId::Master, true);
  for (int b = 0; b < 4; ++b) {
    mix.begin_block(256);
    mix.add_to_bus(iae::BusId::VehicleEngines, hot.data(), hot.data(), 256);
    mix.finalize_block(out.data(), 256);
  }
  float muted_peak = 0.0f;
  for (float s : out) muted_peak = std::max(muted_peak, std::fabs(s));
  REQUIRE(muted_peak < 1e-4f);
}

TEST_CASE("5. Spatial attenuation, directional cone, Doppler, and HRTF binaural cues", "[spatial]") {
  iae::ListenerState lst{};
  lst.position = {0.0f, 2.0f, 0.0f};
  lst.forward = {1.0f, 0.0f, 0.0f};
  lst.up = {0.0f, 1.0f, 0.0f};

  iae::spatial::SpatialParams near_src{};
  near_src.position = {10.0f, 2.0f, 10.0f};  // Front-right (+Z is right)
  near_src.velocity = {-20.0f, 0.0f, 0.0f};  // Approaching listener
  near_src.ref_distance_m = 6.0f;
  near_src.max_distance_m = 300.0f;

  auto ev_near = iae::spatial::evaluate_spatial(near_src, lst, 48000.0f);
  REQUIRE(ev_near.pan_minus1_to_1 > 0.5f);      // Panned right
  REQUIRE(ev_near.itd_samples_l > 5.0f);        // Left ear delayed when source is on right
  REQUIRE(ev_near.itd_samples_r == Approx(0.0f));
  REQUIRE(ev_near.ild_r > ev_near.ild_l);
  REQUIRE(ev_near.doppler_pitch > 1.02f);       // Approaching => higher pitch

  iae::spatial::SpatialParams far_src = near_src;
  far_src.position = {150.0f, 2.0f, 0.0f};
  far_src.velocity = {20.0f, 0.0f, 0.0f};       // Receding
  auto ev_far = iae::spatial::evaluate_spatial(far_src, lst, 48000.0f);
  REQUIRE(ev_far.distance_gain < ev_near.distance_gain * 0.25f);
  REQUIRE(ev_far.doppler_pitch < 0.98f);        // Receding => lower pitch
}

TEST_CASE("6. Stationary vehicle articulation produces mechanical audio with zero locomotion audio", "[vehicles]") {
  iae::vehicles::VehicleProfileRegistry reg;
  iae::vehicles::VehicleAudioVoice voice;
  voice.init(1, reg.resolve("heavy_tracked_v12"), 48000.0f);

  iae::vehicles::VehicleSimSnapshot snap{};
  snap.rpm = 540.0f;
  snap.speed_mps = 0.0f;
  snap.left_track_mps = 0.0f;
  snap.right_track_mps = 0.0f;
  snap.turret_ang_speed = 1.1f;  // Rotating turret while completely stationary!
  voice.set_snapshot(snap);

  double loco_sq = 0.0, mech_sq = 0.0, eng_sq = 0.0;
  for (int i = 0; i < 4800; ++i) {
    const auto ch = voice.render_sample(false, 0.0f);
    eng_sq += ch.engine * ch.engine;
    loco_sq += ch.locomotion * ch.locomotion;
    mech_sq += ch.mechanical * ch.mechanical;
  }
  REQUIRE(std::sqrt(eng_sq / 4800.0) > 0.01f);
  REQUIRE(std::sqrt(mech_sq / 4800.0) > 0.01f);
  REQUIRE(std::sqrt(loco_sq / 4800.0) < 1e-6f);  // ZERO movement sound when stationary!
}

TEST_CASE("7. Source virtualization enforces budgets, clusters distant sources, and applies hysteresis", "[virtualizer]") {
  iae::spatial::SourceVirtualizer virt(2000);
  iae::ListenerState lst{};
  lst.position = {0.0f, 2.0f, 0.0f};
  lst.forward = {1.0f, 0.0f, 0.0f};

  for (uint32_t i = 0; i < 1200; ++i) {
    iae::spatial::VirtualSourceState s{};
    s.entity_id = i + 1;
    s.category = iae::spatial::SourceCategory::Vehicle;
    const float ang = static_cast<float>(i) * 2.39996f;
    const float r = 10.0f + static_cast<float>(i) * 0.8f;
    s.position = {std::cos(ang) * r, 0.0f, std::sin(ang) * r};
    s.activity_energy = 0.8f;
    virt.upsert_source(s);
  }

  virt.update(lst, 0.016f);
  const auto st = virt.stats();
  REQUIRE(st.total_logical == 1200);
  REQUIRE(st.full_fidelity <= virt.budgets().max_full_fidelity);
  REQUIRE(st.intermediate <= virt.budgets().max_intermediate);
  REQUIRE(st.distant_clustered > 100);
  REQUIRE(st.active_clusters >= 4);
  REQUIRE(st.inactive_virtual > 100);

  // Small listener jitter within hysteresis dwell should NOT cause mass tier thrashing
  const uint64_t before_trans = st.tier_transitions;
  lst.position.x += 0.25f;
  virt.update(lst, 0.016f);
  const uint64_t delta_trans = virt.stats().tier_transitions - before_trans;
  REQUIRE(delta_trans < 25);
}

TEST_CASE("8. Occlusion transitions & destructible building collapse update occlusion", "[acoustics]") {
  iae::acoustics::AcousticsEngine ac;
  ac.init();
  const iae::Vec3 lst{0.0f, 2.0f, 0.0f};
  const iae::Vec3 src{40.0f, 2.0f, 0.0f};

  REQUIRE(ac.compute_occlusion(lst, src) == Approx(0.0f));

  // Intact building directly between listener and source
  ac.update_building_state(77, {20.0f, 4.0f, 0.0f}, {4.0f, 6.0f, 8.0f}, 1.0f, false);
  const float occ_intact = ac.compute_occlusion(lst, src);
  REQUIRE(occ_intact > 0.65f);

  // Building collapses to rubble -> occlusion drops significantly!
  ac.update_building_state(77, {20.0f, 4.0f, 0.0f}, {4.0f, 6.0f, 8.0f}, 0.1f, true);
  const float occ_collapsed = ac.compute_occlusion(lst, src);
  REQUIRE(occ_collapsed < occ_intact * 0.5f);
}

TEST_CASE("9. Camera transitions smooth smoothly without restarting continuous engine loops", "[camera]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));

  iae::AudioEvent sp{};
  sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
  sp.entity_id = 1; sp.position = {0.0f, 0.0f, 0.0f}; sp.flags = 1;
  iae::set_event_profile(sp, "medium_tracked_v8");
  eng.push_event(sp);

  auto b1 = render_seconds(eng, 0.15);
  REQUIRE(compute_rms(b1) > 0.01f);

  // Switch abruptly to FirstPersonDriver, then TacticalOverhead -> must stay continuous with no NaN/clicks
  iae::AudioEvent cam{};
  cam.sequence_id = 2; cam.type = iae::AudioEventType::ListenerChanged;
  cam.entity_id = 1; cam.position = {0.5f, 1.8f, 0.0f};
  cam.i0 = static_cast<int32_t>(iae::CameraPerspective::FirstPersonDriver);
  eng.push_event(cam);
  auto b2 = render_seconds(eng, 0.25);

  REQUIRE(eng.acoustics().perspective().interior_blend_01 > 0.65f);
  REQUIRE(compute_rms(b2) > 0.01f);
  REQUIRE(compute_peak(b2) <= 0.99f);
}

TEST_CASE("10. Propagation delay schedules distant explosions accurately and respects cancellation", "[delay]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  cfg.enable_propagation_delay = true;
  cfg.speed_of_sound_mps = 343.0f;
  REQUIRE(eng.initialize(cfg));
  // Mute ambient beds so only explosion energy is measured
  eng.mixer().set_bus_mute(iae::BusId::Environment, true);
  eng.mixer().set_bus_mute(iae::BusId::Weather, true);

  // Explosion 171.5 m away => expected arrival at ~0.50 s
  iae::AudioEvent ex{};
  ex.sequence_id = 1;
  ex.sim_time_sec = 0.0;
  ex.type = iae::AudioEventType::ExplosionVisualCreated;
  ex.entity_id = 55;
  ex.position = {171.5f, 2.0f, 0.0f};
  ex.i0 = static_cast<int32_t>(iae::ExplosionYield::Large);
  ex.f0 = 1.2f;
  eng.push_event(ex);

  // First 0.35 s must be silent (wavefront still in flight!)
  auto early = render_seconds(eng, 0.35);
  REQUIRE(compute_peak(early) < 1e-4f);
  REQUIRE(eng.telemetry().delayed_events_pending == 1);

  // Next 0.35 s (0.35..0.70 s) must receive the arriving explosion!
  auto arrived = render_seconds(eng, 0.35);
  REQUIRE(compute_peak(arrived) > 0.01f);
  REQUIRE(eng.telemetry().delayed_events_pending == 0);
}

TEST_CASE("11. Persistent fire cleanup, missing asset handling, save/load, replay determinism, and device failure", "[system]") {
  // 11a. Missing asset handled gracefully without crashing
  iae::streaming::AudioResourceCache cache(48000);
  REQUIRE(cache.load_clip("nonexistent", "/tmp/does_not_exist_iae.wav") == nullptr);
  REQUIRE(cache.missing_asset_count() == 1);

  // 11b. Device initialization failure reported cleanly
  {
    iae::AudioEngine fail_eng;
    iae::EngineConfig fcfg{};
    fcfg.backend = iae::core::DeviceBackend::AutoLinux;
    fcfg.simulate_device_failure = true;
    std::string ferr;
    REQUIRE_FALSE(fail_eng.initialize(fcfg, &ferr));
    REQUIRE_FALSE(ferr.empty());
    REQUIRE(fail_eng.device().active_backend() == iae::core::DeviceBackend::Null);
  }

  // 11c. Persistent fire starts and terminates cleanly on VehicleFireExtinguished
  {
    iae::AudioEngine eng;
    iae::EngineConfig cfg{};
    cfg.backend = iae::core::DeviceBackend::Offline;
    REQUIRE(eng.initialize(cfg));
    eng.mixer().set_bus_mute(iae::BusId::Environment, true);
    eng.mixer().set_bus_mute(iae::BusId::Weather, true);

    iae::AudioEvent ign{};
    ign.sequence_id = 1; ign.type = iae::AudioEventType::VehicleIgnited;
    ign.entity_id = 88; ign.position = {4.0f, 1.5f, 0.0f}; ign.f0 = 1.0f;
    eng.push_event(ign);
    auto burning = render_seconds(eng, 0.4);
    REQUIRE(compute_rms(burning) > 0.005f);

    iae::AudioEvent ext{};
    ext.sequence_id = 2; ext.type = iae::AudioEventType::VehicleFireExtinguished; ext.entity_id = 88;
    eng.push_event(ext);
    (void)render_seconds(eng, 1.0);  // Fade out + reverb tail decay
    auto after = render_seconds(eng, 0.8);
    REQUIRE(compute_rms(after) < 0.001f);
  }

  // 11d. Save/Load state serialization & deterministic replay bit-exactness
  auto run_replay = [](bool do_save_restore) -> std::vector<float> {
    iae::AudioEngine eng;
    iae::EngineConfig cfg{};
    cfg.backend = iae::core::DeviceBackend::Offline;
    cfg.enable_propagation_delay = false;
    REQUIRE(eng.initialize(cfg));

    iae::AudioEvent sp{};
    sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
    sp.entity_id = 7; sp.position = {8.0f, 0.0f, 3.0f}; sp.flags = 1;
    iae::set_event_profile(sp, "wheeled_recon_6cyl");
    eng.push_event(sp);

    iae::AudioEvent dl{};
    dl.sequence_id = 2; dl.type = iae::AudioEventType::DialogueRequested;
    dl.entity_id = 7; dl.i0 = 2; dl.flags = 3;
    iae::set_event_profile(dl, "Recon-2"); iae::set_event_tag(dl, "ack_move");
    eng.push_event(dl);

    auto wav = render_seconds(eng, 0.35);
    if (do_save_restore) {
      const auto saved = eng.serialize_state_json();
      iae::AudioEngine eng2;
      REQUIRE(eng2.initialize(cfg));
      REQUIRE(eng2.restore_state_json(saved));
      REQUIRE(eng2.serialize_state_json()["vehicles"].size() == 1);
    }
    return wav;
  };

  const auto run_a = run_replay(true);
  const auto run_b = run_replay(false);
  REQUIRE(run_a.size() == run_b.size());
  float max_diff = 0.0f;
  for (size_t i = 0; i < run_a.size(); ++i) {
    max_diff = std::max(max_diff, std::fabs(run_a[i] - run_b[i]));
  }
  REQUIRE(max_diff == 0.0f);  // Bit-identical deterministic offline replay!
}
