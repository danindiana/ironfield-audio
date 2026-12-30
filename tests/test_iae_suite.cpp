#include "core/audio_engine.hpp"
#include "dsp/dsp_primitives.hpp"
#include "streaming/wav_io.hpp"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <thread>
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

TEST_CASE("12. Audible Doppler shifts rendered vehicle frequency (approaching > receding)", "[audit][doppler]") {
  auto measure_zero_crossing_hz = [](float vx_mps) -> float {
    iae::AudioEngine eng;
    iae::EngineConfig cfg{};
    cfg.backend = iae::core::DeviceBackend::Offline;
    cfg.enable_propagation_delay = false;
    REQUIRE(eng.initialize(cfg));
    eng.mixer().set_bus_mute(iae::BusId::Environment, true);
    eng.mixer().set_bus_mute(iae::BusId::Weather, true);

    iae::AudioEvent sp{};
    sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
    sp.entity_id = 1; sp.position = {30.0f, 0.0f, 0.0f}; sp.velocity = {vx_mps, 0.0f, 0.0f}; sp.flags = 1;
    iae::set_event_profile(sp, "wheeled_recon_6cyl");
    eng.push_event(sp);

    iae::AudioEvent es{};
    es.sequence_id = 2; es.type = iae::AudioEventType::EngineStateUpdated;
    es.entity_id = 1; es.f0 = 2600.0f; es.f3 = 0.6f; es.f4 = 0.6f;
    eng.push_event(es);

    // Warmup smoothers then analyze steady window
    (void)render_seconds(eng, 0.25);
    auto buf = render_seconds(eng, 0.35);
    size_t crossings = 0;
    for (size_t i = 2; i < buf.size(); i += 2) {
      if ((buf[i - 2] <= 0.0f && buf[i] > 0.0f) || (buf[i - 2] >= 0.0f && buf[i] < 0.0f)) {
        ++crossings;
      }
    }
    return static_cast<float>(crossings) / (2.0f * 0.35f);
  };

  // Source at +30m: vx = -60 m/s approaches listener at origin; vx = +60 m/s recedes
  const float hz_approach = measure_zero_crossing_hz(-60.0f);
  const float hz_recede = measure_zero_crossing_hz(+60.0f);
  REQUIRE(hz_approach > hz_recede * 1.15f);
}

TEST_CASE("13. Physical vehicle voice pool evicts distant vehicle for newly spawned nearby vehicle", "[audit][eviction]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));
  eng.mixer().set_bus_mute(iae::BusId::Environment, true);
  eng.mixer().set_bus_mute(iae::BusId::Weather, true);

  // Fill all 32 physical slots with mid-distant vehicles (180..242 m away)
  for (uint32_t i = 1; i <= 32; ++i) {
    iae::AudioEvent sp{};
    sp.sequence_id = i; sp.type = iae::AudioEventType::EntitySpawned;
    sp.entity_id = i; sp.position = {180.0f + i * 2.0f, 0.0f, 0.0f}; sp.flags = 1;
    iae::set_event_profile(sp, "medium_tracked_v8");
    eng.push_event(sp);
  }
  auto far_mix = render_seconds(eng, 0.20);
  const float far_rms = compute_rms(far_mix);

  // Spawn 33rd vehicle right next to listener (5 m away) -> MUST evict a distant slot and boost RMS!
  iae::AudioEvent near{};
  near.sequence_id = 100; near.type = iae::AudioEventType::EntitySpawned;
  near.entity_id = 33; near.position = {5.0f, 0.0f, 0.0f}; near.flags = 1;
  iae::set_event_profile(near, "heavy_tracked_v12");
  eng.push_event(near);

  auto near_mix = render_seconds(eng, 0.25);
  REQUIRE(compute_rms(near_mix) > far_rms);
  REQUIRE(compute_rms(near_mix) > 0.05f);

  // Directly verify entity 33 is active and physical slots respect vehicle category budget (28 <= 32)
  bool found_33 = false;
  const auto st = eng.serialize_state_json();
  REQUIRE(st["vehicles"].size() <= iae::AudioEngine::kMaxPhysicalVehicleVoices);
  REQUIRE(st["vehicles"].size() == eng.virtualizer().budgets().max_category_vehicle);
  for (const auto& v : st["vehicles"]) {
    if (v["entity_id"].get<uint32_t>() == 33) found_33 = true;
  }
  REQUIRE(found_33);
}

TEST_CASE("14. Hostile NaN/Inf events and filter inputs self-heal with strictly finite output", "[audit][nan]") {
  const float qnan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();

  // Direct Biquad self-healing test
  iae::dsp::BiquadFilter f;
  f.configure(iae::dsp::BiquadFilter::Type::LowPass, 48000.0f, 1000.0f, 0.707f);
  REQUIRE(std::isfinite(f.process(qnan)));
  REQUIRE(std::isfinite(f.process(inf)));
  REQUIRE(std::isfinite(f.process(0.5f)));

  // Full engine hostile NaN event injection
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));

  iae::AudioEvent bad{};
  bad.sequence_id = 1; bad.type = iae::AudioEventType::EntitySpawned;
  bad.entity_id = 1; bad.position = {qnan, inf, -inf}; bad.velocity = {qnan, 0.0f, 0.0f};
  bad.forward = {qnan, qnan, qnan}; bad.flags = 1;
  eng.push_event(bad);

  iae::AudioEvent bad_l{};
  bad_l.sequence_id = 2; bad_l.type = iae::AudioEventType::ListenerChanged;
  bad_l.position = {qnan, qnan, qnan}; bad_l.forward = {0.0f, 0.0f, 0.0f};
  eng.push_event(bad_l);

  auto out = render_seconds(eng, 0.15);
  for (float s : out) {
    REQUIRE(std::isfinite(s));
    REQUIRE(std::fabs(s) <= 1.0f);
  }
}

TEST_CASE("15. Save/Load restores virtualizer sources, occluders, active fires, and accessibility", "[audit][saveload]") {
  iae::AudioEngine eng1;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng1.initialize(cfg));

  iae::AudioEvent sp{};
  sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
  sp.entity_id = 42; sp.position = {12.0f, 0.0f, 0.0f}; sp.flags = 1;
  iae::set_event_profile(sp, "heavy_tracked_v12");
  eng1.push_event(sp);

  iae::AudioEvent b{};
  b.sequence_id = 2; b.type = iae::AudioEventType::BuildingStateChanged;
  b.entity_id = 900; b.position = {6.0f, 3.0f, 0.0f}; b.half_extents = {2.0f, 4.0f, 4.0f}; b.f0 = 1.0f;
  eng1.push_event(b);

  iae::AudioEvent fire{};
  fire.sequence_id = 3; fire.type = iae::AudioEventType::VehicleIgnited;
  fire.entity_id = 42; fire.position = {12.0f, 1.5f, 0.0f}; fire.f0 = 0.9f;
  eng1.push_event(fire);

  iae::mixer::AccessibilitySettings as{};
  as.output_layout = iae::OutputLayout::Mono;
  as.dynamic_range = iae::DynamicRangePreset::HearingAccessible;
  as.reduced_transient_intensity = true;
  eng1.post_accessibility(as);

  (void)render_seconds(eng1, 0.1);
  const auto saved = eng1.serialize_state_json();

  iae::AudioEngine eng2;
  REQUIRE(eng2.initialize(cfg));
  REQUIRE(eng2.restore_state_json(saved));
  (void)render_seconds(eng2, 0.1);

  REQUIRE(eng2.telemetry().logical_sources == 1);
  REQUIRE(eng2.acoustics().active_occluder_count() == 1);
  REQUIRE(eng2.mixer().accessibility().output_layout == iae::OutputLayout::Mono);
  REQUIRE(eng2.mixer().accessibility().reduced_transient_intensity == true);
  REQUIRE(eng2.serialize_state_json()["fires"].size() == 1);
}

TEST_CASE("16. Chunked DoubleBufferedAudioStream streams multi-page WAV without underruns", "[audit][streaming]") {
  const std::string path = "/tmp/iae_stream_test.wav";
  iae::streaming::WavData wav{};
  wav.sample_rate = 48000;
  wav.channels = 2;
  constexpr uint32_t kFrames = 12000;  // ~3 pages (kPageFrames = 4096)
  wav.samples.resize(kFrames * 2);
  for (uint32_t f = 0; f < kFrames; ++f) {
    const float v = 0.5f * std::sin(iae::kTwoPi * 440.0f * static_cast<float>(f) / 48000.0f);
    wav.samples[f * 2] = v;
    wav.samples[f * 2 + 1] = v;
  }
  REQUIRE(iae::streaming::write_wav_file(path, wav, false));

  iae::streaming::DoubleBufferedAudioStream stream;
  REQUIRE(stream.open(path, true));

  float max_err = 0.0f;
  for (uint32_t f = 0; f < kFrames + 1500; ++f) {
    if ((f % 2048u) == 0u) stream.service_io();
    const float s = stream.read_next_mono_rt();
    const float expected =
        0.5f * std::sin(iae::kTwoPi * 440.0f * static_cast<float>(f % kFrames) / 48000.0f);
    max_err = std::max(max_err, std::fabs(s - expected));
  }
  REQUIRE(stream.underruns() == 0);
  REQUIRE(max_err < 0.001f);
  stream.close();
  std::filesystem::remove(path);
}

TEST_CASE("17. Malformed and overflow-chunk WAV files are rejected safely", "[audit][wav_hardening]") {
  const std::string bad_path = "/tmp/iae_bad_chunk.wav";
  {
    std::ofstream f(bad_path, std::ios::binary | std::ios::trunc);
    // Valid RIFF/WAVE header followed by fmt chunk claiming 0xFFFFFFFF size!
    const uint8_t payload[48] = {
        'R','I','F','F', 40,0,0,0, 'W','A','V','E',
        'f','m','t',' ', 0xFF,0xFF,0xFF,0xFF,
        1,0, 99,0, 0,0,0,0, 0,0,0,0, 0,0, 16,0,
        'd','a','t','a', 4,0,0,0, 0,0,0,0
    };
    f.write(reinterpret_cast<const char*>(payload), sizeof(payload));
  }
  iae::streaming::WavData out{};
  std::string err;
  REQUIRE_FALSE(iae::streaming::load_wav_file(bad_path, out, &err));
  REQUIRE_FALSE(err.empty());
  std::filesystem::remove(bad_path);
}

TEST_CASE("18. Sliding-window LookaheadLimiter clamps staggered impulses smoothly", "[audit][limiter]") {
  iae::dsp::LookaheadLimiter lim;
  lim.init(48000.0f, -0.5f, 50.0f);
  const float ceil_lin = lim.ceiling_linear();

  float max_out = 0.0f;
  for (int i = 0; i < 600; ++i) {
    float l = (i == 50 || i == 90 || i == 110) ? 10.0f : 0.25f;
    float r = l;
    lim.process_stereo(l, r);
    REQUIRE(std::isfinite(l));
    REQUIRE(std::isfinite(r));
    max_out = std::max(max_out, std::max(std::fabs(l), std::fabs(r)));
  }
  REQUIRE(max_out <= ceil_lin + 1e-5f);
  REQUIRE(lim.last_gain_reduction_db() > 0.0f);
}

TEST_CASE("19. Concurrent RT render & UI/sim control stress test (TSan race verification)", "[audit][concurrency]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));

  std::atomic<bool> stop{false};
  std::thread rt_thread([&]() {
    std::array<float, 512> buf{};
    while (!stop.load(std::memory_order_acquire)) {
      eng.render_offline_block(buf.data(), 256);
    }
  });

  // Main/UI thread concurrently pushes events, mixer/accessibility/reverb controls, and reads snapshots
  std::array<float, iae::AudioEngine::kWaveformScopeSize> scope{};
  for (uint32_t i = 0; i < 400; ++i) {
    iae::AudioEvent ev{};
    ev.sequence_id = i + 1;
    ev.type = (i % 20 == 0) ? iae::AudioEventType::EntitySpawned
                            : iae::AudioEventType::VehicleMotionUpdated;
    ev.entity_id = (i % 8) + 1;
    ev.position = {static_cast<float>(i % 50), 0.0f, 5.0f};
    ev.flags = 1;
    iae::set_event_profile(ev, "medium_tracked_v8");
    eng.push_event(ev);

    if (i % 15 == 0) {
      eng.post_bus_control(iae::BusId::VehicleEngines, 0.8f + 0.01f * (i % 10), false);
      iae::mixer::AccessibilitySettings as{};
      as.output_layout = static_cast<iae::OutputLayout>(i % 3);
      as.dynamic_range = static_cast<iae::DynamicRangePreset>(i % 4);
      eng.post_accessibility(as);
      eng.post_soundscape(static_cast<iae::SoundscapeKind>(i % 10));
      eng.post_thunder(0.7f);
    }

    auto tel = eng.telemetry();
    auto sub = eng.latest_subtitle();
    eng.copy_scope_waveform(scope);
    (void)tel;
    (void)sub;
    std::this_thread::yield();
  }

  // Ensure RT thread genuinely rendered multiple concurrent blocks before stopping
  while (eng.telemetry().total_blocks_rendered < 16) {
    std::this_thread::yield();
  }
  stop.store(true, std::memory_order_release);
  rt_thread.join();
  REQUIRE(eng.telemetry().total_blocks_rendered >= 16);
}

TEST_CASE("20. Distant virtualized vehicle automatically promotes to physical voice on approach", "[audit-r2][virtualizer]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));
  eng.mixer().set_bus_mute(iae::BusId::Environment, true);
  eng.mixer().set_bus_mute(iae::BusId::Weather, true);

  // Spawn 550 m away (beyond intermediate_dist_m=260m -> consumes ZERO physical vehicle slot!)
  iae::AudioEvent sp{};
  sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
  sp.entity_id = 777; sp.position = {550.0f, 0.0f, 0.0f}; sp.flags = 1;
  iae::set_event_profile(sp, "heavy_tracked_v12");
  eng.push_event(sp);

  auto far_audio = render_seconds(eng, 0.15);
  REQUIRE(eng.serialize_state_json()["vehicles"].empty());  // Zero physical slot consumed!
  REQUIRE(eng.telemetry().logical_sources == 1);
  REQUIRE(compute_rms(far_audio) < 1e-4f);

  // Vehicle approaches to 8 m -> MUST auto-promote to physical slot & render audible engine!
  iae::AudioEvent mv{};
  mv.sequence_id = 2; mv.type = iae::AudioEventType::VehicleMotionUpdated;
  mv.entity_id = 777; mv.position = {8.0f, 0.0f, 0.0f}; mv.f0 = 6.0f; mv.f1 = 6.0f; mv.f2 = 6.0f;
  eng.push_event(mv);

  auto near_audio = render_seconds(eng, 0.25);
  REQUIRE(eng.serialize_state_json()["vehicles"].size() == 1);
  REQUIRE(eng.serialize_state_json()["vehicles"][0]["profile_id"] == "heavy_tracked_v12");
  REQUIRE(compute_rms(near_audio) > 0.02f);
}

TEST_CASE("21. Virtualizer compacts tombstones over 20k spawn/despawn cycles & separates categories per entity", "[audit-r2][hash]") {
  iae::spatial::SourceVirtualizer virt(2048);

  // Same entity_id with two distinct categories must NOT collide
  iae::spatial::VirtualSourceState veh{};
  veh.entity_id = 42; veh.category = iae::spatial::SourceCategory::Vehicle;
  veh.position = {10.0f, 0.0f, 0.0f};
  iae::spatial::VirtualSourceState fire{};
  fire.entity_id = 42; fire.category = iae::spatial::SourceCategory::FireDamage;
  fire.position = {10.0f, 1.5f, 0.0f};
  REQUIRE(virt.upsert_source(veh) >= 0);
  REQUIRE(virt.upsert_source(fire) >= 0);
  REQUIRE(virt.find_source(42, iae::spatial::SourceCategory::Vehicle) != nullptr);
  REQUIRE(virt.find_source(42, iae::spatial::SourceCategory::FireDamage) != nullptr);

  // Churn 20,000 unique entity spawns & removals -> tombstones MUST compact automatically!
  for (uint32_t id = 1000; id < 21000; ++id) {
    iae::spatial::VirtualSourceState s{};
    s.entity_id = id;
    s.category = iae::spatial::SourceCategory::Vehicle;
    s.position = {50.0f, 0.0f, 0.0f};
    REQUIRE(virt.upsert_source(s) >= 0);
    virt.remove_source(id, iae::spatial::SourceCategory::Vehicle);
  }
  REQUIRE(virt.tombstone_count() <= 8192);
  // Original entity 42 sources must still be intact and findable after compaction!
  REQUIRE(virt.find_source(42, iae::spatial::SourceCategory::Vehicle) != nullptr);
  REQUIRE(virt.find_source(42, iae::spatial::SourceCategory::FireDamage) != nullptr);
}

TEST_CASE("22. DoubleBufferedAudioStream rejects truncated and overflow-chunk WAVs safely", "[audit-r2][stream]") {
  const std::string bad_path = "/tmp/iae_stream_bad.wav";
  {
    std::ofstream f(bad_path, std::ios::binary | std::ios::trunc);
    const uint8_t payload[52] = {
        'R','I','F','F', 44,0,0,0, 'W','A','V','E',
        'f','m','t',' ', 16,0,0,0,
        1,0, 1,0, 0x80,0xBB,0,0, 0x00,0x77,1,0, 2,0, 16,0,
        'd','a','t','a', 0xFF,0xFF,0xFF,0x7F,  // Claims 2 GiB data in a 52-byte file!
        0,0,0,0, 0,0,0,0
    };
    f.write(reinterpret_cast<const char*>(payload), sizeof(payload));
  }
  iae::streaming::DoubleBufferedAudioStream stream;
  // Either opens safely clamped to actual 4 frames (8 bytes) OR rejects cleanly — never loops/crashes!
  if (stream.open(bad_path, false)) {
    REQUIRE(stream.sample_rate() == 48000);
    for (int i = 0; i < 16; ++i) {
      REQUIRE(std::isfinite(stream.read_next_mono_rt()));
    }
    stream.close();
  }
  std::filesystem::remove(bad_path);
}

TEST_CASE("23. Parent Vehicles bus gain=0 silences both dry vehicle output and reverb tail", "[audit-r2][mixer]") {
  iae::mixer::AudioMixer mix;
  mix.init(48000.0f);
  mix.set_bus_gain(iae::BusId::Vehicles, 0.0f);

  std::array<float, 256> tone{};
  tone.fill(0.8f);
  std::array<float, 512> out{};
  float max_abs = 0.0f;
  for (int b = 0; b < 6; ++b) {
    mix.begin_block(256);
    mix.add_to_bus(iae::BusId::VehicleEngines, tone.data(), tone.data(), 256);
    mix.finalize_block(out.data(), 256);
    for (float s : out) max_abs = std::max(max_abs, std::fabs(s));
  }
  REQUIRE(max_abs < 1e-6f);
}

TEST_CASE("24. Unterminated fixed strings, negative UI cues, and Save/Load custom zones + listener up", "[audit-r2][hardening]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));

  // Unterminated profile_id & tag_id + negative UI cue index
  iae::AudioEvent ev{};
  ev.sequence_id = 1;
  ev.type = iae::AudioEventType::DialogueRequested;
  ev.entity_id = 1;
  ev.i0 = 2;
  ev.flags = 3;
  std::memset(ev.profile_id, 'A', sizeof(ev.profile_id));  // Intentionally NO NUL terminator!
  std::memset(ev.tag_id, 'B', sizeof(ev.tag_id));          // Intentionally NO NUL terminator!
  const auto j_ev = iae::audio_event_to_json(ev);
  REQUIRE(j_ev["profile_id"].get<std::string>().size() == sizeof(ev.profile_id));
  eng.push_event(ev);

  iae::AudioEvent ui{};
  ui.sequence_id = 2; ui.type = iae::AudioEventType::InterfaceCue;
  ui.i0 = -7; ui.f0 = 0.8f;
  eng.push_event(ui);

  // Custom acoustic zone + tilted listener.up
  iae::acoustics::AcousticZone bunker{};
  bunker.zone_id = 5; bunker.center = {0.0f, 0.0f, 0.0f}; bunker.radius_m = 40.0f;
  bunker.reverb_t60_sec = 2.4f; bunker.is_interior = true; bunker.active = true;
  eng.post_reverb_zone(bunker);

  iae::AudioEvent lv{};
  lv.sequence_id = 3; lv.type = iae::AudioEventType::ListenerChanged;
  lv.position = {0.0f, 2.0f, 0.0f}; lv.forward = {1.0f, 0.0f, 0.0f}; lv.up = {0.0f, 0.8f, 0.6f};
  eng.push_event(lv);

  auto rendered = render_seconds(eng, 0.15);
  for (float s : rendered) REQUIRE(std::isfinite(s));

  // Verify Save/Load preserves custom zone (T60=2.4s) & listener.up
  const auto saved = eng.serialize_state_json();
  iae::AudioEngine eng2;
  REQUIRE(eng2.initialize(cfg));
  REQUIRE(eng2.restore_state_json(saved));
  (void)render_seconds(eng2, 0.05);
  REQUIRE(eng2.telemetry().active_reverb_t60_sec == Approx(2.4f).margin(0.05f));
  REQUIRE(eng2.serialize_state_json()["listener"]["up"][2].get<float>() == Approx(0.6f).margin(0.02f));
}

TEST_CASE("25. Master Bus EQ actually shapes master output spectrum", "[audit-r3][mixer]") {
  auto measure_tone_rms = [](float freq_hz, float low_db, float high_db) -> float {
    iae::mixer::AudioMixer mix;
    mix.init(48000.0f);
    mix.set_bus_eq(iae::BusId::Master, low_db, high_db);
    std::array<float, 256> tone{};
    std::array<float, 512> out{};
    double sq = 0.0;
    size_t count = 0;
    for (int b = 0; b < 8; ++b) {
      for (int i = 0; i < 256; ++i) {
        const float t = static_cast<float>(b * 256 + i) / 48000.0f;
        tone[i] = 0.15f * std::sin(iae::kTwoPi * freq_hz * t);
      }
      mix.begin_block(256);
      mix.add_to_bus(iae::BusId::Interface, tone.data(), tone.data(), 256, 0.0f);
      mix.finalize_block(out.data(), 256);
      if (b >= 3) {
        for (float s : out) { sq += static_cast<double>(s) * s; ++count; }
      }
    }
    return static_cast<float>(std::sqrt(sq / std::max<size_t>(1, count)));
  };

  const float hi_flat = measure_tone_rms(8000.0f, 0.0f, 0.0f);
  const float hi_cut = measure_tone_rms(8000.0f, 0.0f, -14.0f);
  REQUIRE(hi_cut < hi_flat * 0.45f);
}

TEST_CASE("26. Environment weather wind filter is isolated from Forest and Snowfield canopy filters", "[audit-r3][env]") {
  auto render_weather_bed = [](iae::SoundscapeKind sk) -> std::vector<float> {
    iae::environment::EnvironmentAudioEngine env;
    env.init(48000.0f);
    env.set_soundscape(sk);
    iae::environment::WeatherAudioState ws{};
    ws.wind_speed_mps = 14.0f;
    env.set_weather(ws);
    std::vector<float> out(4096);
    for (size_t i = 0; i < 2048; ++i) {
      float el = 0, er = 0, wl = 0, wr = 0;
      env.render_sample(1.0f, 18000.0f, el, er, wl, wr);
      out[i * 2] = wl;
      out[i * 2 + 1] = wr;
    }
    return out;
  };

  const auto wx_field = render_weather_bed(iae::SoundscapeKind::OpenField);
  const auto wx_forest = render_weather_bed(iae::SoundscapeKind::Forest);
  const auto wx_snow = render_weather_bed(iae::SoundscapeKind::Snowfield);
  float max_diff_f = 0.0f, max_diff_s = 0.0f;
  for (size_t i = 0; i < wx_field.size(); ++i) {
    max_diff_f = std::max(max_diff_f, std::fabs(wx_field[i] - wx_forest[i]));
    max_diff_s = std::max(max_diff_s, std::fabs(wx_field[i] - wx_snow[i]));
  }
  REQUIRE(max_diff_f == 0.0f);
  REQUIRE(max_diff_s == 0.0f);
}

TEST_CASE("27. Camera fly-over promotes stationary distant vehicle and fly-away recycles physical slot", "[audit-r3][virtualizer]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));
  eng.mixer().set_bus_mute(iae::BusId::Environment, true);
  eng.mixer().set_bus_mute(iae::BusId::Weather, true);

  // Spawn stationary parked tank 600 m away
  iae::AudioEvent sp{};
  sp.sequence_id = 1; sp.type = iae::AudioEventType::EntitySpawned;
  sp.entity_id = 888; sp.position = {600.0f, 0.0f, 0.0f}; sp.flags = 1;
  iae::set_event_profile(sp, "heavy_tracked_v12");
  eng.push_event(sp);
  (void)render_seconds(eng, 0.1);
  REQUIRE(eng.serialize_state_json()["vehicles"].empty());

  // Fly observer camera over to (592, 3, 0) without moving the vehicle at all!
  iae::AudioEvent cam_near{};
  cam_near.sequence_id = 2; cam_near.type = iae::AudioEventType::ListenerChanged;
  cam_near.position = {592.0f, 3.0f, 0.0f}; cam_near.forward = {1.0f, 0.0f, 0.0f};
  cam_near.i0 = static_cast<int32_t>(iae::CameraPerspective::FreeObserver);
  eng.push_event(cam_near);
  auto near_audio = render_seconds(eng, 0.30);
  REQUIRE(eng.serialize_state_json()["vehicles"].size() == 1);
  REQUIRE(compute_rms(near_audio) > 0.01f);

  // Fly camera back to origin (600 m away) -> physical slot smoothly fades out & recycles!
  iae::AudioEvent cam_far = cam_near;
  cam_far.sequence_id = 3; cam_far.position = {0.0f, 3.0f, 0.0f};
  eng.push_event(cam_far);
  (void)render_seconds(eng, 0.45);
  REQUIRE(eng.serialize_state_json()["vehicles"].empty());
}

TEST_CASE("28. Degenerate parallel listener forward/up vectors stay orthonormal and NaN-free", "[audit-r3][spatial]") {
  iae::spatial::SpatialParams sp{};
  sp.position = {10.0f, 0.0f, 5.0f};

  iae::ListenerState lst1{};
  lst1.forward = {0.0f, 0.0f, 1.0f};
  lst1.up = {0.0f, 0.0f, 1.0f};  // Strictly parallel along +Z!
  auto ev1 = iae::spatial::evaluate_spatial(sp, lst1, 48000.0f);
  REQUIRE(std::isfinite(ev1.azimuth_rad));
  REQUIRE(std::isfinite(ev1.elevation_rad));
  REQUIRE(std::isfinite(ev1.pan_minus1_to_1));
  REQUIRE(std::isfinite(ev1.itd_samples_l));
  REQUIRE(std::isfinite(ev1.itd_samples_r));

  iae::ListenerState lst2{};
  lst2.forward = {0.0f, -1.0f, 0.0f};  // Straight down overhead
  lst2.up = {0.0f, 1.0f, 0.0f};        // Anti-parallel
  auto ev2 = iae::spatial::evaluate_spatial(sp, lst2, 48000.0f);
  REQUIRE(std::isfinite(ev2.azimuth_rad));
  REQUIRE(std::isfinite(ev2.elevation_rad));
}

TEST_CASE("29. Type-mismatched profile and save-state JSON return false without throwing", "[audit-r4][json]") {
  const std::string bad_types_profile = R"({
    "schema_version": 1,
    "profile_id": "bad_types",
    "engine_archetype": "diesel",
    "locomotion_archetype": "tracked",
    "engine": {
      "cylinders": "twelve",
      "idle_rpm": 600,
      "max_rpm": 2200,
      "base_gain_db": 0.0,
      "harmonic_weights": ["oops", 1, 1, 1, 1, 1]
    }
  })";
  iae::vehicles::VehicleSoundProfile prof{};
  std::string err;
  REQUIRE_NOTHROW(iae::vehicles::parse_and_validate_vehicle_profile_json(bad_types_profile, prof, &err));
  REQUIRE_FALSE(iae::vehicles::parse_and_validate_vehicle_profile_json(bad_types_profile, prof, &err));
  REQUIRE_FALSE(err.empty());

  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng.initialize(cfg));
  nlohmann::json bad_save = {
      {"contract_version", 1},
      {"vehicles", {{{"entity_id", 1}, {"rpm", "not_a_number"}}}}
  };
  REQUIRE_NOTHROW(eng.restore_state_json(bad_save));
  REQUIRE_FALSE(eng.restore_state_json(bad_save));
}

TEST_CASE("30. Save/Load preserves distant virtual vehicles and restored vehicle profile_id across re-promotion", "[audit-r4][saveload]") {
  iae::AudioEngine eng1;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng1.initialize(cfg));

  // Spawn 1 nearby vehicle (entity 10) and 1 distant virtualized vehicle (entity 20 at 600m)
  iae::AudioEvent near_sp{};
  near_sp.sequence_id = 1; near_sp.type = iae::AudioEventType::EntitySpawned;
  near_sp.entity_id = 10; near_sp.position = {10.0f, 0.0f, 0.0f}; near_sp.flags = 1;
  iae::set_event_profile(near_sp, "wheeled_recon_6cyl");
  eng1.push_event(near_sp);

  iae::AudioEvent far_sp{};
  far_sp.sequence_id = 2; far_sp.type = iae::AudioEventType::EntitySpawned;
  far_sp.entity_id = 20; far_sp.position = {600.0f, 0.0f, 0.0f}; far_sp.flags = 1;
  iae::set_event_profile(far_sp, "heavy_tracked_v12");
  eng1.push_event(far_sp);

  (void)render_seconds(eng1, 0.1);
  const auto saved = eng1.serialize_state_json();
  REQUIRE(saved["vehicles"].size() == 1);
  REQUIRE(saved["virtual_vehicles"].size() == 1);

  // Restore into fresh engine -> fly camera to 600m (entity 10 recycles, entity 20 promotes!)
  iae::AudioEngine eng2;
  REQUIRE(eng2.initialize(cfg));
  REQUIRE(eng2.restore_state_json(saved));

  iae::AudioEvent fly_far{};
  fly_far.sequence_id = 3; fly_far.type = iae::AudioEventType::ListenerChanged;
  fly_far.position = {595.0f, 3.0f, 0.0f}; fly_far.forward = {1.0f, 0.0f, 0.0f};
  eng2.push_event(fly_far);
  (void)render_seconds(eng2, 0.45);

  const auto mid = eng2.serialize_state_json();
  REQUIRE(mid["vehicles"].size() == 1);
  REQUIRE(mid["vehicles"][0]["entity_id"] == 20);
  REQUIRE(mid["vehicles"][0]["profile_id"] == "heavy_tracked_v12");

  // Fly camera back to origin -> entity 10 MUST re-promote with its original wheeled_recon_6cyl profile!
  iae::AudioEvent fly_back = fly_far;
  fly_back.sequence_id = 4; fly_back.position = {0.0f, 3.0f, 0.0f};
  eng2.push_event(fly_back);
  (void)render_seconds(eng2, 0.45);

  const auto back = eng2.serialize_state_json();
  REQUIRE(back["vehicles"].size() == 1);
  REQUIRE(back["vehicles"][0]["entity_id"] == 10);
  REQUIRE(back["vehicles"][0]["profile_id"] == "wheeled_recon_6cyl");
}

TEST_CASE("31. Save/Load round-trips bus EQ shelves and reverb send levels", "[audit-r4][mixer]") {
  iae::AudioEngine eng1;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  REQUIRE(eng1.initialize(cfg));
  eng1.mixer().set_bus_eq(iae::BusId::Master, 4.5f, -7.0f);
  eng1.mixer().set_bus_reverb_send(iae::BusId::Explosions, 0.82f);

  const auto saved = eng1.serialize_state_json();
  iae::AudioEngine eng2;
  REQUIRE(eng2.initialize(cfg));
  REQUIRE(eng2.restore_state_json(saved));

  REQUIRE(eng2.mixer().bus_config(iae::BusId::Master).low_shelf_db == Approx(4.5f));
  REQUIRE(eng2.mixer().bus_config(iae::BusId::Master).high_shelf_db == Approx(-7.0f));
  REQUIRE(eng2.mixer().bus_config(iae::BusId::Explosions).reverb_send == Approx(0.82f));
}

TEST_CASE("32. Hybrid WAV sample preloading, Ricochet/ArmorPenetration impacts & smooth world pause", "[hybrid][impacts][pause]") {
  iae::AudioEngine eng;
  iae::EngineConfig cfg{};
  cfg.backend = iae::core::DeviceBackend::Offline;
  cfg.profiles_dir = "profiles";
  cfg.assets_dir = "assets";
  REQUIRE(eng.initialize(cfg));
  REQUIRE(eng.resource_cache().clip_count() >= 10);

  iae::AudioEvent sp{};
  sp.sequence_id = 1;
  sp.type = iae::AudioEventType::EntitySpawned;
  sp.entity_id = 1;
  sp.position = {8.0f, 0.0f, 0.0f};
  sp.flags = 1;
  iae::set_event_profile(sp, "heavy_tracked_v12");
  eng.push_event(sp);

  auto all_finite = [](const std::vector<float>& b) {
    for (float x : b) {
      if (!std::isfinite(x)) return false;
    }
    return true;
  };

  const auto run_w = render_seconds(eng, 0.25);
  REQUIRE(all_finite(run_w));
  REQUIRE(compute_rms(run_w) > 0.01f);
  REQUIRE(compute_peak(run_w) <= 0.995f);

  // Distinct Ricochet & ArmorPenetration signatures
  iae::AudioEvent ric{};
  ric.sequence_id = 2;
  ric.type = iae::AudioEventType::GameplayImpact;
  ric.position = {12.0f, 1.5f, 2.0f};
  ric.i0 = static_cast<int32_t>(iae::ImpactSurface::Ricochet);
  ric.f0 = 1.0f;
  eng.push_event(ric);

  iae::AudioEvent pen{};
  pen.sequence_id = 3;
  pen.type = iae::AudioEventType::GameplayImpact;
  pen.position = {12.0f, 1.5f, -2.0f};
  pen.i0 = static_cast<int32_t>(iae::ImpactSurface::ArmorPenetration);
  pen.f0 = 1.2f;
  eng.push_event(pen);

  const auto imp_w = render_seconds(eng, 0.35);
  REQUIRE(all_finite(imp_w));
  REQUIRE(compute_rms(imp_w) > 0.02f);
  REQUIRE(compute_peak(imp_w) <= 0.995f);

  // Smooth world pause ducks vehicle engines cleanly while keeping InterfaceCue audible
  eng.set_world_paused(true);
  (void)render_seconds(eng, 0.45);
  const auto paused_quiet = render_seconds(eng, 0.20);
  REQUIRE(all_finite(paused_quiet));
  REQUIRE(compute_rms(paused_quiet) < compute_rms(run_w) * 0.45f);

  iae::AudioEvent ui{};
  ui.sequence_id = 4;
  ui.type = iae::AudioEventType::InterfaceCue;
  ui.i0 = 2;
  ui.f0 = 0.9f;
  eng.push_event(ui);
  const auto paused_ui = render_seconds(eng, 0.12);
  REQUIRE(all_finite(paused_ui));
  REQUIRE(compute_rms(paused_ui) > compute_rms(paused_quiet));
}
