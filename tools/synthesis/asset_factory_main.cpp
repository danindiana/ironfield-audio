#include "core/audio_types.hpp"
#include "effects/effects_audio.hpp"
#include "environment/environment_audio.hpp"
#include "streaming/wav_io.hpp"
#include "tools/processing/audio_analyzer.hpp"
#include "vehicles/vehicle_audio.hpp"
#include "vehicles/vehicle_profile.hpp"

#include <nlohmann/json.hpp>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

constexpr uint32_t kFactorySampleRate = 48000;

struct GeneratedClipSpec {
  std::string role;
  std::string filename;
  iae::streaming::WavData wav;
  bool loopable = false;
};

struct PackageSummary {
  std::string category;
  std::string package_id;
  bool passed = false;
  size_t file_count = 0;
  float peak_dbfs = -120.0f;
  float lufs_approx = -120.0f;
};

PackageSummary write_sound_package(const fs::path& assets_root, const std::string& category,
                                   const std::string& package_id, uint32_t seed,
                                   const nlohmann::json& profile_json,
                                   std::vector<GeneratedClipSpec>& clips) {
  const fs::path pkg_dir = assets_root / category / package_id / "v1";
  fs::create_directories(pkg_dir / "samples");
  fs::create_directories(pkg_dir / "runtime");
  fs::create_directories(pkg_dir / "previews");
  fs::create_directories(pkg_dir / "LICENSES");

  nlohmann::json files_json = nlohmann::json::array();
  nlohmann::json qa_clips = nlohmann::json::array();
  bool all_passed = true;
  float max_peak = -120.0f;
  float first_lufs = -24.0f;

  for (size_t i = 0; i < clips.size(); ++i) {
    auto& c = clips[i];
    if (c.loopable) {
      iae::tools::make_seamless_loop(c.wav, kFactorySampleRate / 12);  // ~83 ms crossfade
    }
    iae::tools::normalize_peak_dbfs(c.wav, -1.8f);

    const std::string rel_path = "samples/" + c.filename;
    const fs::path full_path = pkg_dir / rel_path;
    iae::streaming::write_wav_file(full_path.string(), c.wav, false);

    // Runtime copy (lossless WAV ready for direct streaming; FFmpeg Opus/OGG can be overlaid)
    const std::string runtime_rel = "runtime/" + c.filename;
    iae::streaming::write_wav_file((pkg_dir / runtime_rel).string(), c.wav, false);

    // Preview clip (first clip, capped to <= 0.6 s)
    if (i == 0) {
      iae::streaming::WavData prev = c.wav;
      const uint32_t max_prev_frames = std::min(prev.frame_count(), kFactorySampleRate / 2);
      prev.samples.resize(static_cast<size_t>(max_prev_frames) * prev.channels);
      iae::streaming::write_wav_file((pkg_dir / "previews/preview.wav").string(), prev, false);
    }

    const auto qa = iae::tools::analyze_wav(c.wav, c.loopable);
    const std::string sha = iae::tools::sha256_file_hex(full_path.string());
    if (!qa.passed) all_passed = false;
    max_peak = std::max(max_peak, qa.peak_dbfs);
    if (i == 0) first_lufs = qa.lufs_approx;

    files_json.push_back({
        {"role", c.role},
        {"relative_path", rel_path},
        {"runtime_path", runtime_rel},
        {"sha256", sha},
        {"duration_sec", qa.duration_sec},
        {"peak_dbfs", qa.peak_dbfs},
        {"rms_dbfs", qa.rms_dbfs},
        {"lufs_approx", qa.lufs_approx},
        {"loopable", c.loopable},
        {"loop_start_frame", c.wav.loop_start_frame},
        {"loop_end_frame", c.wav.loop_end_frame},
    });

    qa_clips.push_back({
        {"role", c.role},
        {"relative_path", rel_path},
        {"peak_dbfs", qa.peak_dbfs},
        {"rms_dbfs", qa.rms_dbfs},
        {"lufs_approx", qa.lufs_approx},
        {"dc_offset", qa.dc_offset},
        {"spectral_centroid_hz", qa.spectral_centroid_hz},
        {"transient_crest_db", qa.transient_crest_db},
        {"loop_seam_delta", qa.loop_seam_delta},
        {"clipped", qa.clipped},
        {"has_nan_or_inf", qa.has_nan_or_inf},
        {"passed", qa.passed},
    });
  }

  // Write LICENSE
  {
    std::ofstream f(pkg_dir / "LICENSES/LICENSE.txt");
    f << "Project Ironfield Original Procedural Audio Asset\n"
      << "License: MIT / CC0-1.0 (Original Synthesis by Ironfield Audio Engine Asset Factory)\n"
      << "No commercial or copyrighted third-party audio samples were used.\n";
  }

  // Write provenance.json
  {
    nlohmann::json prov = {
        {"schema_version", 1},
        {"package_id", package_id},
        {"category", category},
        {"origin", "original_procedural_iae"},
        {"generator", "iae_asset_factory v0.1.0"},
        {"license", "MIT"},
        {"deterministic_seed", seed},
        {"processing_history",
         {"procedural_synthesis_48khz", "dc_removal", "equal_power_loop_crossfade",
          "peak_normalization_-1.8dbfs", "fft_spectral_and_loudness_qa"}},
    };
    std::ofstream f(pkg_dir / "provenance.json");
    f << prov.dump(2) << "\n";
  }

  // Write profile.json
  {
    std::ofstream f(pkg_dir / "profile.json");
    f << profile_json.dump(2) << "\n";
  }

  // Write quality_report.json
  {
    nlohmann::json qr = {
        {"schema_version", 1},
        {"package_id", package_id},
        {"all_passed", all_passed},
        {"clips", qa_clips},
    };
    std::ofstream f(pkg_dir / "quality_report.json");
    f << qr.dump(2) << "\n";
  }

  // Write manifest.json
  {
    nlohmann::json man = {
        {"schema_version", 1},
        {"package_id", package_id},
        {"category", category},
        {"version", "v1"},
        {"license", "MIT"},
        {"sample_rate_hz", kFactorySampleRate},
        {"channels", clips.empty() ? 1 : clips[0].wav.channels},
        {"provenance_path", "provenance.json"},
        {"profile_path", "profile.json"},
        {"quality_report_path", "quality_report.json"},
        {"files", files_json},
    };
    std::ofstream f(pkg_dir / "manifest.json");
    f << man.dump(2) << "\n";
  }

  return {category, package_id, all_passed, clips.size(), max_peak, first_lufs};
}

iae::streaming::WavData render_vehicle_clip(const iae::vehicles::VehicleSoundProfile& prof,
                                            float rpm, float load, float speed_mps,
                                            float turret_spd, iae::TerrainSurface surf,
                                            float duration_sec, int channel_sel,
                                            uint32_t entity_seed) {
  iae::vehicles::VehicleAudioVoice v;
  v.init(entity_seed, prof, static_cast<float>(kFactorySampleRate));
  iae::vehicles::VehicleSimSnapshot s{};
  s.rpm = rpm;
  s.load_01 = load;
  s.throttle_01 = load;
  s.speed_mps = speed_mps;
  s.left_track_mps = speed_mps;
  s.right_track_mps = speed_mps;
  s.turret_ang_speed = turret_spd;
  s.terrain = surf;
  s.gear = (speed_mps > 6.0f) ? 3 : 1;
  v.set_snapshot(s);

  // Warmup 0.15s for filter & smoother settle
  for (uint32_t i = 0; i < kFactorySampleRate / 6; ++i) {
    (void)v.render_sample(false, 0.0f);
  }

  const uint32_t frames = static_cast<uint32_t>(duration_sec * kFactorySampleRate);
  iae::streaming::WavData wav;
  wav.sample_rate = kFactorySampleRate;
  wav.channels = 1;
  wav.samples.resize(frames);
  for (uint32_t i = 0; i < frames; ++i) {
    const auto ch = v.render_sample(false, 0.0f);
    wav.samples[i] = (channel_sel == 0) ? ch.engine : ((channel_sel == 1) ? ch.locomotion : ch.mechanical);
  }
  return wav;
}

}  // namespace

int main(int argc, char** argv) {
  fs::path output_dir = "assets";
  fs::path report_path = "reports/asset_library_report.json";
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--output-dir" && i + 1 < argc) output_dir = argv[++i];
    else if (arg == "--report" && i + 1 < argc) report_path = argv[++i];
  }

  fs::create_directories(output_dir);
  if (report_path.has_parent_path()) fs::create_directories(report_path.parent_path());

  iae::vehicles::VehicleProfileRegistry reg;
  std::vector<PackageSummary> summaries;
  uint32_t seed_seq = 1000;

  // =========================================================================
  // 1. Engine audio families (Target: 12)
  // =========================================================================
  struct EngineSpec {
    const char* id;
    const char* base_profile;
    int cyl;
    float idle_rpm;
    float max_rpm;
    float cutoff;
    float clatter;
  };
  const std::vector<EngineSpec> engines = {
      {"engine_v12_heavy", "heavy_tracked_v12", 12, 520, 2200, 400, 0.70f},
      {"engine_v12_diesel", "heavy_tracked_v12", 12, 560, 2350, 460, 0.68f},
      {"engine_v8_medium", "medium_tracked_v8", 8, 680, 2750, 740, 0.45f},
      {"engine_twin_v8_light", "medium_tracked_v8", 8, 760, 3100, 880, 0.36f},
      {"engine_radial_fast_td", "medium_tracked_v8", 9, 720, 2900, 820, 0.42f},
      {"engine_inline_light", "wheeled_recon_6cyl", 6, 800, 3400, 1080, 0.28f},
      {"engine_6cyl_armored_car", "wheeled_recon_6cyl", 6, 760, 3300, 1020, 0.24f},
      {"engine_4cyl_scout", "wheeled_recon_6cyl", 4, 840, 3800, 1220, 0.22f},
      {"engine_halftrack_6cyl", "halftrack_6cyl", 6, 700, 2900, 860, 0.44f},
      {"engine_6cyl_truck", "heavy_diesel_transport", 6, 600, 2400, 560, 0.65f},
      {"engine_6cyl_truck_heavy", "heavy_diesel_transport", 6, 560, 2250, 490, 0.74f},
      {"engine_diesel_torque", "heavy_diesel_transport", 6, 540, 2150, 440, 0.78f},
      {"engine_4cyl_utility", "light_utility_4cyl", 4, 850, 4200, 1360, 0.18f},
  };
  for (const auto& e : engines) {
    auto prof = reg.resolve(e.base_profile);
    prof.cylinders = e.cyl;
    prof.idle_rpm = e.idle_rpm;
    prof.max_rpm = e.max_rpm;
    prof.exhaust_cutoff_hz = e.cutoff;
    prof.mechanical_clatter = e.clatter;
    std::vector<GeneratedClipSpec> clips;
    clips.push_back({"engine_idle", "engine_idle.wav",
                     render_vehicle_clip(prof, e.idle_rpm, 0.12f, 0.0f, 0.0f,
                                         iae::TerrainSurface::Asphalt, 0.65f, 0, ++seed_seq),
                     true});
    clips.push_back({"engine_load_high", "engine_load_high.wav",
                     render_vehicle_clip(prof, e.max_rpm * 0.78f, 0.88f, 0.0f, 0.0f,
                                         iae::TerrainSurface::Asphalt, 0.65f, 0, ++seed_seq),
                     true});
    summaries.push_back(write_sound_package(
        output_dir, "engines", e.id, seed_seq,
        {{"engine_id", e.id}, {"cylinders", e.cyl}, {"idle_rpm", e.idle_rpm}, {"max_rpm", e.max_rpm}},
        clips));
  }

  // =========================================================================
  // 2. Transmission profiles (Target: 6)
  // =========================================================================
  const std::vector<std::pair<const char*, float>> trans_specs = {
      {"trans_heavy_planetary", 360.0f}, {"trans_medium_synchro", 500.0f},
      {"trans_light_manual", 660.0f},    {"trans_halftrack_dual", 540.0f},
      {"trans_truck_split", 430.0f},     {"trans_engineering_hydro", 320.0f},
  };
  for (const auto& [tid, hz] : trans_specs) {
    auto prof = reg.resolve("medium_tracked_v8");
    prof.track_clatter_gain = 0.0f;
    prof.wheel_roll_gain = 0.0f;
    prof.terrain_interaction_gain = 0.0f;
    prof.trans_whine_gain = 0.95f;
    prof.trans_whine_base_hz = hz;
    std::vector<GeneratedClipSpec> clips;
    clips.push_back({"transmission_loop", "transmission_loop.wav",
                     render_vehicle_clip(prof, 1800.0f, 0.6f, 10.0f, 0.0f,
                                         iae::TerrainSurface::Asphalt, 0.55f, 1, ++seed_seq),
                     true});
    summaries.push_back(write_sound_package(output_dir, "transmissions", tid, seed_seq,
                                            {{"whine_base_hz", hz}}, clips));
  }

  // =========================================================================
  // 3. Tracked locomotion profiles (Target: 6)
  // =========================================================================
  const std::vector<std::pair<const char*, float>> track_specs = {
      {"tracks_heavy_steel", 0.19f},  {"tracks_medium_cleat", 0.15f},
      {"tracks_light_fast", 0.12f},   {"tracks_rubber_padded", 0.14f},
      {"tracks_halftrack_band", 0.11f}, {"tracks_engineering_dozer", 0.21f},
  };
  for (const auto& [id, pitch_m] : track_specs) {
    auto prof = reg.resolve("heavy_tracked_v12");
    prof.track_pitch_m = pitch_m;
    prof.trans_whine_gain = 0.0f;
    prof.terrain_interaction_gain = 0.25f;
    std::vector<GeneratedClipSpec> clips;
    clips.push_back({"track_loop", "track_loop.wav",
                     render_vehicle_clip(prof, 1500.0f, 0.5f, 8.5f, 0.0f,
                                         iae::TerrainSurface::DryDirt, 0.60f, 1, ++seed_seq),
                     true});
    summaries.push_back(write_sound_package(output_dir, "tracks", id, seed_seq,
                                            {{"track_pitch_m", pitch_m}}, clips));
  }

  // =========================================================================
  // 4. Wheeled locomotion profiles (Target: 6)
  // =========================================================================
  const std::vector<std::pair<const char*, iae::TerrainSurface>> wheel_specs = {
      {"wheels_armored_asphalt", iae::TerrainSurface::Asphalt},
      {"wheels_armored_gravel", iae::TerrainSurface::Gravel},
      {"wheels_truck_dirt", iae::TerrainSurface::DryDirt},
      {"wheels_truck_mud", iae::TerrainSurface::Mud},
      {"wheels_utility_cobble", iae::TerrainSurface::Cobblestone},
      {"wheels_multi_axle_snow", iae::TerrainSurface::Snow},
  };
  for (const auto& [id, surf] : wheel_specs) {
    auto prof = reg.resolve("wheeled_recon_6cyl");
    prof.trans_whine_gain = 0.0f;
    std::vector<GeneratedClipSpec> clips;
    clips.push_back({"wheel_loop", "wheel_loop.wav",
                     render_vehicle_clip(prof, 1700.0f, 0.4f, 12.0f, 0.0f, surf, 0.60f, 1, ++seed_seq),
                     true});
    summaries.push_back(write_sound_package(
        output_dir, "wheels", id, seed_seq,
        {{"surface", iae::terrain_surface_name(surf)}}, clips));
  }

  // =========================================================================
  // 5. Mechanical articulation effects (Target: 20)
  // =========================================================================
  for (int i = 0; i < 20; ++i) {
    auto prof = reg.resolve(i % 2 == 0 ? "heavy_tracked_v12" : "medium_tracked_v8");
    prof.turret_motor_hz = 130.0f + static_cast<float>(i) * 18.0f;
    prof.elevation_motor_hz = 210.0f + static_cast<float>(i) * 20.0f;
    const std::string id = "mech_articulation_" + std::to_string(i + 1);
    const bool is_loop = (i < 12);
    iae::streaming::WavData wav;
    if (is_loop) {
      wav = render_vehicle_clip(prof, 700.0f, 0.0f, 0.0f, 0.85f + 0.05f * i,
                                iae::TerrainSurface::Asphalt, 0.45f, 2, ++seed_seq);
    } else {
      // Transient hatch / gear shift / mechanical stop clanks
      iae::vehicles::VehicleAudioVoice v;
      v.init(++seed_seq, prof, static_cast<float>(kFactorySampleRate));
      if (i % 3 == 0) v.trigger_gear_shift(1, 2);
      else if (i % 3 == 1) v.trigger_mechanical_stop(iae::ArticulationKind::TurretSlew);
      else v.trigger_hatch_or_door(iae::ArticulationKind::Hatch, (i % 2) == 0);
      wav.sample_rate = kFactorySampleRate;
      wav.channels = 1;
      wav.samples.resize(kFactorySampleRate / 3);
      for (size_t f = 0; f < wav.samples.size(); ++f) wav.samples[f] = v.render_sample(false, 0.2f).mechanical;
    }
    std::vector<GeneratedClipSpec> clips = {{"mechanical", id + ".wav", std::move(wav), is_loop}};
    summaries.push_back(write_sound_package(output_dir, "mechanical", id, seed_seq,
                                            {{"variant_index", i + 1}, {"loopable", is_loop}}, clips));
  }

  // Helper to render one-shot EffectsAudioEngine clip cleanly
  auto render_fx_oneshot = [](float duration_sec, auto&& trigger_fn) {
    iae::effects::EffectsAudioEngine fx;
    fx.init(static_cast<float>(kFactorySampleRate));
    trigger_fn(fx);
    iae::ListenerState lst{};
    lst.position = {0.0f, 2.0f, 0.0f};
    fx.prepare_block(lst, iae::OutputLayout::StereoSpeakers, 1.0f,
                     [](const iae::Vec3&) { return 0.0f; });
    const uint32_t frames = static_cast<uint32_t>(duration_sec * kFactorySampleRate);
    iae::streaming::WavData wav;
    wav.sample_rate = kFactorySampleRate;
    wav.channels = 1;
    wav.samples.resize(frames);
    for (uint32_t f = 0; f < frames; ++f) {
      float fxl = 0, fxr = 0, el = 0, er = 0, ul = 0, ur = 0;
      fx.render_sample(0.0f, fxl, fxr, el, er, ul, ur);
      wav.samples[f] = 0.5f * ((fxl + fxr) + (el + er) + (ul + ur));
    }
    return wav;
  };

  // =========================================================================
  // 6. Gameplay discharge effects (Target: 20)
  // =========================================================================
  for (int i = 0; i < 20; ++i) {
    const std::string id = "discharge_profile_" + std::to_string(i + 1);
    const int cal = i % 4;
    const float inten = 0.75f + 0.12f * (i % 5);
    auto wav = render_fx_oneshot(0.65f, [&](iae::effects::EffectsAudioEngine& fx) {
      fx.trigger_discharge(static_cast<uint32_t>(i + 1), {8.0f + (i % 4), 2.0f, 0.0f},
                           {1.0f, 0.0f, 0.0f}, cal, inten);
    });
    std::vector<GeneratedClipSpec> clips = {{"discharge", id + ".wav", std::move(wav), false}};
    summaries.push_back(write_sound_package(output_dir, "effects", id, ++seed_seq,
                                            {{"kind", "discharge"}, {"caliber_class", cal}}, clips));
  }

  // =========================================================================
  // 7. Impact effects (Target: 30)
  // =========================================================================
  for (int i = 0; i < 30; ++i) {
    const auto surf = static_cast<iae::ImpactSurface>(i % 7);
    const std::string id = "impact_surface_" + std::to_string(i + 1);
    auto wav = render_fx_oneshot(0.55f, [&](iae::effects::EffectsAudioEngine& fx) {
      fx.trigger_impact(static_cast<uint32_t>(100 + i), {6.0f + (i % 3), 1.5f, 0.0f}, surf,
                        0.75f + 0.1f * (i % 4));
    });
    std::vector<GeneratedClipSpec> clips = {{"impact", id + ".wav", std::move(wav), false}};
    summaries.push_back(write_sound_package(output_dir, "effects", id, ++seed_seq,
                                            {{"kind", "impact"}, {"surface_index", i % 7}}, clips));
  }

  // =========================================================================
  // 8. Explosion effects (Target: 15)
  // =========================================================================
  for (int i = 0; i < 15; ++i) {
    const auto yld = static_cast<iae::ExplosionYield>(i % 4);
    const std::string id = "explosion_profile_" + std::to_string(i + 1);
    auto wav = render_fx_oneshot(1.10f, [&](iae::effects::EffectsAudioEngine& fx) {
      fx.trigger_explosion(static_cast<uint32_t>(200 + i), {14.0f + (i % 5) * 3.0f, 1.0f, 0.0f},
                           yld, 0.85f + 0.1f * (i % 3));
    });
    std::vector<GeneratedClipSpec> clips = {{"explosion", id + ".wav", std::move(wav), false}};
    summaries.push_back(write_sound_package(output_dir, "explosions", id, ++seed_seq,
                                            {{"yield_class", i % 4}}, clips));
  }

  // =========================================================================
  // 9. Fire and damage effects (Target: 20)
  // =========================================================================
  for (int i = 0; i < 20; ++i) {
    const auto fk = static_cast<iae::FireKind>(i % 4);
    const std::string id = "fire_damage_" + std::to_string(i + 1);
    auto wav = render_fx_oneshot(0.65f, [&](iae::effects::EffectsAudioEngine& fx) {
      fx.start_or_update_fire(static_cast<uint32_t>(300 + i), {4.0f, 1.5f, 0.0f}, fk,
                              0.8f + 0.1f * (i % 3));
    });
    std::vector<GeneratedClipSpec> clips = {{"fire_loop", id + ".wav", std::move(wav), true}};
    summaries.push_back(write_sound_package(output_dir, "effects", id, ++seed_seq,
                                            {{"kind", "fire_damage"}, {"fire_kind", i % 4}}, clips));
  }

  // =========================================================================
  // 10. Environmental soundscapes (Target: 12)
  // =========================================================================
  for (int i = 0; i < 12; ++i) {
    const auto sk = static_cast<iae::SoundscapeKind>(i % 10);
    const std::string id = "soundscape_" + std::to_string(i + 1);
    iae::environment::EnvironmentAudioEngine env;
    env.init(static_cast<float>(kFactorySampleRate));
    env.set_soundscape(sk);
    iae::environment::WeatherAudioState ws{};
    ws.wind_speed_mps = 4.0f + static_cast<float>(i % 5) * 2.5f;
    ws.time_of_day_hours = (i >= 10) ? 23.0f : 13.0f;
    env.set_weather(ws);

    const uint32_t frames = static_cast<uint32_t>(0.70f * kFactorySampleRate);
    iae::streaming::WavData wav;
    wav.sample_rate = kFactorySampleRate;
    wav.channels = 2;
    wav.samples.resize(static_cast<size_t>(frames) * 2);
    for (uint32_t f = 0; f < frames; ++f) {
      float el = 0, er = 0, wl = 0, wr = 0;
      env.render_sample(1.0f, 18000.0f, el, er, wl, wr);
      wav.samples[f * 2] = el + wl * 0.5f;
      wav.samples[f * 2 + 1] = er + wr * 0.5f;
    }
    std::vector<GeneratedClipSpec> clips = {{"soundscape_loop", id + ".wav", std::move(wav), true}};
    summaries.push_back(write_sound_package(
        output_dir, "environment", id, ++seed_seq,
        {{"soundscape", iae::soundscape_name(sk)}, {"time_of_day", ws.time_of_day_hours}}, clips));
  }

  // =========================================================================
  // 11. Weather effects (Target: 15)
  // =========================================================================
  for (int i = 0; i < 15; ++i) {
    const std::string id = "weather_layer_" + std::to_string(i + 1);
    iae::environment::EnvironmentAudioEngine env;
    env.init(static_cast<float>(kFactorySampleRate));
    iae::environment::WeatherAudioState ws{};
    ws.wind_speed_mps = 6.0f + static_cast<float>(i % 5) * 4.0f;
    ws.rain_intensity_01 = (i < 12) ? (0.35f + 0.15f * (i % 4)) : 0.15f;
    ws.rain_surface = static_cast<iae::RainSurface>(i % 6);
    env.set_weather(ws);
    if (i >= 12) env.trigger_thunder(0.95f);

    const uint32_t frames = static_cast<uint32_t>(0.65f * kFactorySampleRate);
    iae::streaming::WavData wav;
    wav.sample_rate = kFactorySampleRate;
    wav.channels = 2;
    wav.samples.resize(static_cast<size_t>(frames) * 2);
    for (uint32_t f = 0; f < frames; ++f) {
      float el = 0, er = 0, wl = 0, wr = 0;
      env.render_sample(1.0f, 18000.0f, el, er, wl, wr);
      wav.samples[f * 2] = wl;
      wav.samples[f * 2 + 1] = wr;
    }
    const bool is_loop = (i < 12);
    std::vector<GeneratedClipSpec> clips = {{"weather", id + ".wav", std::move(wav), is_loop}};
    summaries.push_back(write_sound_package(
        output_dir, "environment", id, ++seed_seq,
        {{"rain_surface", i % 6}, {"rain_intensity", ws.rain_intensity_01}, {"thunder", i >= 12}},
        clips));
  }

  // =========================================================================
  // 12. Interface sounds (Target: 20)
  // =========================================================================
  for (int i = 0; i < 20; ++i) {
    const std::string id = "ui_cue_" + std::to_string(i + 1);
    auto wav = render_fx_oneshot(0.18f, [&](iae::effects::EffectsAudioEngine& fx) {
      fx.trigger_interface_cue(i, 0.85f);
    });
    std::vector<GeneratedClipSpec> clips = {{"interface", id + ".wav", std::move(wav), false}};
    summaries.push_back(write_sound_package(output_dir, "interface", id, ++seed_seq,
                                            {{"cue_index", i}}, clips));
  }

  // Emit master factory report
  size_t passed_count = 0;
  nlohmann::json cat_counts = nlohmann::json::object();
  nlohmann::json pkgs_json = nlohmann::json::array();
  for (const auto& s : summaries) {
    if (s.passed) ++passed_count;
    cat_counts[s.category] = cat_counts.value(s.category, 0) + 1;
    pkgs_json.push_back({{"category", s.category},
                         {"package_id", s.package_id},
                         {"passed", s.passed},
                         {"file_count", s.file_count},
                         {"peak_dbfs", s.peak_dbfs},
                         {"lufs_approx", s.lufs_approx}});
  }

  nlohmann::json report = {
      {"generator", "iae_asset_factory v0.1.0"},
      {"total_packages", summaries.size()},
      {"passed_packages", passed_count},
      {"failed_packages", summaries.size() - passed_count},
      {"category_counts", cat_counts},
      {"packages", pkgs_json},
  };
  std::ofstream rf(report_path);
  rf << report.dump(2) << "\n";

  std::cout << "IAE Asset Factory generated " << summaries.size() << " sound packages ("
            << passed_count << " passed, " << (summaries.size() - passed_count) << " failed).\n"
            << "Report written to: " << report_path << "\n";
  return (passed_count == summaries.size()) ? 0 : 1;
}
