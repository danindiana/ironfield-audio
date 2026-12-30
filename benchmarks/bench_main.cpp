#include "core/audio_engine.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

namespace {

struct WorkloadResult {
  uint32_t logical_sources = 0;
  uint32_t blocks_rendered = 0;
  double avg_callback_us = 0.0;
  double p95_callback_us = 0.0;
  double max_callback_us = 0.0;
  double budget_us = 5333.33;
  double cpu_load_percent = 0.0;
  uint64_t deadline_misses = 0;
  uint64_t underruns = 0;
  uint32_t full_voices = 0;
  uint32_t inter_voices = 0;
  uint32_t active_clusters = 0;
  uint32_t inactive_virtual = 0;
  double event_push_avg_ns = 0.0;
  uint64_t estimated_memory_bytes = 0;
  float master_peak = 0.0f;
};

WorkloadResult run_workload(uint32_t logical_sources, uint32_t blocks_to_render) {
  iae::AudioEngine engine;
  iae::EngineConfig cfg{};
  cfg.sample_rate = 48000;
  cfg.block_frames = 256;
  cfg.backend = iae::core::DeviceBackend::Offline;
  cfg.enable_propagation_delay = true;
  cfg.max_logical_sources = std::max<size_t>(12000, logical_sources + 64);
  engine.initialize(cfg);

  // Add multiple acoustic zones & building occluders
  iae::acoustics::AcousticZone urban{};
  urban.zone_id = 1; urban.center = {60.0f, 0.0f, 0.0f}; urban.radius_m = 45.0f;
  urban.reverb_t60_sec = 1.6f; urban.reverb_damping_01 = 0.30f; urban.early_reflections = 0.4f;
  urban.active = true;
  engine.acoustics().upsert_zone(urban);

  iae::acoustics::AcousticZone forest{};
  forest.zone_id = 2; forest.center = {-80.0f, 0.0f, 40.0f}; forest.radius_m = 60.0f;
  forest.reverb_t60_sec = 0.55f; forest.forest_attenuation = 0.45f; forest.active = true;
  engine.acoustics().upsert_zone(forest);

  for (uint32_t b = 0; b < 12; ++b) {
    engine.acoustics().update_building_state(
        90000 + b, {25.0f + b * 14.0f, 4.0f, (b % 2 == 0) ? 18.0f : -18.0f}, {5.0f, 5.0f, 5.0f},
        1.0f, false);
  }

  // Spawn 16 nearby physical vehicles via events
  uint64_t seq = 0;
  const char* profiles[3] = {"heavy_tracked_v12", "medium_tracked_v8", "wheeled_recon_6cyl"};
  const uint32_t phys_count = std::min<uint32_t>(16, logical_sources);
  for (uint32_t i = 0; i < phys_count; ++i) {
    iae::AudioEvent ev{};
    ev.sequence_id = ++seq;
    ev.type = iae::AudioEventType::EntitySpawned;
    ev.entity_id = i + 1;
    const float ang = static_cast<float>(i) * (iae::kTwoPi / phys_count);
    const float rad = 14.0f + static_cast<float>(i % 4) * 18.0f;
    ev.position = {std::cos(ang) * rad, 0.0f, std::sin(ang) * rad};
    ev.forward = {1.0f, 0.0f, 0.0f};
    ev.flags = 1;
    iae::set_event_profile(ev, profiles[i % 3]);
    engine.push_event(ev);
  }

  // Register remaining logical sources directly in virtualizer (up to 10,000)
  for (uint32_t i = phys_count; i < logical_sources; ++i) {
    iae::spatial::VirtualSourceState vs{};
    vs.entity_id = i + 1;
    vs.category = (i % 7 == 0) ? iae::spatial::SourceCategory::FireDamage
                               : iae::spatial::SourceCategory::Vehicle;
    const float ang = static_cast<float>(i) * 2.3999632f;  // Golden angle spiral
    const float rad = 35.0f + std::sqrt(static_cast<float>(i)) * 9.5f;
    vs.position = {std::cos(ang) * rad, 0.0f, std::sin(ang) * rad};
    vs.activity_energy = 0.45f + 0.55f * static_cast<float>(i % 10) / 10.0f;
    engine.upsert_virtual_source_direct(vs);
  }

  std::array<float, 256 * 2> out_buf{};
  std::vector<double> block_us;
  block_us.reserve(blocks_to_render);

  // Measure lock-free event push latency + continuous movement + camera transitions + transients
  double total_push_ns = 0.0;
  uint64_t total_pushes = 0;
  float max_peak = 0.0f;

  for (uint32_t blk = 0; blk < blocks_to_render; ++blk) {
    const double t = static_cast<double>(blk) * (256.0 / 48000.0);

    const auto p0 = std::chrono::steady_clock::now();
    // Move vehicles & cycle camera perspective periodically
    for (uint32_t i = 0; i < std::min<uint32_t>(8, phys_count); ++i) {
      iae::AudioEvent mv{};
      mv.sequence_id = ++seq;
      mv.sim_time_sec = t;
      mv.type = iae::AudioEventType::VehicleMotionUpdated;
      mv.entity_id = i + 1;
      const float ang = static_cast<float>(i) * 0.8f + static_cast<float>(t) * 0.4f;
      mv.position = {std::cos(ang) * 28.0f, 0.0f, std::sin(ang) * 28.0f};
      mv.velocity = {-std::sin(ang) * 8.0f, 0.0f, std::cos(ang) * 8.0f};
      mv.forward = iae::normalize_safe(mv.velocity);
      mv.f0 = 8.0f; mv.f1 = 8.0f; mv.f2 = 8.0f;
      engine.push_event(mv);
      ++total_pushes;
    }

    if (blk % 40 == 0) {
      iae::AudioEvent lv{};
      lv.sequence_id = ++seq;
      lv.type = iae::AudioEventType::ListenerChanged;
      lv.entity_id = 1;
      lv.i0 = static_cast<int32_t>((blk / 40) % 9);
      lv.position = {std::sin(static_cast<float>(t)) * 30.0f, 6.0f, std::cos(static_cast<float>(t)) * 20.0f};
      lv.forward = {1.0f, 0.0f, 0.0f};
      lv.up = {0.0f, 1.0f, 0.0f};
      engine.push_event(lv);
      ++total_pushes;
    }
    if (blk % 25 == 0) {
      iae::AudioEvent ex{};
      ex.sequence_id = ++seq;
      ex.sim_time_sec = t;
      ex.type = (blk % 50 == 0) ? iae::AudioEventType::ExplosionVisualCreated
                                : iae::AudioEventType::GameplayImpact;
      ex.position = {35.0f, 1.0f, -15.0f};
      ex.i0 = 1; ex.f0 = 0.9f;
      engine.push_event(ex);
      ++total_pushes;
    }
    const auto p1 = std::chrono::steady_clock::now();
    total_push_ns += std::chrono::duration<double, std::nano>(p1 - p0).count();

    const auto t0 = std::chrono::steady_clock::now();
    engine.render_offline_block(out_buf.data(), 256);
    const auto t1 = std::chrono::steady_clock::now();
    block_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());

    for (float s : out_buf) max_peak = std::max(max_peak, std::fabs(s));
  }

  std::sort(block_us.begin(), block_us.end());
  const double avg = std::accumulate(block_us.begin(), block_us.end(), 0.0) /
                     std::max<size_t>(1, block_us.size());
  const double p95 = block_us[static_cast<size_t>(block_us.size() * 0.95)];
  const double mx = block_us.back();
  const auto tel = engine.telemetry();

  WorkloadResult r{};
  r.logical_sources = logical_sources;
  r.blocks_rendered = blocks_to_render;
  r.avg_callback_us = avg;
  r.p95_callback_us = p95;
  r.max_callback_us = mx;
  r.budget_us = tel.callback_budget_us;
  r.cpu_load_percent = (avg / tel.callback_budget_us) * 100.0;
  r.deadline_misses = tel.deadline_misses;
  r.underruns = tel.underrun_count;
  r.full_voices = tel.full_fidelity_voices;
  r.inter_voices = tel.intermediate_voices;
  r.active_clusters = tel.clustered_ambience_voices;
  r.inactive_virtual = tel.inactive_virtual_sources;
  r.event_push_avg_ns = total_pushes ? (total_push_ns / total_pushes) : 0.0;
  r.estimated_memory_bytes = tel.estimated_memory_bytes;
  r.master_peak = max_peak;
  return r;
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_path = "reports/virtualization_benchmark.json";
  uint32_t blocks = 300;  // ~1.6 s of simulated 48 kHz audio per workload
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--output" && i + 1 < argc) out_path = argv[++i];
    else if (a == "--blocks" && i + 1 < argc) blocks = static_cast<uint32_t>(std::stoul(argv[++i]));
  }

  const std::vector<uint32_t> counts = {100, 1000, 10000};
  nlohmann::json results = nlohmann::json::array();

  std::cout << "=== Ironfield Audio Engine Virtualization Benchmarks (48 kHz, 256-frame block = 5333.3 us budget) ===\n";
  for (uint32_t n : counts) {
    const auto r = run_workload(n, blocks);
    std::cout << "Sources=" << std::setw(5) << r.logical_sources
              << " | avg=" << std::fixed << std::setprecision(1) << std::setw(6) << r.avg_callback_us << " us"
              << " p95=" << std::setw(6) << r.p95_callback_us << " us"
              << " max=" << std::setw(6) << r.max_callback_us << " us"
              << " | CPU=" << std::setprecision(2) << std::setw(5) << r.cpu_load_percent << "%"
              << " | misses=" << r.deadline_misses
              << " | full=" << r.full_voices << " inter=" << r.inter_voices
              << " clusters=" << r.active_clusters << " virt=" << r.inactive_virtual
              << " | peak=" << std::setprecision(3) << r.master_peak << "\n";

    results.push_back({
        {"logical_sources", r.logical_sources},
        {"blocks_rendered", r.blocks_rendered},
        {"avg_callback_us", r.avg_callback_us},
        {"p95_callback_us", r.p95_callback_us},
        {"max_callback_us", r.max_callback_us},
        {"callback_budget_us", r.budget_us},
        {"cpu_load_percent", r.cpu_load_percent},
        {"deadline_misses", r.deadline_misses},
        {"underruns", r.underruns},
        {"full_fidelity_voices", r.full_voices},
        {"intermediate_voices", r.inter_voices},
        {"active_clusters", r.active_clusters},
        {"inactive_virtual_sources", r.inactive_virtual},
        {"event_push_avg_ns", r.event_push_avg_ns},
        {"estimated_memory_bytes", r.estimated_memory_bytes},
        {"master_peak_linear", r.master_peak},
    });
  }

  std::filesystem::path p(out_path);
  if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
  nlohmann::json report = {
      {"benchmark", "iae_virtualization_stress"},
      {"sample_rate_hz", 48000},
      {"block_frames", 256},
      {"note", "Measured synthetic CPU engineering workloads (not guaranteed universal real-time claims)."},
      {"workloads", results},
  };
  std::ofstream f(out_path);
  f << report.dump(2) << "\n";
  std::cout << "Benchmark report saved to: " << out_path << "\n";
  return 0;
}
