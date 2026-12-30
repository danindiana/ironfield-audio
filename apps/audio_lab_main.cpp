#include "core/audio_engine.hpp"
#include "dsp/dsp_primitives.hpp"

#include <SDL3/SDL.h>
#include <SDL3/SDL_opengl.h>
#include <imgui.h>
#include <imgui_impl_opengl3.h>
#include <imgui_impl_sdl3.h>

#include <array>
#include <cmath>
#include <complex>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  int smoke_frames = -1;
  bool offline_audio = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--smoke-frames" && i + 1 < argc) {
      try {
        smoke_frames = std::max(1, std::stoi(argv[++i]));
      } catch (const std::exception&) {
        std::cerr << "Invalid --smoke-frames value\n";
        return 1;
      }
    } else if (a == "--offline") {
      offline_audio = true;
    }
  }

  if (!SDL_Init(SDL_INIT_VIDEO)) {
    std::cerr << "SDL_Init(VIDEO) failed: " << SDL_GetError() << "\n";
    return 1;
  }

  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

  SDL_Window* window = SDL_CreateWindow("Ironfield Audio Laboratory (IAE v0.1)", 1380, 860,
                                        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE);
  if (!window) {
    std::cerr << "SDL_CreateWindow failed: " << SDL_GetError() << "\n";
    SDL_Quit();
    return 1;
  }
  SDL_GLContext gl_ctx = SDL_GL_CreateContext(window);
  if (!gl_ctx) {
    std::cerr << "SDL_GL_CreateContext failed: " << SDL_GetError() << "\n";
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }
  SDL_GL_MakeCurrent(window, gl_ctx);
  SDL_GL_SetSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  ImGui_ImplSDL3_InitForOpenGL(window, gl_ctx);
  ImGui_ImplOpenGL3_Init("#version 130");

  // Initialize IAE AudioEngine
  iae::AudioEngine engine;
  iae::EngineConfig cfg{};
  cfg.sample_rate = 48000;
  cfg.block_frames = 256;
  cfg.backend = offline_audio ? iae::core::DeviceBackend::Offline : iae::core::DeviceBackend::AutoLinux;
  cfg.profiles_dir = "profiles";
  std::string err;
  engine.initialize(cfg, &err);

  const auto profile_ids = engine.profile_registry().list_profile_ids();
  int selected_profile = 0;
  uint64_t seq = 0;
  auto spawn_selected_vehicle = [&](int idx) {
    iae::AudioEvent rm{};
    rm.sequence_id = ++seq;
    rm.type = iae::AudioEventType::EntityRemoved;
    rm.entity_id = 1;
    engine.push_event(rm);

    iae::AudioEvent sp{};
    sp.sequence_id = ++seq;
    sp.type = iae::AudioEventType::EntitySpawned;
    sp.entity_id = 1;
    sp.position = {0.0f, 0.0f, 0.0f};
    sp.forward = {1.0f, 0.0f, 0.0f};
    sp.flags = 1;
    if (!profile_ids.empty()) {
      iae::set_event_profile(sp, profile_ids[static_cast<size_t>(idx) % profile_ids.size()].c_str());
    }
    engine.push_event(sp);
  };
  spawn_selected_vehicle(selected_profile);

  // Interactive laboratory state
  float rpm = 820.0f;
  float engine_load = 0.25f;
  float throttle = 0.25f;
  float speed_mps = 4.0f;
  float brake = 0.0f;
  float engine_damage = 0.0f;
  int gear = 1;
  int terrain_idx = 0;
  float turret_speed = 0.0f;
  float elev_speed = 0.0f;
  int cam_mode = static_cast<int>(iae::CameraPerspective::ThirdPersonChase);
  float hatch_open = 0.0f;
  float listener_dist = 12.0f;
  float listener_az_deg = 25.0f;
  float listener_elev_deg = 12.0f;
  float manual_occ = 0.0f;
  int reverb_preset = 0;
  int soundscape_idx = 0;
  float wind_mps = 5.0f;
  float rain_intensity = 0.0f;
  int rain_surf = 0;
  float shelter = 0.0f;
  int layout_idx = 1;  // HeadphonesHRTF
  int dr_preset = 1;   // Balanced
  bool reduced_transients = false;
  bool fire_active = false;
  std::array<float, iae::kBusCount> ui_bus_gains{};
  std::array<bool, iae::kBusCount> ui_bus_mutes{};
  for (size_t b = 0; b < iae::kBusCount; ++b) {
    ui_bus_gains[b] = (b == static_cast<size_t>(iae::BusId::Music)) ? 0.65f : 1.0f;
    ui_bus_mutes[b] = false;
  }

  std::array<float, iae::AudioEngine::kWaveformScopeSize> scope{};
  std::array<float, iae::AudioEngine::kWaveformScopeSize / 2> spectrum_db{};
  std::array<std::complex<float>, iae::AudioEngine::kWaveformScopeSize> fft_scratch{};
  std::array<float, 512> offline_sink{};

  int last_soundscape_sent = -1;
  bool prev_turret_moving = false;
  bool prev_elev_moving = false;

  bool running = true;
  int frame_count = 0;
  while (running) {
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
      ImGui_ImplSDL3_ProcessEvent(&ev);
      if (ev.type == SDL_EVENT_QUIT) running = false;
    }
    if (smoke_frames > 0 && frame_count >= smoke_frames) running = false;

    // Push live vehicle, listener & weather controls into lock-free event queue
    {
      iae::AudioEvent e{};
      e.sequence_id = ++seq;
      e.type = iae::AudioEventType::EngineStateUpdated;
      e.entity_id = 1;
      e.f0 = rpm;
      e.f3 = engine_load;
      e.f4 = throttle;
      e.f5 = engine_damage;
      e.f6 = 0.35f;
      engine.push_event(e);

      iae::AudioEvent m{};
      m.sequence_id = ++seq;
      m.type = iae::AudioEventType::VehicleMotionUpdated;
      m.entity_id = 1;
      m.position = {0.0f, 0.0f, 0.0f};
      m.forward = {1.0f, 0.0f, 0.0f};
      m.velocity = {speed_mps, 0.0f, 0.0f};
      m.f0 = speed_mps;
      m.f1 = speed_mps;
      m.f2 = speed_mps;
      m.f3 = brake;
      m.f6 = rain_intensity;
      engine.push_event(m);

      iae::AudioEvent tr{};
      tr.sequence_id = ++seq;
      tr.type = iae::AudioEventType::TerrainMaterialChanged;
      tr.entity_id = 1;
      tr.i0 = terrain_idx;
      tr.f4 = rain_intensity;
      engine.push_event(tr);

      const bool turret_moving = std::fabs(turret_speed) > 0.01f;
      if (turret_moving || prev_turret_moving) {
        iae::AudioEvent at{};
        at.sequence_id = ++seq;
        at.type = turret_moving ? iae::AudioEventType::ArticulationStarted
                                : iae::AudioEventType::ArticulationStopped;
        at.entity_id = 1;
        at.i0 = static_cast<int32_t>(iae::ArticulationKind::TurretSlew);
        at.f2 = turret_speed;
        engine.push_event(at);
        prev_turret_moving = turret_moving;
      }

      const bool elev_moving = std::fabs(elev_speed) > 0.01f;
      if (elev_moving || prev_elev_moving) {
        iae::AudioEvent ae{};
        ae.sequence_id = ++seq;
        ae.type = elev_moving ? iae::AudioEventType::ArticulationStarted
                              : iae::AudioEventType::ArticulationStopped;
        ae.entity_id = 1;
        ae.i0 = static_cast<int32_t>(iae::ArticulationKind::EquipmentElevation);
        ae.f2 = elev_speed;
        engine.push_event(ae);
        prev_elev_moving = elev_moving;
      }

      const float az = listener_az_deg * iae::kPi / 180.0f;
      const float el = listener_elev_deg * iae::kPi / 180.0f;
      iae::AudioEvent lv{};
      lv.sequence_id = ++seq;
      lv.type = iae::AudioEventType::ListenerChanged;
      lv.entity_id = 1;
      lv.i0 = cam_mode;
      lv.f0 = hatch_open;
      lv.f7 = shelter;
      lv.position = {std::cos(el) * std::cos(az) * listener_dist,
                     std::max(1.2f, std::sin(el) * listener_dist + 1.5f),
                     std::cos(el) * std::sin(az) * listener_dist};
      lv.forward = iae::normalize_safe(iae::Vec3{0.0f, 1.5f, 0.0f} - lv.position);
      lv.up = {0.0f, 1.0f, 0.0f};
      engine.push_event(lv);

      iae::AudioEvent wv{};
      wv.sequence_id = ++seq;
      wv.type = iae::AudioEventType::WeatherStateChanged;
      wv.f0 = wind_mps;
      wv.f2 = rain_intensity;
      wv.f4 = rain_intensity;
      wv.f5 = 14.0f;
      wv.f6 = 16.0f;
      wv.f7 = shelter;
      wv.i0 = rain_surf;
      engine.push_event(wv);
    }

    engine.set_manual_occlusion_override(manual_occ);
    if (soundscape_idx != last_soundscape_sent) {
      engine.post_soundscape(static_cast<iae::SoundscapeKind>(soundscape_idx));
      last_soundscape_sent = soundscape_idx;
    }

    if (offline_audio) {
      engine.render_offline_block(offline_sink.data(), 256);
    }

    engine.copy_scope_waveform(scope);
    iae::dsp::compute_magnitude_spectrum_db(scope.data(), scope.size(), spectrum_db.data(),
                                            fft_scratch.data());
    const auto tel = engine.telemetry();
    const auto sub = engine.latest_subtitle();

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();

    // Panel 1: Vehicle Powertrain, Terrain & Articulation
    ImGui::SetNextWindowPos({12, 12}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({430, 520}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Vehicle & Mechanical Controls");
    if (!profile_ids.empty()) {
      if (ImGui::BeginCombo("Vehicle Profile", profile_ids[selected_profile].c_str())) {
        for (int i = 0; i < static_cast<int>(profile_ids.size()); ++i) {
          if (ImGui::Selectable(profile_ids[i].c_str(), i == selected_profile)) {
            selected_profile = i;
            spawn_selected_vehicle(selected_profile);
          }
        }
        ImGui::EndCombo();
      }
    }
    if (ImGui::Button("Start Engine")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::EngineStarted; ev.entity_id = 1;
      engine.push_event(ev);
    }
    ImGui::SameLine();
    if (ImGui::Button("Stop Engine")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::EngineStopped; ev.entity_id = 1;
      engine.push_event(ev);
    }
    ImGui::SliderFloat("Engine RPM", &rpm, 450.0f, 3800.0f);
    ImGui::SliderFloat("Engine Load", &engine_load, 0.0f, 1.0f);
    ImGui::SliderFloat("Throttle", &throttle, 0.0f, 1.0f);
    ImGui::SliderFloat("Speed (m/s)", &speed_mps, 0.0f, 22.0f);
    ImGui::SliderFloat("Brake", &brake, 0.0f, 1.0f);
    ImGui::SliderFloat("Engine Damage", &engine_damage, 0.0f, 1.0f);
    if (ImGui::SliderInt("Gear", &gear, -1, 6)) {
      iae::AudioEvent g{}; g.sequence_id = ++seq; g.type = iae::AudioEventType::GearChanged;
      g.entity_id = 1; g.i1 = gear; engine.push_event(g);
    }
    static const char* kTerrains[10] = {"Grass", "Dry Dirt", "Mud", "Gravel", "Asphalt",
                                        "Cobblestone", "Sand", "Snow", "Shallow Water", "Rubble"};
    ImGui::Combo("Terrain Material", &terrain_idx, kTerrains, 10);
    ImGui::Separator();
    ImGui::SliderFloat("Turret Slew (rad/s)", &turret_speed, -1.8f, 1.8f);
    ImGui::SliderFloat("Elevation (rad/s)", &elev_speed, -1.0f, 1.0f);
    if (ImGui::Button("Toggle Hatch Clank")) {
      iae::AudioEvent h{}; h.sequence_id = ++seq; h.type = iae::AudioEventType::ArticulationStarted;
      h.entity_id = 1; h.i0 = static_cast<int32_t>(iae::ArticulationKind::Hatch); h.flags = 1;
      engine.push_event(h);
    }
    ImGui::SameLine();
    if (ImGui::Button("Hit Mechanical Stop")) {
      iae::AudioEvent s{}; s.sequence_id = ++seq; s.type = iae::AudioEventType::ArticulationStopped;
      s.entity_id = 1; s.i0 = 0; s.flags = 1; engine.push_event(s);
    }
    ImGui::End();

    // Panel 2: Camera Perspective, Spatial Listener, Acoustics & Weather
    ImGui::SetNextWindowPos({454, 12}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({430, 520}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Acoustics, Camera & Weather");
    static const char* kCams[9] = {"First-Person Driver", "Commander", "Equipment Operator",
                                   "First-Person Obs", "Third-Person Chase", "External Orbit",
                                   "Elevated Follow", "Free Observer", "Tactical Overhead"};
    ImGui::Combo("Camera Mode", &cam_mode, kCams, 9);
    ImGui::SliderFloat("Commander Hatch Open", &hatch_open, 0.0f, 1.0f);
    ImGui::SliderFloat("Listener Distance (m)", &listener_dist, 1.5f, 180.0f);
    ImGui::SliderFloat("Listener Azimuth (deg)", &listener_az_deg, -180.0f, 180.0f);
    ImGui::SliderFloat("Listener Elevation (deg)", &listener_elev_deg, -10.0f, 80.0f);
    ImGui::SliderFloat("Occlusion", &manual_occ, 0.0f, 0.95f);

    static const char* kReverbs[4] = {"Open Field (0.7s)", "Forest (0.55s)", "Urban Courtyard (1.6s)", "Concrete Interior (2.3s)"};
    if (ImGui::Combo("Reverb Preset", &reverb_preset, kReverbs, 4)) {
      iae::acoustics::AcousticZone z{};
      z.zone_id = 0; z.radius_m = 100000.0f; z.active = true;
      if (reverb_preset == 0) { z.reverb_t60_sec = 0.72f; z.reverb_damping_01 = 0.45f; z.early_reflections = 0.14f; }
      else if (reverb_preset == 1) { z.reverb_t60_sec = 0.55f; z.reverb_damping_01 = 0.65f; z.early_reflections = 0.18f; }
      else if (reverb_preset == 2) { z.reverb_t60_sec = 1.65f; z.reverb_damping_01 = 0.30f; z.early_reflections = 0.42f; }
      else { z.reverb_t60_sec = 2.35f; z.reverb_damping_01 = 0.22f; z.early_reflections = 0.55f; }
      engine.post_reverb_zone(z);
    }

    ImGui::Separator();
    static const char* kScapes[10] = {"Open Field", "Forest", "Village", "Urban", "Industrial",
                                      "River", "Lake", "Marsh", "Agricultural", "Snowfield"};
    ImGui::Combo("Soundscape", &soundscape_idx, kScapes, 10);
    ImGui::SliderFloat("Wind Speed (m/s)", &wind_mps, 0.0f, 28.0f);
    ImGui::SliderFloat("Rain Intensity", &rain_intensity, 0.0f, 1.0f);
    static const char* kRainSurf[6] = {"Vehicle Metal", "Windows", "Soil", "Water", "Roofs", "Vegetation"};
    ImGui::Combo("Rain Surface", &rain_surf, kRainSurf, 6);
    ImGui::SliderFloat("Shelter", &shelter, 0.0f, 1.0f);
    if (ImGui::Button("Trigger Thunder")) engine.post_thunder(0.95f);

    ImGui::Separator();
    ImGui::Text("Gameplay Effect & Dialogue Previews:");
    if (ImGui::Button("Cannon Discharge")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::GameplayDischarge;
      ev.position = {3.0f, 2.0f, 0.0f}; ev.i0 = 3; ev.f0 = 1.0f; engine.push_event(ev);
    }
    ImGui::SameLine();
    if (ImGui::Button("Metal Impact")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::GameplayImpact;
      ev.position = {5.0f, 1.5f, 2.0f}; ev.i0 = static_cast<int32_t>(iae::ImpactSurface::Metallic); ev.f0 = 1.0f;
      engine.push_event(ev);
    }
    ImGui::SameLine();
    if (ImGui::Button("Explosion")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::ExplosionVisualCreated;
      ev.position = {18.0f, 1.0f, -6.0f}; ev.i0 = static_cast<int32_t>(iae::ExplosionYield::Large); ev.f0 = 1.1f;
      engine.push_event(ev);
    }
    if (ImGui::Button(fire_active ? "Extinguish Fire" : "Ignite Vehicle Fire")) {
      fire_active = !fire_active;
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.entity_id = 1;
      ev.type = fire_active ? iae::AudioEventType::VehicleIgnited : iae::AudioEventType::VehicleFireExtinguished;
      ev.position = {0.0f, 1.5f, 0.0f}; ev.i0 = static_cast<int32_t>(iae::FireKind::BurningVehicle); ev.f0 = 0.9f;
      engine.push_event(ev);
    }
    ImGui::SameLine();
    if (ImGui::Button("Crew Radio Callout")) {
      iae::AudioEvent ev{}; ev.sequence_id = ++seq; ev.type = iae::AudioEventType::DialogueRequested;
      ev.entity_id = 1; ev.i0 = 2; ev.flags = 3;
      iae::set_event_profile(ev, "Commander-1"); iae::set_event_tag(ev, "engine_warn");
      engine.push_event(ev);
    }
    if (sub.active) {
      ImGui::TextColored({1.0f, 0.88f, 0.35f, 1.0f}, "[%s] %s", sub.speaker_id, sub.text);
    }
    ImGui::End();

    // Panel 3: Hierarchical Mixer & Accessibility
    ImGui::SetNextWindowPos({896, 12}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({470, 520}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Dynamic Mixer & Accessibility");
    static const char* kLayouts[3] = {"Stereo Speakers", "Headphones (HRTF)", "Mono (Accessible)"};
    static const char* kDr[4] = {"Full Cinema", "Balanced", "Night Mode", "Hearing Accessible"};
    bool acc_changed = false;
    acc_changed |= ImGui::Combo("Output Layout", &layout_idx, kLayouts, 3);
    acc_changed |= ImGui::Combo("Dynamic Range", &dr_preset, kDr, 4);
    acc_changed |= ImGui::Checkbox("Reduced Transient Intensity", &reduced_transients);
    if (acc_changed) {
      iae::mixer::AccessibilitySettings as{};
      as.output_layout = static_cast<iae::OutputLayout>(layout_idx);
      as.dynamic_range = static_cast<iae::DynamicRangePreset>(dr_preset);
      as.reduced_transient_intensity = reduced_transients;
      engine.post_accessibility(as);
    }
    ImGui::Separator();
    for (size_t b = 0; b < iae::kBusCount; ++b) {
      const auto id = static_cast<iae::BusId>(b);
      ImGui::PushID(static_cast<int>(b));
      bool changed = false;
      changed |= ImGui::Checkbox("##m", &ui_bus_mutes[b]);
      ImGui::SameLine();
      changed |= ImGui::SliderFloat(iae::bus_name(id), &ui_bus_gains[b], 0.0f, 2.0f);
      if (changed) {
        engine.post_bus_control(id, ui_bus_gains[b], ui_bus_mutes[b]);
      }
      ImGui::PopID();
    }
    ImGui::End();

    // Panel 4: Waveform, FFT Spectrum & Real-Time Performance Telemetry
    ImGui::SetNextWindowPos({12, 544}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({1354, 300}, ImGuiCond_FirstUseEver);
    ImGui::Begin("Waveform, Spectrum & Real-Time Diagnostics");
    ImGui::Text("Backend: %s | Callback Avg: %.1f us (Max: %.1f us / Budget: %.1f us) | CPU: %.2f%% | Misses: %llu | Underruns: %llu",
                engine.device().active_driver_name().c_str(), tel.callback_avg_us, tel.callback_max_us,
                tel.callback_budget_us, tel.cpu_load_percent,
                static_cast<unsigned long long>(tel.deadline_misses),
                static_cast<unsigned long long>(tel.underrun_count));
    ImGui::Text("Sources: Logical=%u | Full=%u | Inter=%u | Clusters=%u | Transients=%u | Peak L/R: %.2f / %.2f | Limiter GR: %.1f dB | T60: %.2f s",
                tel.logical_sources, tel.full_fidelity_voices, tel.intermediate_voices,
                tel.clustered_ambience_voices, tel.active_transient_voices,
                tel.master_peak_l, tel.master_peak_r, tel.limiter_gain_reduction_db,
                tel.active_reverb_t60_sec);

    ImGui::PlotLines("Master Waveform", scope.data(), static_cast<int>(scope.size()), 0, nullptr,
                     -1.0f, 1.0f, {650, 180});
    ImGui::SameLine();
    ImGui::PlotHistogram("FFT Magnitude Spectrum (dBFS)", spectrum_db.data(), 128, 0, nullptr,
                         -90.0f, 0.0f, {650, 180});
    ImGui::End();

    ImGui::Render();
    int w = 0, h = 0;
    SDL_GetWindowSizeInPixels(window, &w, &h);
    glViewport(0, 0, w, h);
    glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    SDL_GL_SwapWindow(window);
    ++frame_count;
  }

  engine.shutdown();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplSDL3_Shutdown();
  ImGui::DestroyContext();
  SDL_GL_DestroyContext(gl_ctx);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return 0;
}
