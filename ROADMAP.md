# Ironfield Audio Engine — Development Roadmap

| Phase | Milestone | Status | Verification Artifact |
|---|---|---|---|
| **Phase 0** | Host audio audit, technology evaluation, repo bootstrap, schemas & integration contract | **Completed** | `ARCHITECTURE.md`, `INTEGRATION_CONTRACT.md`, `schemas/*.json` |
| **Phase 1** | Real-time lock-free core, SPSC event queue, WAV streaming/cache, DSP primitives, hierarchical bus mixer, 3D spatializer & binaural HRTF, native PipeWire/Pulse + ALSA `dlopen` + Offline backends | **Completed** | `src/core/`, `src/dsp/`, `src/mixer/`, `src/spatial/`, `src/streaming/` |
| **Phase 2** | Data-driven vehicle sound profiles, 5 engine archetypes (start/stop/idle/load/gears/damage), transmission, tracks/wheels, suspension, brakes, independent articulation audio | **Completed** | `src/vehicles/`, `profiles/*.json`, CTest case 1 & 6 |
| **Phase 3** | 10-surface terrain crossfading, 9-mode camera perspective acoustics, ray-proxy occlusion & destructible building updates, 4-ch Hadamard FDN reverb/zones, propagation delay, 10 evolving soundscapes, dynamic weather & 6 rain surfaces | **Completed** | `src/acoustics/`, `src/environment/`, CTest cases 8, 9, 10 |
| **Phase 4** | Layered gameplay discharges/flybys/impacts, multi-layer explosions with brickwall limiter, state-driven fire/damage emitters, fictional crew/radio dialogue with subtitles & priority interruption | **Completed** | `src/effects/`, `src/dialogue/`, CTest cases 4 & 11 |
| **Phase 5** | Large-scale source virtualization (100 / 1,000 / 10,000 logical sources), 8-sector spatial clustering, category budgets, priority hysteresis | **Completed** | `src/spatial/virtualizer.*`, `reports/virtualization_benchmark.json` |
| **Phase 6** | Offline Audio Asset Factory, loop crossfading, loudness/spectral QA, 183 validated sound packages across 12 categories, Ironfield & IAF interoperability gap scanner | **Completed** | `tools/`, `reports/asset_library_report.json`, `reports/package_validation.json`, `reports/interop_audio_gaps.json` |
| **Phase 7** | Standalone synthetic moving-vehicle demo (live PipeWire & offline WAV), graphical Audio Laboratory (SDL3 + OpenGL3 + Dear ImGui), Release + ASan/UBSan verification | **Completed** | `iae_demo`, `iae_audio_lab`, `reports/demo_mix.wav`, `reports/VERIFICATION_REPORT.md` |
| **Phase 8 (Next / Coordinated)** | Direct integration bridge inside `../ironfield` once coordinated with simulation engine agents, optional FFmpeg Opus runtime transcoding & offline CUDA batch spectral acceleration | **Planned** | Coordinated PR in `../ironfield` |
