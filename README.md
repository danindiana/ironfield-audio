# Ironfield Audio Engine (IAE)

**Procedural, Spatial, and Mechanically Responsive Linux-Native Game Audio Infrastructure for Project Ironfield**

Ironfield Audio Engine (`ironfield-audio`) is an independent, self-contained C++20 real-time audio engine, procedural synthesis library, offline sound asset factory, and interactive Audio Laboratory built for Ubuntu Linux (PipeWire / PulseAudio / ALSA + deterministic offline rendering).

## Core Principles

- **Living Acoustic Simulation:** Multi-layer procedural vehicle engines (ignition, idle, load-dependent combustion harmonics, intake/exhaust, cooling fan, gear shifts, mechanical strain, misfire/damage), differential track clatter, wheel roll, suspension creaks, independent turret/elevation articulation, 10-surface terrain crossfades, dynamic weather, layered gameplay effects, cinematic explosions, state-driven fires, and fictional crew/radio dialogue.
- **Strict Real-Time Safety:** Dedicated audio render path with pre-allocated fixed voice pools, bounded lock-free SPSC event queues, and **zero heap allocation, zero file I/O, zero mutex locks, and zero unbounded loops** inside the audio callback.
- **Independent Repository & Versioned Contract:** Decoupled from `ironfield` via versioned JSON/C++ event and snapshot contracts (`INTEGRATION_CONTRACT.md`, `schemas/`). The audio engine never mutates authoritative simulation state.
- **100% Original Audio Assets:** All sound assets, profiles, and fictional dialogue cues are procedurally synthesized and validated with provenance, SHA-256 hashes, loudness (RMS/Peak/LUFS), and loop-continuity reports. No commercial copyrighted audio is used.

## Repository Layout

```text
ironfield-audio/
  README.md
  ARCHITECTURE.md
  INTEGRATION_CONTRACT.md
  ROADMAP.md
  CMakeLists.txt
  src/
    core/          # Engine facade, voice pool, lock-free thread/device backends, telemetry
    mixer/         # Hierarchical mixing buses, EQ, compressor, lookahead limiter, ducking, accessibility
    dsp/           # Biquads, delay lines, FDN reverb, granular/harmonic oscillators, FFT, radio DSP
    spatial/       # 3D attenuation, directional cones, Doppler, stereo/HRTF binaural, virtualization
    acoustics/     # Camera perspectives, proxy-mesh occlusion, acoustic zones, propagation delay
    vehicles/      # Data-driven profiles, multi-layer procedural engines, transmission, tracks/wheels, articulation
    environment/   # 10-surface terrain crossfade, evolving soundscapes, dynamic weather & rain surfaces
    effects/       # Layered discharges, impacts, explosions, persistent state-driven fire/damage
    dialogue/      # Fictional crew/radio dialogue, language packs, priority/interruption, subtitles
    events/        # Bounded lock-free SPSC queues, versioned event bus, replay/save-state sync
    streaming/     # Self-contained RIFF WAV reader/writer, resource cache, double-buffered disk streaming
  apps/            # Standalone Synthetic Moving-Vehicle Demo & Graphical Audio Laboratory (SDL3+ImGui)
  tools/
    synthesis/     # Procedural sound asset generator (C++20 + FFTW/radix-2 analysis)
    processing/    # Loop-point detection, crossfade, normalization, loudness & spectral analysis
    validation/    # Package validator & Ironfield / IAF vehicle audio interoperability scanner
  assets/          # Generated & validated self-contained audio packages (engines..interface)
  schemas/         # Versioned JSON Schemas (events, vehicle profiles, sound packages)
  profiles/        # Data-driven vehicle, weapon, terrain, weather, and dialogue profiles
  benchmarks/      # Reproducible 100 / 1,000 / 10,000 logical source stress benchmarks (+ optional CUDA eval)
  tests/           # Catch2 v3 regression & deterministic offline waveform verification suite
  reports/         # Measured benchmark reports, QA manifests, interoperability gap reports
```

## Quick Build & Verification

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure

# Generate & validate original sound asset library (182+ validated assets across 12 categories)
./build/iae_asset_factory --output-dir assets --report reports/asset_library_report.json
python3 tools/validation/validate_packages.py --assets-dir assets --report reports/package_validation.json
python3 tools/validation/scan_ironfield_interop.py \
  --ironfield-vehicles ../ironfield/assets/vehicles \
  --iaf-packages ../ironfield-asset-factory/artifacts/packages \
  --audio-profiles profiles \
  --report reports/interop_audio_gaps.json

# Run standalone moving-vehicle spatial audio demonstration (offline WAV + live PipeWire/ALSA)
./build/iae_demo --offline-wav reports/demo_mix.wav --duration 14.0

# Run 100 / 1,000 / 10,000 source virtualization benchmarks
./build/iae_bench --output reports/virtualization_benchmark.json

# Launch standalone graphical Audio Laboratory (SDL3 + OpenGL3 + Dear ImGui)
./build/iae_audio_lab
```
