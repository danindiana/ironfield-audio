# Ironfield Audio Engine (IAE) — Verification & Benchmark Report

**Host:** `calisota` (Ubuntu 24.04.5 LTS, Linux `7.0.0-56-generic`, AMD Ryzen 9 7950X3D, 188 GiB RAM, PipeWire 1.0.5 + USB Audio, RTX 4080 SUPER + RTX 5070)  
**Build Configuration:** GCC 13.3.0 (`-std=c++20 -O3 -ffp-contract=off -fno-fast-math -fexcess-precision=standard`), Ninja 1.11.1  
**Main Simulation Repo (`../ironfield`):** Verified completely unmodified (`git status --short` clean).

---

## 1. Automated Verification Results

| Check | Command | Measured Result |
|---|---|---|
| Release Regression Suite | `ctest --test-dir build --output-on-failure` | **11 / 11 test cases passed** (`4,175` assertions, `0.05 s`) |
| ASan + UBSan Suite | `ctest --test-dir build-asan --output-on-failure` | **11 / 11 test cases passed** (`0` leaks, `0` UB/OOB errors, `0.23 s`) |
| Audio Laboratory GUI Smoke Test | `DISPLAY=:0.0 ./build/iae_audio_lab --smoke-frames 12` | **Passed** (`exit 0`, X11 + OpenGL3 + Dear ImGui + live PipeWire audio) |
| Offline Synthetic Demo WAV | `./build/iae_demo --offline-wav reports/demo_mix.wav --duration 14.0` | **Passed** (`14.0 s`, peak `-1.06 dBFS`, RMS `-14.85 dBFS`, clipped: **NO**, avg callback `172.1 us`, max `427.0 us` / `5333.3 us` budget = `3.23%` CPU, `0` misses) |
| Live PipeWire Hardware Demo | `./build/iae_demo --live --duration 1.2` | **Passed** (backend: `pipewire/pulse-simple`, `198` blocks, avg callback `234.0 us`, max `304.5 us`, `4.39%` CPU, `0` misses, `0` underruns) |
| Asset Factory Generation | `./build/iae_asset_factory --output-dir assets --report reports/asset_library_report.json` | **183 / 183 sound packages generated and QA-passed** (`0` failed) |
| Independent Package Validator | `python3 tools/validation/validate_packages.py` | **183 / 183 packages verified** (SHA-256, WAV header, non-clipping peak, licenses, sidecars) |
| Ironfield / IAF Interop Scan | `python3 tools/validation/scan_ironfield_interop.py` | **14 / 14 `ironfield` vehicles mapped**; **14 IAF packages scanned** with `14` audio-declaration tasks generated |

---

## 2. Large-Scale Source Virtualization Benchmarks (`48 kHz`, `256` frames = `5333.3 us` budget)

Measured via `./build/iae_bench --output reports/virtualization_benchmark.json` (synthetic moving vehicles, multiple acoustic zones, 12 building occluders, periodic camera transitions, and concurrent transients):

| Logical Sources | Avg Callback (µs) | P95 (µs) | Max (µs) | Single-Core CPU % | Deadline Misses | Full Voices | Inter Voices | Active Clusters | Inactive Virtual | Master Peak (lin) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **100** | 737.1 | 968.3 | 1080.1 | 13.82% | 0 | 24 | 14 | 8 | 0 | 0.753 |
| **1,000** | 740.9 | 812.8 | 839.1 | 13.89% | 0 | 24 | 14 | 8 | 0 | 0.776 |
| **10,000** | 923.9 | 991.2 | 1033.4 | 17.32% | 0 | 24 | 14 | 8 | 5,811 | 0.776 |

*(Note: Under full ASan+UBSan instrumentation, 10,000 logical sources averaged `3783.4 us` with `0` deadline misses and `0` sanitizer errors.)*

---

## 3. Initial Sound Asset Library Coverage (Directive Section 31)

| Category | Target | Generated & Validated |
|---|---:|---:|
| Engine audio families | 12 | **13** (100% coverage of all 13 unique `ironfield` vehicle engine IDs) |
| Transmission profiles | 6 | **6** |
| Tracked locomotion profiles | 6 | **6** |
| Wheeled locomotion profiles | 6 | **6** |
| Mechanical articulation effects | 20 | **20** |
| Gameplay discharge effects | 20 | **20** |
| Impact effects | 30 | **30** |
| Explosion effects | 15 | **15** |
| Fire and damage effects | 20 | **20** |
| Environmental soundscapes | 12 | **12** |
| Weather effects | 15 | **15** |
| Interface sounds | 20 | **20** |
| **Total** | **182** | **183 (100% pass)** |

---

## 4. Known Limitations & Planned Follow-Ups (Honest Engineering Disclosure)

1. **Runtime Compressed Transcoding (`runtime/`):** Runtime directories currently publish validated 48 kHz PCM16 WAV files directly consumable by `iae::streaming`. Optional FFmpeg Opus/OGG transcoding + in-engine Opus decoder can be layered on top once runtime disk-footprint budgets require lossy compression.
2. **Speech Synthesis:** Crew/radio dialogue currently uses original procedural formant-cadence synthesis + radio bandpass/squelch DSP + full subtitle & translation metadata so it remains 100% original and dependency-free. Plugging in locally-hosted open-licensed neural TTS voice packs (e.g., Piper/Kokoro voices) into `assets/voices/` is supported by the `AudioClip` & `DialogueSystem` architecture as an offline asset production upgrade.
3. **Simulation Engine Coupling:** Per Directive Section 4, `../ironfield` was intentionally left unmodified. Integrating `libiae_core` directly into `ironfield`'s main simulation loop (feeding the 20 versioned events from `INTEGRATION_CONTRACT.md`) is ready for Phase 8 coordination.
4. **Offline CUDA Batch Analysis:** Real-time audio stays strictly on CPU (`17.3%` single-core at 10,000 sources), where PCIe sync latency would hurt rather than help. Optional CUDA offline batch spectral/neural inference remains deferred until offline neural audio generation models are deployed.
