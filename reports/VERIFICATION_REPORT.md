# Ironfield Audio Engine (IAE) — Verification, Benchmark & Adversarial Audit Report

**Host:** `calisota` (Ubuntu 24.04.5 LTS, Linux `7.0.0-56-generic`, AMD Ryzen 9 7950X3D, 188 GiB RAM, PipeWire 1.0.5 + USB Audio, RTX 4080 SUPER + RTX 5070)  
**Build Configuration:** GCC 13.3.0 (`-std=c++20 -O3 -ffp-contract=off -fno-fast-math -fexcess-precision=standard`), Ninja 1.11.1  
**Main Simulation Repo (`../ironfield`):** Verified completely unmodified (`git status --short` clean).

---

## 1. Automated Verification Results (Post-Round 4 Adversarial Audit)

| Check | Command | Measured Result |
|---|---|---|
| Release Regression Suite | `./build/iae_tests` | **31 / 31 test cases passed** (`68,685` assertions) |
| ASan + UBSan Suite | `./build-asan/iae_tests` | **31 / 31 test cases passed** (`68,685` assertions, `0` leaks, `0` UB/OOB) |
| ThreadSanitizer (TSan) Suite | `setarch x86_64 -R ./build-tsan/iae_tests` | **31 / 31 test cases passed** (`68,685` assertions, **0 data races**) |
| Live PipeWire TSan Run | `setarch x86_64 -R ./build-tsan/iae_demo --live --duration 0.6` | **0 data races in IAE** (only 1 expected uninstrumented system `libpulsecommon-16.1.so` warning) |
| Audio Laboratory GUI Smoke Test | `DISPLAY=:0.0 ./build/iae_audio_lab --smoke-frames 12` | **Passed** (`exit 0`, X11 + OpenGL3 + Dear ImGui + live PipeWire audio) |
| Offline Synthetic Demo WAV | `./build/iae_demo --offline-wav reports/demo_mix.wav --duration 14.0` | **Passed** (`14.0 s`, peak `-0.91 dBFS`, RMS `-14.67 dBFS`, clipped: **NO**, avg callback `869.2 us`, max `1279.2 us` / `5333.3 us` budget = `16.30%` CPU, `0` misses) |
| Live PipeWire Hardware Demo | `./build/iae_demo --live --duration 0.8` | **Passed** (backend: `pipewire/pulse-simple`, `154` blocks, avg callback `1203.9 us`, max `1418.1 us`, `22.57%` CPU, `0` misses, `0` underruns) |
| Asset Factory (with FFTW3f 3.3.10) | `./build/iae_asset_factory --output-dir assets --report reports/asset_library_report.json` | **183 / 183 sound packages generated and QA-passed** (`0` failed) |
| Independent Package Validator | `python3 tools/validation/validate_packages.py` | **183 / 183 packages verified** (SHA-256, WAV header, non-clipping peak, licenses, sidecars) |
| Ironfield / IAF Interop Scan | `python3 tools/validation/scan_ironfield_interop.py` | **14 / 14 `ironfield` vehicles mapped**; **14 IAF packages scanned** with `14` audio-declaration tasks generated |

---

## 2. Adversarial Audit Bug Sweep & Fixes (12 Findings Resolved)

| ID | Severity | Finding | Fix & Verification |
|---|---|---|---|
| **IAE-AUD-01** | Critical | `allocate_vehicle_voice()` allocated `std::string` / copied `VehicleSoundProfile` vectors on the RT audio thread | Added zero-allocation `VehicleProfilePod` + pre-baked `RtProfileTable` resolved by `const char*` on RT thread |
| **IAE-AUD-02** | Critical | Data races on `telemetry_`, `latest_subtitle()`, `scope_buf_`, and direct UI mutations of `mixer_`/`acoustics_`/`env_audio_` (including `limiter_.init()` mid-playback) | Added wait-free `AtomicSnapshot<T>` for telemetry/subtitles/scope + 5 RT-safe control events (`MixerBusControl`, `AccessibilityControl`, `SoundscapeChanged`, `ReverbZoneUpdated`, `ThunderTriggered`); verified **0 IAE races** under TSan (Test 19) |
| **IAE-AUD-03** | High | `evaluate_spatial()` computed `doppler_pitch`, but `VehicleAudioVoice::render_sample()` did not modulate rendered pitch | Wired smoothed `doppler_pitch` into engine firing frequency, transmission whine, track cadence, and sample playback; verified approaching > receding frequency (Test 12) |
| **IAE-AUD-04** | High | `LookaheadLimiter` checked only oldest/newest samples rather than full sliding lookahead window, risking premature release/pumping | Implemented full 128-sample sliding-window peak ring + anticipatory attack ramp + hard brickwall clamp (Test 18) |
| **IAE-AUD-05** | High | Physical 32-slot vehicle voice pool did not evict distant vehicles when new nearby vehicles spawned | Implemented priority/distance voice stealing favoring distant/virtualized non-focused slots + distant-spawn virtualization gating (Test 13) |
| **IAE-AUD-06** | High | `restore_state_json()` cleared `virtualizer_` without re-upserting restored vehicles and omitted occluders, active fires, and accessibility settings | Full round-trip serialization & restoration of vehicles (into both voice pool & virtualizer), building occluders, active fires, and accessibility settings (Test 15) |
| **IAE-AUD-07** | High | NaN/Inf event vectors or DSP inputs could permanently poison `BiquadFilter` / `HadamardFdnReverb` state | Added `sanitize_vec3()` on all incoming `AudioEvent`s + self-healing `!std::isfinite()` guards in `BiquadFilter`, `HadamardFdnReverb`, and `DynamicsCompressor` (Test 14) |
| **IAE-AUD-08** | Medium | Propagation delay could desync if caller `ev.sim_time_sec` epoch differed from engine clock | Scheduled acoustic propagation delay strictly relative to engine monotonic `sim_time_sec_` (`delay = dist / c`) |
| **IAE-AUD-09** | Medium | `SourceVirtualizer::find_source()` / `upsert_source()` used O(N) linear scan at 10,000 sources | Added pre-allocated power-of-two open-addressing hash table (`kHashCap = 32768`) + free list for O(1) zero-alloc lookups |
| **IAE-AUD-10** | Medium | `DoubleBufferedAudioStream` buffered entire WAV into RAM instead of chunked disk reads and lacked empty-page guard | Upgraded to genuine chunked `std::ifstream` page streaming (`kPageFrames = 4096`) + `valid_frames == 0` guard (Test 16) |
| **IAE-AUD-11** | Medium | WAV parser lacked 64-bit chunk-size overflow checks & safe bounds; FDN early taps unscaled for non-48 kHz sample rates | Hardened `load_wav_file()` with `uint64_t` chunk arithmetic and channel/rate/size caps (Test 17); scaled FDN early taps by `sample_rate_ / 48000.0f` and `room_scale` |
| **IAE-AUD-12** | Low | `FFTW3f` linked to `iae_asset_factory` was unused; `imgui.ini` accidentally tracked in git | Wired `fftwf_plan_dft_r2c_1d` into `audio_analyzer.cpp` (with radix-2 fallback) and ignored/untracked `imgui.ini` |

### Round 2 Adversarial Audit (8 Additional Findings Resolved)

| ID | Severity | Finding | Fix & Verification |
|---|---|---|---|
| **IAE-R2-01** | Critical | `try_open_sdl3()` leaked `SDL_INIT_AUDIO` when rejecting dummy driver; `hw_active_` was non-atomic across device threads | Quits newly-inited SDL audio cleanly on rejection; made `hw_active_` `std::atomic<bool>` and clears it on fatal write errors |
| **IAE-R2-02** | High | `SourceVirtualizer` open-addressing hash table never compacted tombstones (`-2`), risking O(N) probe degradation over long campaigns | Added zero-allocation in-place hash compaction (`compact_hash_table_inplace()`) once tombstones exceed `kHashCap / 4` (Test 21: 20k churn cycles) |
| **IAE-R2-03** | High | `SourceVirtualizer` hash key used only `entity_id`, causing `FireDamage` + `Vehicle` sources on the same entity to overwrite each other | Composite 64-bit hash key `(entity_id << 8) | category` (Test 21) |
| **IAE-R2-04** | High | Distant vehicles spawned beyond `intermediate_dist_m` stayed silent forever when later driving close to the listener | Preserved `profile_id` & `engine_running` in `VirtualSourceState` and auto-promoted approaching vehicles to physical slots in `VehicleMotionUpdated` (Test 20) |
| **IAE-R2-05** | High | `DoubleBufferedAudioStream::open()` didn't clamp WAV `data_bytes` to actual file size or validate `sample_rate` | Hardened chunk loop with 64-bit bounds, actual file-size clamping, and `sample_rate` validation (Test 22) |
| **IAE-R2-06** | Medium | Reused/stolen transient voices did not reset `body_filter`/`debris_filter` state; negative UI cue index produced negative modulo | Added `.reset()` on all transient allocations and `std::abs(v.subtype) % 5` (Test 24) |
| **IAE-R2-07** | Medium | Unterminated `AudioEvent::profile_id` / `tag_id` could OOB-read in `strstr` / `audio_event_to_json` | Enforced NUL-termination in `process_single_event_rt()`, `DialogueSystem`, and `strnlen` in `audio_event_to_json` (Test 24) |
| **IAE-R2-08** | Medium | Parent `Vehicles` bus gain=`0` still sent vehicle sub-bus reverb energy; Save/Load omitted `listener.up` and custom acoustic zones | Scaled vehicle sub-bus reverb send by parent `Vehicles` gain (Test 23); persisted `listener.up` and `acoustics_.zones()` in Save/Load (Test 24) |

### Round 3 Adversarial Audit (6 Additional Findings Resolved)

| ID | Severity | Finding | Fix & Verification |
|---|---|---|---|
| **IAE-R3-01** | High | `AudioMixer::finalize_block()` never applied configured Master bus shelf EQ (`bus_low_l_/r_[Master]`, `bus_high_l_/r_[Master]`) | Applied Master low/high shelf EQ right before master compressor & limiter (Test 25) |
| **IAE-R3-02** | High | `EnvironmentAudioEngine` double-clocked `wind_bpf_l_/r_` twice per sample inside `Forest` and `Snowfield` soundscapes, corrupting weather wind IIR state | Added dedicated `canopy_bpf_l_/r_` filters for Forest/Snowfield ambience; verified bit-identical weather wind across all soundscapes (Test 26) |
| **IAE-R3-03** | High | `VehicleAudioVoice::reset()` did not clear its 5 biquad states on voice recycling, and envelope decays were hardcoded for 48 kHz | Added `.reset()` on all 5 vehicle biquads and converted smoothing/decay constants to sample-rate-invariant `exp(-inv_sr / tau)` |
| **IAE-R3-04** | High | Stationary distant vehicles stayed silent when the camera flew over to them (`ListenerChanged`), and faded-out virtualized voices held physical slots indefinitely | Added O(1) `promoted_indices()` in `SourceVirtualizer`, auto-promoted vehicles on camera fly-over, and recycled physical slots after fade-out (Test 27) |
| **IAE-R3-05** | Medium | `render_audio_block_rt()` snapped `cached_fade` to `1.0f` on promotion, bypassing `SourceVirtualizer`'s click-free fade-in ramp | Unified `slot.cached_fade = vs->fade_gain_01` for smooth click-free fades on both promotion and demotion |
| **IAE-R3-06** | Medium | `evaluate_spatial()` could form a degenerate basis when `listener.forward` and `listener.up` were parallel along `+Z` | Selected a guaranteed non-parallel orthogonal fallback vector when `|dot(fwd, up)| > 0.995` (Test 28) |

### Round 4 Adversarial Audit (5 Additional Findings Resolved)

| ID | Severity | Finding | Fix & Verification |
|---|---|---|---|
| **IAE-R4-01** | High | `parse_and_validate_vehicle_profile_json()` and `restore_state_json()` threw uncaught `nlohmann::json::type_error` on type-mismatched JSON fields | Wrapped full field extraction in `try/catch (const std::exception&)` returning `false` cleanly + sanitized `read_vec3()` (Test 29) |
| **IAE-R4-02** | High | `restore_state_json()` omitted `profile_id` on restored `VirtualSourceState` (breaking re-promotion after recycle) and omitted distant `virtual_vehicles` | Preserved `profile_id` in virtualizer on restore + serialized/restored distant `virtual_vehicles` (Test 30) |
| **IAE-R4-03** | Medium | Save/Load omitted per-bus EQ (`low_shelf_db`, `high_shelf_db`) and `reverb_send` | Full bus EQ & reverb-send persistence in `serialize_state_json()` / `restore_state_json()` (Test 31) |
| **IAE-R4-04** | Medium | `audio_lab_main.cpp` lacked null `SDL_GL_CreateContext` guard, uncaught `std::stoi` guard, and spammed `ArticulationStopped`/`SoundscapeChanged` every UI frame | Added GL-context null check, safe CLI int parsing, and edge-triggered articulation/soundscape event emission |
| **IAE-R4-05** | Low | `analyze_wav()` did not reject invalid sample rates (`< 8000` or `> 192000` Hz) | Added explicit sample-rate bounds guard to `analyze_wav()` |

---

## 3. Large-Scale Source Virtualization Benchmarks (`48 kHz`, `256` frames = `5333.3 us` budget)

Measured via `./build/iae_bench --output reports/virtualization_benchmark.json`:

| Logical Sources | Avg Callback (µs) | P95 (µs) | Max (µs) | Single-Core CPU % | Deadline Misses | Full Voices | Inter Voices | Active Clusters | Inactive Virtual | Master Peak (lin) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **100** | 859.2 | 934.6 | 957.4 | 16.11% | 0 | 24 | 14 | 8 | 0 | 0.531 |
| **1,000** | 858.7 | 927.4 | 945.3 | 16.10% | 0 | 24 | 14 | 8 | 0 | 0.524 |
| **10,000** | 941.2 | 1022.3 | 1040.4 | 17.65% | 0 | 24 | 14 | 8 | 5,811 | 0.524 |

---

## 4. Known Limitations & Planned Follow-Ups

1. **Runtime Compressed Transcoding (`runtime/`):** Runtime directories currently publish validated 48 kHz PCM16 WAV files directly consumable by `iae::streaming`. Optional FFmpeg Opus/OGG transcoding + in-engine Opus decoder can be layered on top once runtime disk budgets require lossy compression.
2. **Speech Synthesis:** Crew/radio dialogue uses original procedural formant-cadence synthesis + radio bandpass/squelch DSP + full subtitle & translation metadata so it remains 100% original and dependency-free. Local open-licensed neural TTS voice packs remain an offline upgrade option.
3. **Simulation Engine Coupling:** Per Directive Section 4, `../ironfield` was intentionally left unmodified and is ready for coordinated Phase 8 integration via `INTEGRATION_CONTRACT.md`.
