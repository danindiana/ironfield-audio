# Ironfield Audio Engine (IAE) — Architecture & Technology Evaluation

## 1. Host Platform Baseline (Audited on `calisota`)

- **OS:** Ubuntu 24.04.5 LTS (`x86_64`, Linux kernel `7.0.0-56-generic`, PREEMPT_DYNAMIC)
- **CPU:** AMD Ryzen 9 7950X3D (16 cores / 32 threads, 128 MiB L3 cache, 1 NUMA node)
- **Memory:** 188 GiB usable RAM (~192 GB installed)
- **GPUs:** NVIDIA GeForce RTX 4080 SUPER (16 GiB, `sm_89`) + RTX 5070 (12 GiB, `sm_120`)
- **Audio Infrastructure:** PipeWire 1.0.5 (`pipewire-0`, default 48 kHz float32 stereo, clock quantum 1024, min-quantum 32) with PulseAudio compatibility server (`/run/user/1000/pulse/native`) and ALSA USB Audio playback hardware (`card 1: Audio`).
- **Toolchain & Libraries Installed:** GCC 13.3.0 (C++20), CMake 3.28.3, Ninja 1.11.1, NVCC 12.9.86, FFTW3/FFTW3f 3.3.10 (`pkg-config fftw3f`), FFmpeg 6.1.1, Python 3.12.3 (stdlib), `libpulse.so.0`, `libpipewire-0.3.so.0`, `libasound.so.2`, `libGL.so.1`.

## 2. Technology Evaluation Matrix (Directive Section 3)

| Candidate | Linux / PipeWire | HRTF & Spatial | Env. Acoustics | Streaming & Mixing | Latency & RT Safety | Dependencies & License | Verdict |
|---|---|---|---|---|---|---|---|
| **Original C++20 Lock-Free DSP Core (`libiae_core`)** | Native | Custom ITD/ILD + pinna-notch binaural HRTF, stereo/mono/headphones | Proxy-mesh ray occlusion, 4-ch Hadamard FDN reverb, acoustic zones, propagation delay | Custom bus tree, EQ/comp/lookahead limiter, double-buffered WAV streaming | Deterministic, zero-alloc callback, sub-ms render budgets | Zero external DSP deps; MIT | **Selected (Core Engine)** |
| **Direct PipeWire/Pulse `dlopen` Backend (`libpulse-simple.so.0`)** | Native PipeWire 1.0.5 Pulse compat server | Handled by `libiae_core` | Handled by `libiae_core` | Dedicated float32 stereo playback thread | Low-latency real-time PipeWire output (`avg 234 us`) | Zero `-dev` headers (`dlopen` only) | **Selected (Primary Linux Hardware Backend)** |
| **Direct ALSA `dlopen` Backend (`libasound.so.2`)** | Native ALSA hardware fallback | Handled by `libiae_core` | Handled by `libiae_core` | Dedicated float32/PCM thread | Low-latency fallback without Pulse/PipeWire | Zero `-dev` headers (`dlopen` only) | **Selected (Secondary Linux Hardware Backend)** |
| **SDL3 (GUI + Optional Audio)** | X11/OpenGL3 GUI (note: without system audio `-dev` headers, SDL3 audio compiles as dummy-only) | Handled by `libiae_core` | Handled by `libiae_core` | N/A on headerless Linux hosts | GUI 60 FPS + Dear ImGui | zlib; powers Audio Lab GUI | **Selected (Audio Lab GUI + Optional Audio Fallback)** |
| **Offline Deterministic Backend** | Platform-independent | Full bit-exact DSP | Full bit-exact DSP | Direct buffer/WAV render | N/A (offline) | Zero deps | **Selected (CI, Regression Tests, Benchmarks, WAV Export)** |
| **miniaudio** | PipeWire/Pulse/ALSA via `dlopen` | Basic panner only | None | Single-header decoder/device | Good | MIT-0 / Public Domain | Evaluated — redundant with SDL3 + direct ALSA `dlopen` backend |
| **OpenAL Soft** | Good (`libopenal.so.1`) | Built-in HRTF | EFX reverb only | Fixed OpenAL voice/bus model | Opaque internal threading | LGPL-2.1; no `-dev` headers on host | **Rejected** — opaque virtualization, inflexible custom procedural vehicle DSP & bus ducking |
| **Steam Audio** | Linux x64 binary | Good HRTF | Ray-traced reverb/occlusion | External C API | Heavy binary SDK | Apache-2.0 / binary bundle complexity | **Rejected** — unnecessary dependency complexity; gameplay proxy occlusion + FDN is leaner & deterministic |
| **libsndfile / SoXR** | `libsndfile.so.1` runtime only | N/A | N/A | Good | N/A (offline) | LGPL; no `-dev` headers on host | **Replaced** by self-contained RIFF WAV PCM16/24/F32 + Catmull-Rom resampler in `src/streaming/` |
| **FFTW3f + Radix-2 Fallback** | Installed (`fftw3f 3.3.10`) | N/A | Spectral analysis | Offline & Audio Lab spectrum | Pre-planned / non-RT thread | GPL-2+ (optional) / MIT internal radix-2 | **Selected** — internal MIT radix-2 FFT used in core/Audio Lab; optional FFTW3f for offline analysis |
| **FFmpeg CLI (6.1.1)** | Installed | N/A | N/A | Offline OGG/Opus/FLAC transcoding | Offline only | External CLI tool | **Selected (Offline Asset Factory Runtime Compression)** |
| **FAUST** | Not installed | N/A | N/A | N/A | N/A | Missing on host | **Not Used** — direct C++20 DSP is simpler to audit & maintain |
| **Python 3.12 (stdlib) + C++20 Asset Factory** | Installed | N/A | N/A | Offline batch pipeline | Offline only | Zero pip/venv fragility | **Selected (Offline Synthesis, Validation, Interop Scanner)** |

## 3. Real-Time Threading & Lock-Free Architecture

```text
[Authoritative Simulation Thread]        [Background I/O & Asset Thread]
        |                                            |
        | try_push(AudioEvent)                       | async WAV stream refill
        v                                            v
+----------------------------------+    +--------------------------------+
| Lock-Free SPSC Ring Buffer       |    | Double-Buffered Stream Cache   |
| (Bounded: 4096 events, power-2)  |    | (Atomic buffer swap, no lock)  |
+----------------------------------+    +--------------------------------+
        |                                            |
        v (bounded drain: max 256 events/block)      v
==========================================================================
          REAL-TIME AUDIO RENDER THREAD (48 kHz, 256-512 frames)
  STRICT INVARIANTS:
   - NO heap allocation (malloc/new/std::vector growth)
   - NO mutex locks or condition variables
   - NO filesystem or network syscalls
   - NO unbounded loops (fixed voice pool + bounded event drain)
   - Deterministic IEEE-754 arithmetic (-ffp-contract=off -fno-fast-math)
==========================================================================
  1. Drain bounded event batch -> update logical sources, vehicles, weather, listener
  2. Propagate delayed acoustic event ring (distance / speed_of_sound, time-scale aware)
  3. Amortized proxy-mesh occlusion & acoustic zone refresh (fixed ray budget per block)
  4. Virtualization & Voice Allocator (10,000+ logical -> <= 64 physical + 8 distant clusters)
     - Priority scoring + category budgets + hysteresis (prevents voice thrashing)
  5. Per-Voice Synthesis / Sample Playback -> Biquad Occlusion + Perspective Filter
  6. 3D Spatializer (Distance Attenuation, Directional Cone, Doppler Delay, Stereo/HRTF/Mono)
  7. Hierarchical Bus Mixer (Master -> Vehicles/{Engines,Locomotion,Mechanical}, Effects,
     Explosions, Environment, Weather, Voices, Radio, Interface, Music)
     - 4-ch Hadamard FDN Reverb Send (Interior / Exterior / Zone T60)
     - Sidechain Ducking (Explosions -> Environment/Music; Radio/Voices -> Engines/Env)
     - Bus EQ + Dynamic Range Compressor + Lookahead Brickwall Limiter (peak <= -0.3 dBFS)
  8. Lock-free telemetry snapshot & Audio Lab ring-buffer copy (waveform + spectrum)
        |
        v
  [Audio Device Backend: SDL3 (PipeWire/ALSA) | Direct ALSA dlopen | Offline Buffer/WAV]
```

## 4. Scientific & DSP Design Grounding

- **Acoustic Field Decomposition:** Following the separation of pose-dependent direct sound and environment-dependent reverberation (cf. PaperGraph corpus provenance `Neural_acoustic_fields.pdf`, extracted proposition — treated as architectural inspiration rather than formal equivalence), IAE splits every active voice into a **direct spatialized path** (attenuation + directional cone + occlusion LPF + Doppler + HRTF/pan) and an **environment-coupled reverberation send** feeding a 4-channel Hadamard Feedback Delay Network (FDN) whose delay-line damping coefficients derive from target $T_{60}$ and acoustic zone material absorption.
- **Modal & Harmonic Vehicle/Impact Synthesis:** Rigid-body metallic impacts and mechanical resonances are modeled as sums of damped modal sinusoids with impact-location-dependent excitation gains (cf. `22_4._2389.pdf` modal decomposition concept), while internal combustion engines combine multi-order firing harmonics, cylinder-phase jitter, stochastic intake/exhaust filtered noise, load-dependent spectral tilt, and sample-layer crossfading rather than single-sample pitch shifting.
- **Binaural HRTF Model:** For headphone mode, each spatialized source applies an analytical Woodworth-Schlosberg Interaural Time Difference (ITD) fractional delay, frequency-dependent Interaural Level Difference (ILD) head-shadow shelving filter, and azimuth/elevation-coupled pinna notch/resonance biquad pair. Speaker stereo and mono accessibility modes bypass binaural coloration cleanly.

## 5. Dual-GPU Policy (Directive Section 26)

- Real-time audio rendering executes strictly on CPU. On the Ryzen 9 7950X3D, a 256-frame (5.33 ms) stereo block at 48 kHz with 64 physical voices + 10,000 virtualized logical sources targets well under 1.0 ms wall time (< 20% single-core budget), whereas round-trip PCIe synchronization to an RTX 4080 SUPER / RTX 5070 would introduce non-deterministic jitter and contend with Vulkan rendering.
- CUDA is evaluated strictly for optional **offline batch workloads** (e.g., batch spectral/loudness analysis across hundreds of generated assets) and is never required to build or run the real-time audio engine.
