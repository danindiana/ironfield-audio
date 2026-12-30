#pragma once

#include "acoustics/acoustics_engine.hpp"
#include "core/audio_device.hpp"
#include "core/audio_types.hpp"
#include "dialogue/dialogue_system.hpp"
#include "dsp/dsp_primitives.hpp"
#include "effects/effects_audio.hpp"
#include "environment/environment_audio.hpp"
#include "events/audio_events.hpp"
#include "events/lockfree_spsc.hpp"
#include "mixer/audio_mixer.hpp"
#include "spatial/spatializer.hpp"
#include "spatial/virtualizer.hpp"
#include "streaming/audio_streaming.hpp"
#include "vehicles/vehicle_audio.hpp"
#include "vehicles/vehicle_profile.hpp"

#include <nlohmann/json.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace iae {

struct EngineConfig {
  uint32_t sample_rate = kDefaultSampleRate;
  uint32_t block_frames = 256;
  core::DeviceBackend backend = core::DeviceBackend::Offline;
  bool enable_propagation_delay = true;
  float speed_of_sound_mps = kDefaultSpeedOfSoundMps;
  size_t max_logical_sources = 12000;
  bool simulate_device_failure = false;
  std::string profiles_dir;
  std::string assets_dir;
};

// Complete Ironfield Audio Engine (IAE) Facade
// Strict separation: Simulation thread pushes lock-free events -> RT Audio thread renders blocks.
class AudioEngine {
 public:
  static constexpr size_t kMaxPhysicalVehicleVoices = 32;
  static constexpr size_t kWaveformScopeSize = 1024;
  static constexpr size_t kEventQueueCapacity = 4096;

  AudioEngine();
  ~AudioEngine();

  bool initialize(const EngineConfig& cfg, std::string* err = nullptr);
  void shutdown();

  // Simulation-thread API: bounded, lock-free, wait-free, never blocks authoritative simulation!
  bool push_event(const AudioEvent& ev) noexcept;

  // Replay & Time-scale controls (Directive Sections 13 & 30)
  void set_time_scale(float scale) noexcept { time_scale_.store(clampf(scale, 0.05f, 8.0f)); }
  float time_scale() const noexcept { return time_scale_.load(); }
  void set_world_paused(bool paused) noexcept { world_paused_.store(paused, std::memory_order_relaxed); }
  bool world_paused() const noexcept { return world_paused_.load(std::memory_order_relaxed); }
  void set_propagation_delay_enabled(bool enabled) noexcept { prop_delay_enabled_.store(enabled); }
  bool propagation_delay_enabled() const noexcept { return prop_delay_enabled_.load(); }

  // Direct configuration helpers (safe for Audio Lab UI & offline tests)
  vehicles::VehicleProfileRegistry& profile_registry() { return profile_registry_; }
  const vehicles::VehicleProfileRegistry& profile_registry() const { return profile_registry_; }
  streaming::AudioResourceCache& resource_cache() { return resource_cache_; }
  acoustics::AcousticsEngine& acoustics() { return acoustics_; }
  mixer::AudioMixer& mixer() { return mixer_; }
  spatial::SourceVirtualizer& virtualizer() { return virtualizer_; }
  environment::EnvironmentAudioEngine& environment() { return env_audio_; }
  dialogue::DialogueSystem& dialogue() { return dialogue_; }
  const core::AudioDevice& device() const { return device_; }

  void set_soundscape(SoundscapeKind kind) noexcept { env_audio_.set_soundscape(kind); }
  void set_manual_occlusion_override(float occ_minus1_auto) noexcept {
    manual_occ_override_.store(occ_minus1_auto, std::memory_order_relaxed);
  }
  void trigger_thunder(float intensity = 0.85f) noexcept { env_audio_.trigger_thunder(intensity); }

  // Thread-safe RT control helpers (enqueued lock-free for live hardware playback)
  bool post_bus_control(BusId bus, float gain_linear, bool muted) noexcept;
  bool post_accessibility(const mixer::AccessibilitySettings& settings) noexcept;
  bool post_soundscape(SoundscapeKind kind) noexcept;
  bool post_reverb_zone(const acoustics::AcousticZone& zone) noexcept;
  bool post_thunder(float intensity = 0.85f) noexcept;

  // Bulk logical source registration for 100 / 1,000 / 10,000 virtualization stress tests
  void upsert_virtual_source_direct(const spatial::VirtualSourceState& src) noexcept {
    virtualizer_.upsert_source(src);
  }

  // Deterministic offline rendering (renders exactly `frames` stereo interleaved float32 samples)
  void render_offline_block(float* out_interleaved_stereo, uint32_t frames) noexcept;

  // Save/Load & Replay state snapshot (Directive Section 30)
  nlohmann::json serialize_state_json() const;
  bool restore_state_json(const nlohmann::json& j);

  // Real-time telemetry & oscilloscope/spectrum readout (lock-free copy for Audio Lab)
  AudioTelemetrySnapshot telemetry() const noexcept;
  void copy_scope_waveform(std::array<float, kWaveformScopeSize>& out_mono) const noexcept;
  dialogue::SubtitleRecord latest_subtitle() const noexcept;

  double current_sim_time() const noexcept { return sim_time_sec_; }

 private:
  void render_audio_block_rt(float* out_interleaved_stereo, uint32_t frames) noexcept;
  void process_single_event_rt(const AudioEvent& ev, bool from_delay_queue) noexcept;
  void render_distant_clusters_rt(uint32_t frames) noexcept;
  vehicles::VehicleAudioVoice* find_vehicle_voice(uint32_t entity_id) noexcept;
  vehicles::VehicleAudioVoice* allocate_vehicle_voice(uint32_t entity_id,
                                                      const char* profile_id,
                                                      const Vec3& spawn_pos) noexcept;

  EngineConfig cfg_{};
  bool initialized_ = false;
  double sim_time_sec_ = 0.0;
  std::atomic<float> time_scale_{1.0f};
  std::atomic<bool> world_paused_{false};
  float pause_gain_rt_ = 1.0f;
  std::atomic<bool> prop_delay_enabled_{true};
  std::atomic<float> manual_occ_override_{-1.0f};

  // Preloaded non-owning RT sample pointers (loaded during initialize(), zero RT allocs)
  struct RtEngineSampleEntry {
    char key[48]{};
    const streaming::AudioClip* idle_clip = nullptr;
    const streaming::AudioClip* load_clip = nullptr;
    bool active = false;
  };
  static constexpr size_t kMaxRtEngineSamples = 32;
  std::array<RtEngineSampleEntry, kMaxRtEngineSamples> rt_engine_samples_{};
  void preload_runtime_assets(const std::string& assets_root);
  void lookup_engine_samples_rt(const char* profile_or_engine_id,
                                const streaming::AudioClip*& out_idle,
                                const streaming::AudioClip*& out_load) const noexcept;

  // Lock-free SPSC event queue + propagation delay scheduler
  LockFreeSpscQueue<AudioEvent, kEventQueueCapacity> event_queue_;
  PropagationDelayQueue<256> delay_queue_;

  // Subsystems
  core::AudioDevice device_;
  vehicles::VehicleProfileRegistry profile_registry_;
  vehicles::RtProfileTable rt_profiles_;  // Baked POD table -> ZERO RT heap allocations!
  streaming::AudioResourceCache resource_cache_;
  acoustics::AcousticsEngine acoustics_;
  mixer::AudioMixer mixer_;
  spatial::SourceVirtualizer virtualizer_;
  environment::EnvironmentAudioEngine env_audio_;
  effects::EffectsAudioEngine effects_;
  dialogue::DialogueSystem dialogue_;

  // Active listener state
  ListenerState listener_{};

  // Fixed pre-allocated physical vehicle voice slots + per-slot spatializers & cached occlusion
  struct VehicleVoiceSlot {
    vehicles::VehicleAudioVoice voice;
    spatial::SpatialVoiceProcessor engine_sp;
    spatial::SpatialVoiceProcessor loco_sp;
    spatial::SpatialVoiceProcessor mech_sp;
    float cached_occlusion = 0.0f;
    float cached_fade = 1.0f;
    float cached_doppler = 1.0f;
    bool simplified_lod = false;
  };
  std::array<VehicleVoiceSlot, kMaxPhysicalVehicleVoices> vehicle_slots_{};
  uint32_t occlusion_rr_cursor_ = 0;

  // Distant spatialized cluster ambient synthesizers (8 sectors)
  std::array<dsp::PinkNoise, spatial::SourceVirtualizer::kClusterSectors> cluster_noise_{};
  std::array<dsp::BiquadFilter, spatial::SourceVirtualizer::kClusterSectors> cluster_lpf_{};

  // Pre-allocated RT scratch buffers (ZERO heap allocations in callback!)
  std::array<float, kMaxBlockFrames> tmp_l_{};
  std::array<float, kMaxBlockFrames> tmp_r_{};

  // RT-owned metrics + TSan-clean lock-free atomic snapshots for UI/sim readers
  AudioTelemetrySnapshot telemetry_rt_{};
  AtomicSnapshot<AudioTelemetrySnapshot> telemetry_snap_{};
  AtomicSnapshot<dialogue::SubtitleRecord> subtitle_snap_{};
  AtomicSnapshot<std::array<float, kWaveformScopeSize>> scope_snap_{};
  std::array<float, kWaveformScopeSize> scope_ring_rt_{};
  uint32_t scope_write_rt_ = 0;

  double callback_us_ema_ = 0.0;
  double callback_us_max_ = 0.0;
  uint64_t blocks_rendered_ = 0;
  uint64_t deadline_misses_ = 0;
  uint64_t events_processed_ = 0;
};

}  // namespace iae
