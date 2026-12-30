#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace iae::core {

enum class DeviceBackend : uint8_t {
  Offline = 0,          // Manual deterministic render_offline_block() (zero hardware deps)
  AutoLinux = 1,        // Prefer PipeWire/Pulse dlopen -> ALSA dlopen -> SDL3 -> Null
  SDL3 = 2,             // SDL3 Audio stream callback
  AlsaDirect = 3,       // Direct dlopen("libasound.so.2") playback thread
  PulsePipeWire = 4,    // Direct dlopen("libpulse-simple.so.0") native PipeWire/Pulse thread
  Null = 5              // Silent fallback on device init failure
};

struct DeviceConfig {
  DeviceBackend backend = DeviceBackend::AutoLinux;
  uint32_t sample_rate = 48000;
  uint32_t block_frames = 256;
  bool simulate_init_failure = false;  // For automated regression testing (Directive Sec. 30)
};

using AudioRenderCallback = std::function<void(float* interleaved_stereo, uint32_t frames)>;

class AudioDevice {
 public:
  AudioDevice() = default;
  ~AudioDevice();

  AudioDevice(const AudioDevice&) = delete;
  AudioDevice& operator=(const AudioDevice&) = delete;

  bool open(const DeviceConfig& cfg, AudioRenderCallback callback, std::string* err = nullptr);
  void close();

  bool is_open() const noexcept { return open_.load(std::memory_order_acquire); }
  bool is_realtime_hardware() const noexcept { return hw_active_.load(std::memory_order_acquire); }
  DeviceBackend active_backend() const noexcept { return active_backend_; }
  const std::string& active_driver_name() const noexcept { return driver_name_; }
  uint32_t sample_rate() const noexcept { return sample_rate_; }
  uint32_t block_frames() const noexcept { return block_frames_; }
  uint64_t device_underruns() const noexcept { return underruns_.load(std::memory_order_relaxed); }

 private:
  bool try_open_pulse_dlopen(const DeviceConfig& cfg, std::string* err);
  bool try_open_sdl3(const DeviceConfig& cfg, std::string* err);
  bool try_open_alsa_dlopen(const DeviceConfig& cfg, std::string* err);

  std::atomic<bool> open_{false};
  std::atomic<bool> stop_flag_{false};
  std::atomic<bool> hw_active_{false};
  DeviceBackend active_backend_ = DeviceBackend::Offline;
  std::string driver_name_ = "offline";
  uint32_t sample_rate_ = 48000;
  uint32_t block_frames_ = 256;
  AudioRenderCallback callback_;
  std::atomic<uint64_t> underruns_{0};

  // Opaque handles for Pulse/PipeWire, SDL3, and ALSA dlopen
  void* pulse_dl_ = nullptr;
  void* pulse_handle_ = nullptr;
  std::thread pulse_thread_;
  void* sdl_stream_ = nullptr;
  bool sdl_audio_init_ = false;
  void* alsa_dl_ = nullptr;
  void* alsa_pcm_ = nullptr;
  std::thread alsa_thread_;
};

}  // namespace iae::core
