#include "core/audio_device.hpp"

#include "core/audio_types.hpp"

#include <dlfcn.h>

#include <algorithm>
#include <cstring>
#include <vector>

#ifdef IAE_HAS_SDL3_AUDIO
#include <SDL3/SDL.h>
#endif

namespace iae::core {

AudioDevice::~AudioDevice() { close(); }

#ifdef IAE_HAS_SDL3_AUDIO
namespace {
struct SdlCallbackCtx {
  AudioRenderCallback* cb = nullptr;
  uint32_t max_frames = kMaxBlockFrames;
  std::array<float, kMaxBlockFrames * 2> scratch{};
};

void SDLCALL sdl_audio_stream_cb(void* userdata, SDL_AudioStream* stream, int additional_amount,
                                 int /*total_amount*/) {
  auto* ctx = static_cast<SdlCallbackCtx*>(userdata);
  if (!ctx || !ctx->cb || additional_amount <= 0) return;

  int remaining_bytes = additional_amount;
  const int bytes_per_frame = 2 * static_cast<int>(sizeof(float));
  while (remaining_bytes > 0) {
    const uint32_t frames = std::min<uint32_t>(
        ctx->max_frames, static_cast<uint32_t>((remaining_bytes + bytes_per_frame - 1) / bytes_per_frame));
    (*ctx->cb)(ctx->scratch.data(), frames);
    SDL_PutAudioStreamData(stream, ctx->scratch.data(), static_cast<int>(frames) * bytes_per_frame);
    remaining_bytes -= static_cast<int>(frames) * bytes_per_frame;
  }
}
}  // namespace
#endif

bool AudioDevice::try_open_pulse_dlopen(const DeviceConfig& cfg, std::string* err) {
  void* dl = dlopen("libpulse-simple.so.0", RTLD_LAZY);
  if (!dl) {
    if (err) *err = "Unable to dlopen libpulse-simple.so.0";
    return false;
  }

  // ABI-stable PulseAudio simple structs (matches pulse/sample.h & pulse/def.h)
  struct PaSampleSpec {
    int format;       // PA_SAMPLE_FLOAT32LE = 5
    uint32_t rate;
    uint8_t channels;
  };
  struct PaBufferAttr {
    uint32_t maxlength;
    uint32_t tlength;
    uint32_t prebuf;
    uint32_t minreq;
    uint32_t fragsize;
  };

  using fn_new_t = void* (*)(const char*, const char*, int, const char*, const char*,
                             const PaSampleSpec*, const void*, const PaBufferAttr*, int*);
  using fn_write_t = int (*)(void*, const void*, size_t, int*);
  using fn_free_t = void (*)(void*);

  auto fn_new = reinterpret_cast<fn_new_t>(dlsym(dl, "pa_simple_new"));
  auto fn_write = reinterpret_cast<fn_write_t>(dlsym(dl, "pa_simple_write"));
  auto fn_free = reinterpret_cast<fn_free_t>(dlsym(dl, "pa_simple_free"));
  if (!fn_new || !fn_write || !fn_free) {
    dlclose(dl);
    if (err) *err = "Missing symbols in libpulse-simple.so.0";
    return false;
  }

  PaSampleSpec ss{};
  ss.format = 5;  // PA_SAMPLE_FLOAT32LE
  ss.rate = cfg.sample_rate;
  ss.channels = 2;

  const uint32_t blk = std::min(cfg.block_frames, kMaxBlockFrames);
  const uint32_t blk_bytes = blk * 2 * sizeof(float);
  PaBufferAttr attr{};
  attr.maxlength = static_cast<uint32_t>(-1);
  attr.tlength = blk_bytes * 3;
  attr.prebuf = static_cast<uint32_t>(-1);
  attr.minreq = blk_bytes;
  attr.fragsize = static_cast<uint32_t>(-1);

  int pa_err = 0;
  // PA_STREAM_PLAYBACK = 1
  void* handle = fn_new(nullptr, "Ironfield Audio Engine", 1, nullptr, "realtime-mix",
                        &ss, nullptr, &attr, &pa_err);
  if (!handle) {
    dlclose(dl);
    if (err) *err = "pa_simple_new failed (code " + std::to_string(pa_err) + ")";
    return false;
  }

  pulse_dl_ = dl;
  pulse_handle_ = handle;
  stop_flag_.store(false, std::memory_order_release);
  hw_active_.store(true, std::memory_order_release);
  active_backend_ = DeviceBackend::PulsePipeWire;
  driver_name_ = "pipewire/pulse-simple";

  pulse_thread_ = std::thread([this, fn_write, blk]() {
    std::array<float, kMaxBlockFrames * 2> buf{};
    const size_t bytes = static_cast<size_t>(blk) * 2 * sizeof(float);
    while (!stop_flag_.load(std::memory_order_acquire)) {
      callback_(buf.data(), blk);
      int werr = 0;
      if (fn_write(pulse_handle_, buf.data(), bytes, &werr) < 0) {
        underruns_.fetch_add(1, std::memory_order_relaxed);
        hw_active_.store(false, std::memory_order_release);
        break;
      }
    }
  });
  return true;
}

bool AudioDevice::try_open_sdl3(const DeviceConfig& cfg, std::string* err) {
#ifdef IAE_HAS_SDL3_AUDIO
  bool newly_inited = false;
  if (!SDL_WasInit(SDL_INIT_AUDIO)) {
    if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
      if (err) *err = std::string("SDL_InitSubSystem(AUDIO) failed: ") + SDL_GetError();
      return false;
    }
    newly_inited = true;
  }

  auto cleanup_sdl_init = [&]() {
    if (newly_inited) SDL_QuitSubSystem(SDL_INIT_AUDIO);
  };

  const char* drv = SDL_GetCurrentAudioDriver();
  if (cfg.backend == DeviceBackend::AutoLinux &&
      (!drv || std::strcmp(drv, "dummy") == 0 || std::strcmp(drv, "disk") == 0)) {
    cleanup_sdl_init();
    if (err) *err = "SDL3 audio compiled without native Linux hardware driver (dummy only)";
    return false;
  }

  SDL_AudioSpec spec{};
  spec.format = SDL_AUDIO_F32;
  spec.channels = 2;
  spec.freq = static_cast<int>(cfg.sample_rate);

  auto* ctx = new SdlCallbackCtx{};
  ctx->cb = &callback_;
  ctx->max_frames = std::min(cfg.block_frames, kMaxBlockFrames);

  SDL_AudioStream* stream =
      SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, sdl_audio_stream_cb, ctx);
  if (!stream) {
    delete ctx;
    cleanup_sdl_init();
    if (err) *err = std::string("SDL_OpenAudioDeviceStream failed: ") + SDL_GetError();
    return false;
  }

  // Store ctx pointer in stream properties so close() can free it cleanly
  SDL_SetPointerProperty(SDL_GetAudioStreamProperties(stream), "iae.cb_ctx", ctx);

  if (!SDL_ResumeAudioStreamDevice(stream)) {
    SDL_DestroyAudioStream(stream);
    delete ctx;
    cleanup_sdl_init();
    if (err) *err = std::string("SDL_ResumeAudioStreamDevice failed: ") + SDL_GetError();
    return false;
  }

  sdl_stream_ = stream;
  sdl_audio_init_ = newly_inited;
  hw_active_.store(true, std::memory_order_release);
  active_backend_ = DeviceBackend::SDL3;
  driver_name_ = std::string("sdl3:") + (drv ? drv : "unknown");
  return true;
#else
  (void)cfg;
  if (err) *err = "SDL3 audio backend not compiled";
  return false;
#endif
}

bool AudioDevice::try_open_alsa_dlopen(const DeviceConfig& cfg, std::string* err) {
  void* dl = dlopen("libasound.so.2", RTLD_LAZY);
  if (!dl) {
    if (err) *err = "Unable to dlopen libasound.so.2";
    return false;
  }

  using fn_open_t = int (*)(void**, const char*, int, int);
  using fn_set_params_t = int (*)(void*, int, int, unsigned int, unsigned int, int, unsigned int);
  using fn_writei_t = long (*)(void*, const void*, unsigned long);
  using fn_prepare_t = int (*)(void*);
  using fn_close_t = int (*)(void*);

  auto fn_open = reinterpret_cast<fn_open_t>(dlsym(dl, "snd_pcm_open"));
  auto fn_set = reinterpret_cast<fn_set_params_t>(dlsym(dl, "snd_pcm_set_params"));
  auto fn_writei = reinterpret_cast<fn_writei_t>(dlsym(dl, "snd_pcm_writei"));
  auto fn_prepare = reinterpret_cast<fn_prepare_t>(dlsym(dl, "snd_pcm_prepare"));
  auto fn_close = reinterpret_cast<fn_close_t>(dlsym(dl, "snd_pcm_close"));

  if (!fn_open || !fn_set || !fn_writei || !fn_prepare || !fn_close) {
    dlclose(dl);
    if (err) *err = "Missing ALSA symbols in libasound.so.2";
    return false;
  }

  void* pcm = nullptr;
  // SND_PCM_STREAM_PLAYBACK = 0, mode = 0
  if (fn_open(&pcm, "default", 0, 0) < 0 || !pcm) {
    dlclose(dl);
    if (err) *err = "snd_pcm_open(default) failed";
    return false;
  }

  // SND_PCM_FORMAT_FLOAT_LE = 14, SND_PCM_ACCESS_RW_INTERLEAVED = 3
  const unsigned int latency_us =
      static_cast<unsigned int>((static_cast<double>(cfg.block_frames) * 2.0 / cfg.sample_rate) * 1e6);
  if (fn_set(pcm, 14, 3, 2, cfg.sample_rate, 1, std::max(10000u, latency_us)) < 0) {
    fn_close(pcm);
    dlclose(dl);
    if (err) *err = "snd_pcm_set_params failed";
    return false;
  }

  alsa_dl_ = dl;
  alsa_pcm_ = pcm;
  stop_flag_.store(false, std::memory_order_release);
  hw_active_.store(true, std::memory_order_release);
  active_backend_ = DeviceBackend::AlsaDirect;
  driver_name_ = "alsa:default";
  const uint32_t blk = std::min(cfg.block_frames, kMaxBlockFrames);

  alsa_thread_ = std::thread([this, fn_writei, fn_prepare, blk]() {
    std::array<float, kMaxBlockFrames * 2> buf{};
    while (!stop_flag_.load(std::memory_order_acquire)) {
      callback_(buf.data(), blk);
      const long written = fn_writei(alsa_pcm_, buf.data(), blk);
      if (written < 0) {
        underruns_.fetch_add(1, std::memory_order_relaxed);
        if (fn_prepare(alsa_pcm_) < 0) {
          hw_active_.store(false, std::memory_order_release);
          break;
        }
      }
    }
  });
  return true;
}

bool AudioDevice::open(const DeviceConfig& cfg, AudioRenderCallback callback, std::string* err) {
  close();
  sample_rate_ = std::max(8000u, cfg.sample_rate);
  block_frames_ = std::clamp(cfg.block_frames, 64u, kMaxBlockFrames);
  callback_ = std::move(callback);
  underruns_.store(0, std::memory_order_relaxed);

  if (cfg.simulate_init_failure) {
    active_backend_ = DeviceBackend::Null;
    driver_name_ = "null(simulated_init_failure)";
    hw_active_ = false;
    open_.store(false, std::memory_order_release);
    if (err) *err = "Simulated audio device initialization failure";
    return false;
  }

  if (cfg.backend == DeviceBackend::Offline) {
    active_backend_ = DeviceBackend::Offline;
    driver_name_ = "offline";
    hw_active_ = false;
    open_.store(true, std::memory_order_release);
    return true;
  }

  if (cfg.backend == DeviceBackend::Null) {
    active_backend_ = DeviceBackend::Null;
    driver_name_ = "null";
    hw_active_ = false;
    open_.store(true, std::memory_order_release);
    return true;
  }

  if (cfg.backend == DeviceBackend::PulsePipeWire || cfg.backend == DeviceBackend::AutoLinux) {
    if (try_open_pulse_dlopen(cfg, err)) {
      open_.store(true, std::memory_order_release);
      return true;
    }
    if (cfg.backend == DeviceBackend::PulsePipeWire) return false;
  }

  if (cfg.backend == DeviceBackend::AlsaDirect || cfg.backend == DeviceBackend::AutoLinux) {
    if (try_open_alsa_dlopen(cfg, err)) {
      open_.store(true, std::memory_order_release);
      return true;
    }
    if (cfg.backend == DeviceBackend::AlsaDirect) return false;
  }

  if (cfg.backend == DeviceBackend::SDL3 || cfg.backend == DeviceBackend::AutoLinux) {
    if (try_open_sdl3(cfg, err)) {
      open_.store(true, std::memory_order_release);
      return true;
    }
    if (cfg.backend == DeviceBackend::SDL3) return false;
  }

  // AutoLinux graceful degradation to Null backend so simulation never crashes
  active_backend_ = DeviceBackend::Null;
  driver_name_ = "null(fallback)";
  hw_active_ = false;
  open_.store(true, std::memory_order_release);
  return true;
}

void AudioDevice::close() {
  open_.store(false, std::memory_order_release);
  stop_flag_.store(true, std::memory_order_release);

  if (pulse_thread_.joinable()) {
    pulse_thread_.join();
  }
  if (pulse_handle_ && pulse_dl_) {
    using fn_free_t = void (*)(void*);
    auto fn_free = reinterpret_cast<fn_free_t>(dlsym(pulse_dl_, "pa_simple_free"));
    if (fn_free) fn_free(pulse_handle_);
    pulse_handle_ = nullptr;
  }
  if (pulse_dl_) {
    dlclose(pulse_dl_);
    pulse_dl_ = nullptr;
  }

  if (alsa_thread_.joinable()) {
    alsa_thread_.join();
  }
  if (alsa_pcm_ && alsa_dl_) {
    using fn_close_t = int (*)(void*);
    auto fn_close = reinterpret_cast<fn_close_t>(dlsym(alsa_dl_, "snd_pcm_close"));
    if (fn_close) fn_close(alsa_pcm_);
    alsa_pcm_ = nullptr;
  }
  if (alsa_dl_) {
    dlclose(alsa_dl_);
    alsa_dl_ = nullptr;
  }

#ifdef IAE_HAS_SDL3_AUDIO
  if (sdl_stream_) {
    auto* stream = static_cast<SDL_AudioStream*>(sdl_stream_);
    auto* ctx = static_cast<SdlCallbackCtx*>(
        SDL_GetPointerProperty(SDL_GetAudioStreamProperties(stream), "iae.cb_ctx", nullptr));
    SDL_DestroyAudioStream(stream);
    delete ctx;
    sdl_stream_ = nullptr;
  }
  if (sdl_audio_init_) {
    SDL_QuitSubSystem(SDL_INIT_AUDIO);
    sdl_audio_init_ = false;
  }
#endif

  hw_active_ = false;
}

}  // namespace iae::core
