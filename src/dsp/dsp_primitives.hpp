#pragma once

#include "core/audio_types.hpp"

#include <array>
#include <complex>
#include <cstdint>
#include <vector>

namespace iae::dsp {

// Fast deterministic xorshift32 PRNG (RT-safe, zero allocations)
class FastRng {
 public:
  FastRng() noexcept = default;
  explicit FastRng(uint32_t seed) noexcept : state_(seed ? seed : 0x1A0E5EEDu) {}

  void seed(uint32_t s) noexcept { state_ = s ? s : 0x1A0E5EEDu; }

  uint32_t next_u32() noexcept {
    uint32_t x = state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state_ = x;
    return x;
  }

  // Uniform [-1, 1]
  float next_bipolar() noexcept {
    return static_cast<float>(static_cast<int32_t>(next_u32())) * (1.0f / 2147483648.0f);
  }

  // Uniform [0, 1]
  float next_unipolar() noexcept {
    return static_cast<float>(next_u32() & 0x00FFFFFFu) * (1.0f / 16777216.0f);
  }

 private:
  uint32_t state_ = 0x1A0E5EEDu;
};

// Paul Kellet pink-noise approximation (RT-safe)
class PinkNoise {
 public:
  PinkNoise() noexcept = default;
  explicit PinkNoise(uint32_t seed) noexcept : rng_(seed) {}
  void seed(uint32_t s) noexcept { rng_.seed(s); }

  float next() noexcept {
    const float w = rng_.next_bipolar();
    b0_ = 0.99886f * b0_ + w * 0.0555179f;
    b1_ = 0.99332f * b1_ + w * 0.0750759f;
    b2_ = 0.96900f * b2_ + w * 0.1538520f;
    b3_ = 0.86650f * b3_ + w * 0.3104856f;
    b4_ = 0.55000f * b4_ + w * 0.5329522f;
    b5_ = -0.7616f * b5_ - w * 0.0168980f;
    const float out = (b0_ + b1_ + b2_ + b3_ + b4_ + b5_ + b6_ + w * 0.5362f) * 0.11f;
    b6_ = w * 0.115926f;
    return out;
  }

 private:
  FastRng rng_{0x51A0CAFEu};
  float b0_ = 0.0f, b1_ = 0.0f, b2_ = 0.0f, b3_ = 0.0f, b4_ = 0.0f, b5_ = 0.0f, b6_ = 0.0f;
};

// Direct Form II Transposed Biquad Filter (RBJ Audio EQ Cookbook)
class BiquadFilter {
 public:
  enum class Type : uint8_t {
    Bypass = 0,
    LowPass = 1,
    HighPass = 2,
    BandPass = 3,
    PeakEq = 4,
    LowShelf = 5,
    HighShelf = 6,
    Notch = 7
  };

  void reset() noexcept { z1_ = z2_ = 0.0f; }

  void configure(Type type, float sample_rate, float freq_hz, float q = 0.7071f,
                 float gain_db = 0.0f) noexcept;

  inline float process(float x) noexcept {
    x = sanitize_float(x, 0.0f);
    const float y = b0_ * x + z1_;
    z1_ = b1_ * x - a1_ * y + z2_;
    z2_ = b2_ * x - a2_ * y;
    // Flush denormals and self-heal any transient NaN/Inf
    if (!std::isfinite(z1_) || std::fabs(z1_) < 1e-24f) z1_ = 0.0f;
    if (!std::isfinite(z2_) || std::fabs(z2_) < 1e-24f) z2_ = 0.0f;
    return std::isfinite(y) ? y : 0.0f;
  }

 private:
  float b0_ = 1.0f, b1_ = 0.0f, b2_ = 0.0f;
  float a1_ = 0.0f, a2_ = 0.0f;
  float z1_ = 0.0f, z2_ = 0.0f;
};

// Fixed-capacity fractional delay line (zero heap allocs)
template <size_t MaxDelaySamples>
class FractionalDelayLine {
  static_assert((MaxDelaySamples & (MaxDelaySamples - 1)) == 0,
                "FractionalDelayLine size must be power of two");

 public:
  void clear() noexcept {
    buf_.fill(0.0f);
    write_pos_ = 0;
  }

  inline void push(float x) noexcept {
    buf_[write_pos_] = x;
    write_pos_ = (write_pos_ + 1) & kMask;
  }

  inline float read_linear(float delay_samples) const noexcept {
    const float d = clampf(delay_samples, 0.0f, static_cast<float>(MaxDelaySamples - 2));
    const size_t i0 = static_cast<size_t>(d);
    const float frac = d - static_cast<float>(i0);
    const size_t idx0 = (write_pos_ - 1 - i0) & kMask;
    const size_t idx1 = (idx0 - 1) & kMask;
    return buf_[idx0] * (1.0f - frac) + buf_[idx1] * frac;
  }

 private:
  static constexpr size_t kMask = MaxDelaySamples - 1;
  std::array<float, MaxDelaySamples> buf_{};
  size_t write_pos_ = 0;
};

// 4-Channel Hadamard Feedback Delay Network Reverberator (RT-safe, fixed buffers)
class HadamardFdnReverb {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;

  // t60_sec: reverberation decay time [0.15, 6.0], damping_01: HF absorption [0, 1]
  void set_parameters(float t60_sec, float damping_01, float early_level,
                      float room_scale = 1.0f) noexcept;

  void process_stereo(float in_l, float in_r, float& wet_l, float& wet_r) noexcept;

 private:
  static constexpr size_t kMaxDelay = 8192;
  static constexpr size_t kDelayMask = kMaxDelay - 1;
  static constexpr std::array<size_t, 4> kBaseDelays = {1499, 2111, 2857, 3691};
  static constexpr std::array<size_t, 4> kEarlyTaps = {191, 419, 677, 941};

  float sample_rate_ = 48000.0f;
  float feedback_gain_[4]{0.7f, 0.7f, 0.7f, 0.7f};
  float damp_coeff_ = 0.35f;
  float early_level_ = 0.25f;
  size_t active_delays_[4]{1499, 2111, 2857, 3691};
  size_t active_early_taps_[4]{191, 419, 677, 941};
  float lp_state_[4]{0.0f, 0.0f, 0.0f, 0.0f};
  size_t write_idx_[4]{0, 0, 0, 0};
  std::array<std::array<float, kMaxDelay>, 4> lines_{};
  std::array<float, 2048> early_buf_{};
  size_t early_write_ = 0;
};

// Stereo RMS/Peak Compressor (RT-safe)
class DynamicsCompressor {
 public:
  void init(float sample_rate) noexcept;
  void set_params(float threshold_db, float ratio, float attack_ms, float release_ms,
                  float makeup_db) noexcept;
  void process_stereo(float& l, float& r) noexcept;
  float last_gain_reduction_db() const noexcept { return last_gr_db_; }

 private:
  float sample_rate_ = 48000.0f;
  float threshold_db_ = -14.0f;
  float ratio_ = 3.0f;
  float attack_coeff_ = 0.01f;
  float release_coeff_ = 0.001f;
  float makeup_lin_ = 1.0f;
  float env_ = 0.0f;
  float last_gr_db_ = 0.0f;
};

// Lookahead Brickwall Limiter (guaranteed clipping prevention, RT-safe)
class LookaheadLimiter {
 public:
  void init(float sample_rate, float ceiling_db = -0.3f, float release_ms = 60.0f) noexcept;
  void set_ceiling_and_release(float ceiling_db, float release_ms) noexcept;
  void reset() noexcept;
  void process_stereo(float& l, float& r) noexcept;
  float last_gain_reduction_db() const noexcept { return last_gr_db_; }
  float ceiling_linear() const noexcept { return ceiling_lin_; }

 private:
  static constexpr size_t kLookaheadSamples = 128;  // ~2.67 ms @ 48 kHz
  float sample_rate_ = 48000.0f;
  float ceiling_lin_ = 0.966f;
  float attack_coeff_ = 0.03f;
  float release_coeff_ = 0.999f;
  float gain_ = 1.0f;
  float last_gr_db_ = 0.0f;
  size_t write_pos_ = 0;
  std::array<float, kLookaheadSamples> buf_l_{};
  std::array<float, kLookaheadSamples> buf_r_{};
  std::array<float, kLookaheadSamples> peak_ring_{};
};

// Tactical Radio Bandpass + Saturation + Squelch DSP
class RadioFilterChain {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;
  float process(float x, float static_level = 0.015f) noexcept;

 private:
  BiquadFilter hpf_;
  BiquadFilter lpf_;
  BiquadFilter mid_peak_;
  FastRng rng_{0x9AD1001u};
};

// Iterative in-place Radix-2 Cooley-Tukey FFT (power-of-two N, zero allocations)
void radix2_fft_inplace(std::complex<float>* data, size_t n) noexcept;

// Compute magnitude spectrum (dBFS, size N/2) using Hann window into caller-owned buffer
void compute_magnitude_spectrum_db(const float* samples, size_t n, float* out_bins_db,
                                   std::complex<float>* scratch) noexcept;

}  // namespace iae::dsp
