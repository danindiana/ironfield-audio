#include "dsp/dsp_primitives.hpp"

#include <algorithm>
#include <cmath>

namespace iae::dsp {

void BiquadFilter::configure(Type type, float sample_rate, float freq_hz, float q,
                             float gain_db) noexcept {
  if (type == Type::Bypass || sample_rate <= 1000.0f) {
    b0_ = 1.0f;
    b1_ = b2_ = a1_ = a2_ = 0.0f;
    return;
  }

  const float nyquist = sample_rate * 0.49f;
  const float f0 = clampf(freq_hz, 15.0f, nyquist);
  const float Q = clampf(q, 0.1f, 24.0f);
  const float w0 = kTwoPi * f0 / sample_rate;
  const float cw = std::cos(w0);
  const float sw = std::sin(w0);
  const float alpha = sw / (2.0f * Q);
  const float A = std::pow(10.0f, clampf(gain_db, -36.0f, 36.0f) / 40.0f);

  float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
  float a0 = 1.0f, a1 = 0.0f, a2 = 0.0f;

  switch (type) {
    case Type::LowPass:
      b0 = (1.0f - cw) * 0.5f;
      b1 = 1.0f - cw;
      b2 = (1.0f - cw) * 0.5f;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cw;
      a2 = 1.0f - alpha;
      break;
    case Type::HighPass:
      b0 = (1.0f + cw) * 0.5f;
      b1 = -(1.0f + cw);
      b2 = (1.0f + cw) * 0.5f;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cw;
      a2 = 1.0f - alpha;
      break;
    case Type::BandPass:
      b0 = alpha;
      b1 = 0.0f;
      b2 = -alpha;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cw;
      a2 = 1.0f - alpha;
      break;
    case Type::Notch:
      b0 = 1.0f;
      b1 = -2.0f * cw;
      b2 = 1.0f;
      a0 = 1.0f + alpha;
      a1 = -2.0f * cw;
      a2 = 1.0f - alpha;
      break;
    case Type::PeakEq:
      b0 = 1.0f + alpha * A;
      b1 = -2.0f * cw;
      b2 = 1.0f - alpha * A;
      a0 = 1.0f + alpha / A;
      a1 = -2.0f * cw;
      a2 = 1.0f - alpha / A;
      break;
    case Type::LowShelf: {
      const float sqA = std::sqrt(A);
      const float twoSqAAlpha = 2.0f * sqA * alpha;
      b0 = A * ((A + 1.0f) - (A - 1.0f) * cw + twoSqAAlpha);
      b1 = 2.0f * A * ((A - 1.0f) - (A + 1.0f) * cw);
      b2 = A * ((A + 1.0f) - (A - 1.0f) * cw - twoSqAAlpha);
      a0 = (A + 1.0f) + (A - 1.0f) * cw + twoSqAAlpha;
      a1 = -2.0f * ((A - 1.0f) + (A + 1.0f) * cw);
      a2 = (A + 1.0f) + (A - 1.0f) * cw - twoSqAAlpha;
      break;
    }
    case Type::HighShelf: {
      const float sqA = std::sqrt(A);
      const float twoSqAAlpha = 2.0f * sqA * alpha;
      b0 = A * ((A + 1.0f) + (A - 1.0f) * cw + twoSqAAlpha);
      b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cw);
      b2 = A * ((A + 1.0f) + (A - 1.0f) * cw - twoSqAAlpha);
      a0 = (A + 1.0f) - (A - 1.0f) * cw + twoSqAAlpha;
      a1 = 2.0f * ((A - 1.0f) - (A + 1.0f) * cw);
      a2 = (A + 1.0f) - (A - 1.0f) * cw - twoSqAAlpha;
      break;
    }
    case Type::Bypass:
      break;
  }

  const float inv_a0 = (std::fabs(a0) > 1e-12f) ? (1.0f / a0) : 1.0f;
  b0_ = b0 * inv_a0;
  b1_ = b1 * inv_a0;
  b2_ = b2 * inv_a0;
  a1_ = a1 * inv_a0;
  a2_ = a2 * inv_a0;
}

void HadamardFdnReverb::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  reset();
  set_parameters(0.95f, 0.35f, 0.22f, 1.0f);
}

void HadamardFdnReverb::reset() noexcept {
  for (size_t i = 0; i < 4; ++i) {
    lines_[i].fill(0.0f);
    lp_state_[i] = 0.0f;
    write_idx_[i] = 0;
  }
  early_buf_.fill(0.0f);
  early_write_ = 0;
}

void HadamardFdnReverb::set_parameters(float t60_sec, float damping_01, float early_level,
                                       float room_scale) noexcept {
  const float t60 = clampf(t60_sec, 0.12f, 6.0f);
  damp_coeff_ = clampf(damping_01, 0.05f, 0.85f);
  early_level_ = clampf(early_level, 0.0f, 1.0f);
  const float scale = clampf(room_scale, 0.25f, 2.0f) * (sample_rate_ / 48000.0f);

  for (size_t i = 0; i < 4; ++i) {
    const size_t d = static_cast<size_t>(
        clampf(static_cast<float>(kBaseDelays[i]) * scale, 64.0f, static_cast<float>(kMaxDelay - 2)));
    active_delays_[i] = d;
    active_early_taps_[i] = static_cast<size_t>(
        clampf(static_cast<float>(kEarlyTaps[i]) * scale, 16.0f, 2000.0f));
    const float delay_sec = static_cast<float>(d) / sample_rate_;
    // g = 10^(-3 * delay_sec / T60), clamped strictly < 0.985 for unconditional stability
    feedback_gain_[i] = clampf(std::pow(10.0f, -3.0f * delay_sec / t60), 0.05f, 0.975f);
  }
}

void HadamardFdnReverb::process_stereo(float in_l, float in_r, float& wet_l,
                                       float& wet_r) noexcept {
  in_l = sanitize_float(in_l, 0.0f);
  in_r = sanitize_float(in_r, 0.0f);
  const float mono = 0.5f * (in_l + in_r);

  // Early reflection taps (sample-rate & room-scale calibrated)
  early_buf_[early_write_] = mono;
  const auto read_early = [&](size_t tap) noexcept {
    return early_buf_[(early_write_ - tap) & 2047u];
  };
  const float er_l = (read_early(active_early_taps_[0]) * 0.65f +
                      read_early(active_early_taps_[2]) * 0.45f) *
                     early_level_;
  const float er_r = (read_early(active_early_taps_[1]) * 0.65f +
                      read_early(active_early_taps_[3]) * 0.45f) *
                     early_level_;
  early_write_ = (early_write_ + 1) & 2047u;

  // Read delayed FDN lines & apply HF damping (with NaN self-healing)
  float y[4];
  for (size_t i = 0; i < 4; ++i) {
    const size_t ridx = (write_idx_[i] - active_delays_[i]) & kDelayMask;
    const float raw = sanitize_float(lines_[i][ridx], 0.0f);
    lp_state_[i] = lp_state_[i] * damp_coeff_ + raw * (1.0f - damp_coeff_);
    if (!std::isfinite(lp_state_[i]) || std::fabs(lp_state_[i]) < 1e-24f) lp_state_[i] = 0.0f;
    y[i] = lp_state_[i] * feedback_gain_[i];
  }

  // Orthogonal 4x4 Hadamard feedback matrix (norm = 0.5)
  const float s0 = 0.5f * (y[0] + y[1] + y[2] + y[3]);
  const float s1 = 0.5f * (y[0] - y[1] + y[2] - y[3]);
  const float s2 = 0.5f * (y[0] + y[1] - y[2] - y[3]);
  const float s3 = 0.5f * (y[0] - y[1] - y[2] + y[3]);

  const float inject[4] = {in_l * 0.5f, in_r * 0.5f, mono * 0.5f, (in_l - in_r) * 0.35f};
  const float fb[4] = {s0, s1, s2, s3};
  for (size_t i = 0; i < 4; ++i) {
    lines_[i][write_idx_[i]] = fb[i] + inject[i];
    write_idx_[i] = (write_idx_[i] + 1) & kDelayMask;
  }

  wet_l = er_l + 0.35f * (y[0] + y[2] - 0.5f * y[3]);
  wet_r = er_r + 0.35f * (y[1] + y[3] + 0.5f * y[2]);
}

void DynamicsCompressor::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  env_ = 0.0f;
  last_gr_db_ = 0.0f;
  set_params(-14.0f, 3.0f, 8.0f, 120.0f, 0.0f);
}

void DynamicsCompressor::set_params(float threshold_db, float ratio, float attack_ms,
                                    float release_ms, float makeup_db) noexcept {
  threshold_db_ = clampf(threshold_db, -60.0f, 0.0f);
  ratio_ = clampf(ratio, 1.0f, 20.0f);
  attack_coeff_ = 1.0f - std::exp(-1.0f / (std::max(0.5f, attack_ms) * 0.001f * sample_rate_));
  release_coeff_ = 1.0f - std::exp(-1.0f / (std::max(5.0f, release_ms) * 0.001f * sample_rate_));
  makeup_lin_ = db_to_linear(makeup_db);
}

void DynamicsCompressor::process_stereo(float& l, float& r) noexcept {
  l = sanitize_float(l, 0.0f);
  r = sanitize_float(r, 0.0f);
  const float detector = std::max(std::fabs(l), std::fabs(r));
  const float coeff = (detector > env_) ? attack_coeff_ : release_coeff_;
  env_ += coeff * (detector - env_);
  if (!std::isfinite(env_) || env_ < 1e-12f) env_ = 0.0f;

  const float env_db = linear_to_db(env_);
  float gr_db = 0.0f;
  if (env_db > threshold_db_) {
    const float excess = env_db - threshold_db_;
    gr_db = excess * (1.0f - 1.0f / ratio_);
  }
  last_gr_db_ = gr_db;
  const float g = db_to_linear(-gr_db) * makeup_lin_;
  l *= g;
  r *= g;
}

void LookaheadLimiter::init(float sample_rate, float ceiling_db, float release_ms) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  set_ceiling_and_release(ceiling_db, release_ms);
  reset();
}

void LookaheadLimiter::set_ceiling_and_release(float ceiling_db, float release_ms) noexcept {
  ceiling_lin_ = db_to_linear(clampf(ceiling_db, -12.0f, -0.05f));
  // Smooth attack across ~half the lookahead window + configurable release
  attack_coeff_ = 1.0f - std::exp(-3.0f / static_cast<float>(kLookaheadSamples));
  release_coeff_ = std::exp(-1.0f / (std::max(10.0f, release_ms) * 0.001f * sample_rate_));
}

void LookaheadLimiter::reset() noexcept {
  buf_l_.fill(0.0f);
  buf_r_.fill(0.0f);
  peak_ring_.fill(0.0f);
  write_pos_ = 0;
  gain_ = 1.0f;
  last_gr_db_ = 0.0f;
}

void LookaheadLimiter::process_stereo(float& l, float& r) noexcept {
  l = sanitize_float(l, 0.0f);
  r = sanitize_float(r, 0.0f);

  // Pull delayed output sample and push incoming sample + its instantaneous stereo peak
  const float out_l = buf_l_[write_pos_];
  const float out_r = buf_r_[write_pos_];
  buf_l_[write_pos_] = l;
  buf_r_[write_pos_] = r;
  peak_ring_[write_pos_] = std::max(std::fabs(l), std::fabs(r));
  write_pos_ = (write_pos_ + 1) % kLookaheadSamples;

  // True sliding-window maximum across all 128 lookahead samples (prevents premature release/pumping!)
  float window_peak = std::max(std::fabs(out_l), std::fabs(out_r));
  for (size_t i = 0; i < kLookaheadSamples; ++i) {
    window_peak = std::max(window_peak, peak_ring_[i]);
  }

  const float target_gain = (window_peak > ceiling_lin_) ? (ceiling_lin_ / window_peak) : 1.0f;
  if (target_gain < gain_) {
    // Smooth anticipatory ramp-down over lookahead window; snap down immediately if output would exceed ceiling
    const float out_pk = std::max(std::fabs(out_l), std::fabs(out_r));
    const float required_now = (out_pk > ceiling_lin_) ? (ceiling_lin_ / out_pk) : 1.0f;
    gain_ = std::min(required_now, gain_ + attack_coeff_ * (target_gain - gain_));
  } else {
    gain_ = release_coeff_ * gain_ + (1.0f - release_coeff_) * target_gain;
  }

  float final_l = out_l * gain_;
  float final_r = out_r * gain_;
  // Hard brickwall safety clamp
  final_l = clampf(final_l, -ceiling_lin_, ceiling_lin_);
  final_r = clampf(final_r, -ceiling_lin_, ceiling_lin_);

  last_gr_db_ = std::max(0.0f, -linear_to_db(gain_));
  l = final_l;
  r = final_r;
}

void RadioFilterChain::init(float sample_rate) noexcept {
  hpf_.configure(BiquadFilter::Type::HighPass, sample_rate, 340.0f, 0.85f);
  lpf_.configure(BiquadFilter::Type::LowPass, sample_rate, 2900.0f, 0.9f);
  mid_peak_.configure(BiquadFilter::Type::PeakEq, sample_rate, 1450.0f, 1.4f, 4.5f);
  reset();
}

void RadioFilterChain::reset() noexcept {
  hpf_.reset();
  lpf_.reset();
  mid_peak_.reset();
}

float RadioFilterChain::process(float x, float static_level) noexcept {
  float y = hpf_.process(x);
  y = mid_peak_.process(y);
  // Subtle nonlinear radio transceiver overdrive
  y = std::tanh(y * 2.2f) * 0.72f;
  y += rng_.next_bipolar() * static_level;
  y = lpf_.process(y);
  return y;
}

void radix2_fft_inplace(std::complex<float>* data, size_t n) noexcept {
  if (n < 2 || (n & (n - 1)) != 0) return;

  // Bit-reversal permutation
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) std::swap(data[i], data[j]);
  }

  // Butterfly stages
  for (size_t len = 2; len <= n; len <<= 1) {
    const float ang = -kTwoPi / static_cast<float>(len);
    const std::complex<float> wlen(std::cos(ang), std::sin(ang));
    for (size_t i = 0; i < n; i += len) {
      std::complex<float> w(1.0f, 0.0f);
      const size_t half = len >> 1;
      for (size_t j = 0; j < half; ++j) {
        const std::complex<float> u = data[i + j];
        const std::complex<float> v = data[i + j + half] * w;
        data[i + j] = u + v;
        data[i + j + half] = u - v;
        w *= wlen;
      }
    }
  }
}

void compute_magnitude_spectrum_db(const float* samples, size_t n, float* out_bins_db,
                                   std::complex<float>* scratch) noexcept {
  if (!samples || !out_bins_db || !scratch || n < 2 || (n & (n - 1)) != 0) return;
  const float inv_nm1 = 1.0f / static_cast<float>(n - 1);
  for (size_t i = 0; i < n; ++i) {
    const float win = 0.5f * (1.0f - std::cos(kTwoPi * static_cast<float>(i) * inv_nm1));
    scratch[i] = std::complex<float>(samples[i] * win, 0.0f);
  }
  radix2_fft_inplace(scratch, n);
  const float norm = 2.0f / static_cast<float>(n);
  const size_t bins = n >> 1;
  for (size_t k = 0; k < bins; ++k) {
    const float mag = std::abs(scratch[k]) * norm;
    out_bins_db[k] = clampf(linear_to_db(mag), -100.0f, 0.0f);
  }
}

}  // namespace iae::dsp
