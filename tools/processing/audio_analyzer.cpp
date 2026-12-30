#include "tools/processing/audio_analyzer.hpp"

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <fstream>
#include <iomanip>
#include <sstream>

#ifdef IAE_HAS_FFTW3F
#include <fftw3.h>
#endif

namespace iae::tools {

void make_seamless_loop(streaming::WavData& wav, uint32_t crossfade_frames) {
  const uint32_t frames = wav.frame_count();
  if (frames < 64 || wav.channels == 0) return;

  // Remove DC offset first
  for (uint16_t ch = 0; ch < wav.channels; ++ch) {
    double sum = 0.0;
    for (uint32_t f = 0; f < frames; ++f) {
      sum += wav.samples[static_cast<size_t>(f) * wav.channels + ch];
    }
    const float mean = static_cast<float>(sum / frames);
    for (uint32_t f = 0; f < frames; ++f) {
      wav.samples[static_cast<size_t>(f) * wav.channels + ch] -= mean;
    }
  }

  const uint32_t xf = std::min(crossfade_frames, frames / 4);
  if (xf < 8) return;

  // Fold the last `xf` frames into the first `xf` frames with equal-power Hann crossfade
  // and trim the tail so loop wrap is sample-continuous!
  const uint32_t out_frames = frames - xf;
  std::vector<float> out(static_cast<size_t>(out_frames) * wav.channels);
  for (uint32_t f = 0; f < out_frames; ++f) {
    for (uint16_t ch = 0; ch < wav.channels; ++ch) {
      float s = wav.samples[static_cast<size_t>(f) * wav.channels + ch];
      if (f < xf) {
        const float u = static_cast<float>(f) / static_cast<float>(xf);
        const float fade_in = std::sin(u * kPi * 0.5f);
        const float fade_out = std::cos(u * kPi * 0.5f);
        const float tail = wav.samples[static_cast<size_t>(out_frames + f) * wav.channels + ch];
        s = s * fade_in + tail * fade_out;
      }
      out[static_cast<size_t>(f) * wav.channels + ch] = s;
    }
  }

  // Smoothly align endpoint samples (first and last frame) to eliminate any residual click
  for (uint16_t ch = 0; ch < wav.channels; ++ch) {
    const float first = out[ch];
    const float last = out[static_cast<size_t>(out_frames - 1) * wav.channels + ch];
    const float mid = 0.5f * (first + last);
    out[ch] = mid;
    out[static_cast<size_t>(out_frames - 1) * wav.channels + ch] = mid;
  }

  wav.samples = std::move(out);
  wav.has_loop = true;
  wav.loop_start_frame = 0;
  wav.loop_end_frame = out_frames - 1;
}

void normalize_peak_dbfs(streaming::WavData& wav, float target_peak_dbfs) {
  float peak = 0.0f;
  for (float s : wav.samples) {
    if (std::isfinite(s)) peak = std::max(peak, std::fabs(s));
  }
  if (peak < 1e-6f) return;
  const float target_lin = db_to_linear(clampf(target_peak_dbfs, -24.0f, -0.2f));
  const float scale = target_lin / peak;
  for (float& s : wav.samples) {
    s = clampf(sanitize_float(s) * scale, -0.995f, 0.995f);
  }
}

AudioQualityMetrics analyze_wav(const streaming::WavData& wav, bool check_loop_seam) {
  AudioQualityMetrics m{};
  const uint32_t frames = wav.frame_count();
  m.duration_sec = wav.duration_sec();
  if (frames == 0 || wav.channels == 0 || wav.sample_rate < 8000 || wav.sample_rate > 192000) {
    return m;
  }

  double sum = 0.0;
  double sum_sq = 0.0;
  float peak = 0.0f;

  // K-weighting approx filter (high-shelf +4 dB @ 1.6 kHz + HPF @ 60 Hz) for LUFS estimate
  dsp::BiquadFilter kw_hpf, kw_shelf;
  kw_hpf.configure(dsp::BiquadFilter::Type::HighPass, static_cast<float>(wav.sample_rate), 60.0f,
                   0.707f);
  kw_shelf.configure(dsp::BiquadFilter::Type::HighShelf, static_cast<float>(wav.sample_rate),
                     1600.0f, 0.707f, 4.0f);
  double kw_sq = 0.0;

  for (uint32_t f = 0; f < frames; ++f) {
    float mono = 0.0f;
    for (uint16_t c = 0; c < wav.channels; ++c) {
      const float s = wav.samples[static_cast<size_t>(f) * wav.channels + c];
      if (!std::isfinite(s)) {
        m.has_nan_or_inf = true;
        continue;
      }
      peak = std::max(peak, std::fabs(s));
      sum += s;
      sum_sq += static_cast<double>(s) * s;
      mono += s;
    }
    mono /= static_cast<float>(wav.channels);
    const float kw = kw_shelf.process(kw_hpf.process(mono));
    kw_sq += static_cast<double>(kw) * kw;
  }

  const double n_total = static_cast<double>(wav.samples.size());
  m.peak_linear = peak;
  m.peak_dbfs = linear_to_db(peak);
  const float rms = static_cast<float>(std::sqrt(sum_sq / std::max(1.0, n_total)));
  m.rms_dbfs = linear_to_db(rms);
  const float kw_ms = static_cast<float>(kw_sq / std::max(1u, frames));
  m.lufs_approx = -0.691f + 10.0f * std::log10(std::max(kw_ms, 1e-10f));
  m.dc_offset = static_cast<float>(sum / std::max(1.0, n_total));
  m.transient_crest_db = m.peak_dbfs - m.rms_dbfs;
  m.clipped = (peak > 0.999f);

  // Spectral centroid via 2048-point FFT (uses FFTW3f when linked, radix-2 fallback otherwise)
  constexpr size_t kFftN = 2048;
  std::vector<float> seg(kFftN, 0.0f);
  const uint32_t start_f = (frames > kFftN) ? (frames / 4) : 0;
  for (size_t i = 0; i < kFftN && (start_f + i) < frames; ++i) {
    float mono = 0.0f;
    for (uint16_t c = 0; c < wav.channels; ++c) {
      mono += wav.samples[static_cast<size_t>(start_f + i) * wav.channels + c];
    }
    const float win = 0.5f * (1.0f - std::cos(kTwoPi * static_cast<float>(i) / (kFftN - 1)));
    seg[i] = (mono / static_cast<float>(wav.channels)) * win;
  }

  double num = 0.0, den = 0.0;
  const double bin_hz = static_cast<double>(wav.sample_rate) / kFftN;
#ifdef IAE_HAS_FFTW3F
  std::vector<fftwf_complex> out_spec(kFftN / 2 + 1);
  fftwf_plan plan = fftwf_plan_dft_r2c_1d(static_cast<int>(kFftN), seg.data(), out_spec.data(),
                                          FFTW_ESTIMATE);
  if (plan) {
    fftwf_execute(plan);
    for (size_t k = 1; k < kFftN / 2; ++k) {
      const double re = out_spec[k][0];
      const double im = out_spec[k][1];
      const double mag = std::sqrt(re * re + im * im);
      num += (k * bin_hz) * mag;
      den += mag;
    }
    fftwf_destroy_plan(plan);
  }
#else
  std::vector<std::complex<float>> fft_buf(kFftN);
  for (size_t i = 0; i < kFftN; ++i) fft_buf[i] = {seg[i], 0.0f};
  dsp::radix2_fft_inplace(fft_buf.data(), kFftN);
  for (size_t k = 1; k < kFftN / 2; ++k) {
    const double mag = std::abs(fft_buf[k]);
    num += (k * bin_hz) * mag;
    den += mag;
  }
#endif
  m.spectral_centroid_hz = (den > 1e-9) ? static_cast<float>(num / den) : 0.0f;

  // Loop seam discontinuity check
  if (check_loop_seam && frames >= 2) {
    float max_jump = 0.0f;
    for (uint16_t c = 0; c < wav.channels; ++c) {
      const float first = wav.samples[c];
      const float last = wav.samples[static_cast<size_t>(frames - 1) * wav.channels + c];
      max_jump = std::max(max_jump, std::fabs(first - last));
    }
    m.loop_seam_delta = max_jump;
  }

  m.passed = !m.has_nan_or_inf && !m.clipped && (m.peak_dbfs > -48.0f) &&
             (std::fabs(m.dc_offset) < 0.05f) && (!check_loop_seam || m.loop_seam_delta < 0.03f);
  return m;
}

namespace {

inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

// Minimal self-contained FIPS 180-4 SHA-256
std::string sha256_bytes_hex(const uint8_t* data, size_t len) {
  static constexpr std::array<uint32_t, 64> K = {
      0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
      0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
      0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
      0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
      0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
      0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
      0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
      0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
      0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
      0xc67178f2u};

  uint32_t h[8] = {0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                   0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};

  std::vector<uint8_t> msg(data, data + len);
  const uint64_t bit_len = static_cast<uint64_t>(len) * 8ull;
  msg.push_back(0x80u);
  while ((msg.size() % 64) != 56) msg.push_back(0x00u);
  for (int i = 7; i >= 0; --i) {
    msg.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu));
  }

  for (size_t chunk = 0; chunk < msg.size(); chunk += 64) {
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
      const uint8_t* p = msg.data() + chunk + i * 4;
      w[i] = (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
             (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
    }
    for (int i = 16; i < 64; ++i) {
      const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; ++i) {
      const uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const uint32_t ch = (e & f) ^ ((~e) & g);
      const uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
      const uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const uint32_t temp2 = S0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d;
    h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
  }

  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (uint32_t v : h) oss << std::setw(8) << v;
  return oss.str();
}

}  // namespace

std::string sha256_file_hex(const std::string& path) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f.is_open()) return "";
  const auto sz = f.tellg();
  if (sz < 0) return "";
  f.seekg(0, std::ios::beg);
  std::vector<uint8_t> bytes(static_cast<size_t>(sz));
  if (sz > 0 && !f.read(reinterpret_cast<char*>(bytes.data()), sz)) return "";
  return sha256_bytes_hex(bytes.data(), bytes.size());
}

}  // namespace iae::tools
