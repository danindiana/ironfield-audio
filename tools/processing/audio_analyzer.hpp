#pragma once

#include "streaming/wav_io.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace iae::tools {

struct AudioQualityMetrics {
  double duration_sec = 0.0;
  float peak_linear = 0.0f;
  float peak_dbfs = -120.0f;
  float rms_dbfs = -120.0f;
  float lufs_approx = -120.0f;
  float dc_offset = 0.0f;
  float spectral_centroid_hz = 0.0f;
  float transient_crest_db = 0.0f;
  float loop_seam_delta = 0.0f;  // Max sample discontinuity across loop wrap
  bool has_nan_or_inf = false;
  bool clipped = false;
  bool passed = false;
};

// Apply DC-blocking highpass, equal-power seamless loop crossfade, and peak normalization
void make_seamless_loop(streaming::WavData& wav, uint32_t crossfade_frames);
void normalize_peak_dbfs(streaming::WavData& wav, float target_peak_dbfs = -1.5f);

// Analyze loudness, spectral centroid, transient crest factor, DC offset, and loop continuity
AudioQualityMetrics analyze_wav(const streaming::WavData& wav, bool check_loop_seam);

// Self-contained SHA-256 hex digest of a file on disk (zero OpenSSL dependency)
std::string sha256_file_hex(const std::string& path);

}  // namespace iae::tools
