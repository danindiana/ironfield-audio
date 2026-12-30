#include "streaming/wav_io.hpp"

#include "core/audio_types.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

namespace iae::streaming {

namespace {

uint16_t read_u16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

void write_u16(std::ofstream& f, uint16_t v) {
  uint8_t b[2] = {static_cast<uint8_t>(v & 0xFFu), static_cast<uint8_t>((v >> 8) & 0xFFu)};
  f.write(reinterpret_cast<const char*>(b), 2);
}

void write_u32(std::ofstream& f, uint32_t v) {
  uint8_t b[4] = {
      static_cast<uint8_t>(v & 0xFFu),
      static_cast<uint8_t>((v >> 8) & 0xFFu),
      static_cast<uint8_t>((v >> 16) & 0xFFu),
      static_cast<uint8_t>((v >> 24) & 0xFFu),
  };
  f.write(reinterpret_cast<const char*>(b), 4);
}

}  // namespace

bool load_wav_file(const std::string& path, WavData& out, std::string* err) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  if (!f.is_open()) {
    if (err) *err = "Unable to open WAV file: " + path;
    return false;
  }
  const std::streamsize sz = f.tellg();
  constexpr std::streamsize kMaxWavFileBytes = 256LL * 1024LL * 1024LL;
  if (sz < 44 || sz > kMaxWavFileBytes) {
    if (err) *err = "WAV file size out of safe bounds: " + path;
    return false;
  }
  f.seekg(0, std::ios::beg);
  std::vector<uint8_t> bytes(static_cast<size_t>(sz));
  if (!f.read(reinterpret_cast<char*>(bytes.data()), sz)) {
    if (err) *err = "Failed to read WAV bytes: " + path;
    return false;
  }

  if (std::memcmp(bytes.data(), "RIFF", 4) != 0 ||
      std::memcmp(bytes.data() + 8, "WAVE", 4) != 0) {
    if (err) *err = "Invalid RIFF/WAVE header: " + path;
    return false;
  }

  uint16_t audio_format = 0;
  uint16_t channels = 0;
  uint32_t sample_rate = 0;
  uint16_t bits_per_sample = 0;
  const uint8_t* data_ptr = nullptr;
  uint32_t data_size = 0;
  out = WavData{};

  uint64_t pos = 12;
  const uint64_t total_sz = static_cast<uint64_t>(bytes.size());
  while (pos + 8 <= total_sz) {
    const uint8_t* id = bytes.data() + pos;
    const uint64_t chunk_sz = read_u32(bytes.data() + pos + 4);
    pos += 8;
    if (chunk_sz > total_sz - pos) break;

    if (std::memcmp(id, "fmt ", 4) == 0 && chunk_sz >= 16) {
      audio_format = read_u16(bytes.data() + pos);
      channels = read_u16(bytes.data() + pos + 2);
      sample_rate = read_u32(bytes.data() + pos + 4);
      bits_per_sample = read_u16(bytes.data() + pos + 14);
    } else if (std::memcmp(id, "data", 4) == 0) {
      data_ptr = bytes.data() + pos;
      data_size = static_cast<uint32_t>(chunk_sz);
    } else if (std::memcmp(id, "smpl", 4) == 0 && chunk_sz >= 60) {
      const uint32_t num_loops = read_u32(bytes.data() + pos + 28);
      if (num_loops >= 1) {
        out.has_loop = true;
        out.loop_start_frame = read_u32(bytes.data() + pos + 36 + 8);
        out.loop_end_frame = read_u32(bytes.data() + pos + 36 + 12);
      }
    }

    pos += chunk_sz + (chunk_sz & 1ull);
  }

  if (!data_ptr || channels == 0 || channels > 8 || sample_rate < 8000 || sample_rate > 192000) {
    if (err) *err = "Invalid or missing fmt/data chunk in WAV: " + path;
    return false;
  }

  out.channels = channels;
  out.sample_rate = sample_rate;

  if (audio_format == 1 && bits_per_sample == 16) {
    const size_t n_samples = data_size / 2;
    out.samples.resize(n_samples);
    for (size_t i = 0; i < n_samples; ++i) {
      const int16_t s = static_cast<int16_t>(read_u16(data_ptr + i * 2));
      out.samples[i] = static_cast<float>(s) * (1.0f / 32768.0f);
    }
  } else if (audio_format == 1 && bits_per_sample == 24) {
    const size_t n_samples = data_size / 3;
    out.samples.resize(n_samples);
    for (size_t i = 0; i < n_samples; ++i) {
      const uint8_t* p = data_ptr + i * 3;
      int32_t v = static_cast<int32_t>(p[0]) | (static_cast<int32_t>(p[1]) << 8) |
                  (static_cast<int32_t>(p[2]) << 16);
      if (v & 0x800000) v |= ~0xFFFFFF;
      out.samples[i] = static_cast<float>(v) * (1.0f / 8388608.0f);
    }
  } else if (audio_format == 3 && bits_per_sample == 32) {
    const size_t n_samples = data_size / 4;
    out.samples.resize(n_samples);
    for (size_t i = 0; i < n_samples; ++i) {
      float v = 0.0f;
      std::memcpy(&v, data_ptr + i * 4, 4);
      out.samples[i] = clampf(v, -1.0f, 1.0f);
    }
  } else {
    if (err) *err = "Unsupported WAV format/bit-depth in " + path;
    return false;
  }

  return true;
}

bool write_wav_file(const std::string& path, const WavData& data, bool float32_format,
                    std::string* err) {
  if (data.channels == 0 || data.sample_rate == 0) {
    if (err) *err = "Invalid WAV parameters";
    return false;
  }
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  if (!f.is_open()) {
    if (err) *err = "Failed to open output WAV for writing: " + path;
    return false;
  }

  const uint16_t audio_format = float32_format ? 3 : 1;
  const uint16_t bits_per_sample = float32_format ? 32 : 16;
  const uint16_t bytes_per_sample = bits_per_sample / 8;
  const uint16_t block_align = data.channels * bytes_per_sample;
  const uint32_t byte_rate = data.sample_rate * block_align;
  const uint32_t data_bytes = static_cast<uint32_t>(data.samples.size() * bytes_per_sample);
  const uint32_t smpl_chunk_bytes = data.has_loop ? (8 + 60) : 0;
  const uint32_t riff_size = 4 + (8 + 16) + (8 + data_bytes) + smpl_chunk_bytes;

  f.write("RIFF", 4);
  write_u32(f, riff_size);
  f.write("WAVE", 4);

  // fmt chunk
  f.write("fmt ", 4);
  write_u32(f, 16);
  write_u16(f, audio_format);
  write_u16(f, data.channels);
  write_u32(f, data.sample_rate);
  write_u32(f, byte_rate);
  write_u16(f, block_align);
  write_u16(f, bits_per_sample);

  // data chunk
  f.write("data", 4);
  write_u32(f, data_bytes);
  if (float32_format) {
    for (float s : data.samples) {
      const float clamped = clampf(s, -1.0f, 1.0f);
      f.write(reinterpret_cast<const char*>(&clamped), 4);
    }
  } else {
    for (float s : data.samples) {
      const float clamped = clampf(s, -1.0f, 1.0f);
      const int32_t q = static_cast<int32_t>(std::lrint(clamped * 32767.0f));
      const int16_t s16 = static_cast<int16_t>(std::max(-32768, std::min(32767, q)));
      write_u16(f, static_cast<uint16_t>(s16));
    }
  }

  // optional smpl chunk for loop metadata
  if (data.has_loop) {
    f.write("smpl", 4);
    write_u32(f, 60);
    for (int i = 0; i < 7; ++i) write_u32(f, 0);
    write_u32(f, 1);  // cSampleLoops = 1
    write_u32(f, 0);  // cbSamplerData
    // SampleLoop struct (24 bytes)
    write_u32(f, 0);  // cue point id
    write_u32(f, 0);  // type = forward loop
    write_u32(f, data.loop_start_frame);
    write_u32(f, data.loop_end_frame);
    write_u32(f, 0);  // fraction
    write_u32(f, 0);  // play count (0 = infinite)
  }

  return f.good();
}

WavData resample_wav(const WavData& src, uint32_t target_sample_rate) {
  if (src.sample_rate == target_sample_rate || src.frame_count() < 2 || src.channels == 0) {
    return src;
  }
  const uint32_t src_frames = src.frame_count();
  const double ratio = static_cast<double>(target_sample_rate) / src.sample_rate;
  const uint32_t dst_frames = std::max(1u, static_cast<uint32_t>(std::llround(src_frames * ratio)));

  WavData dst;
  dst.sample_rate = target_sample_rate;
  dst.channels = src.channels;
  dst.samples.resize(static_cast<size_t>(dst_frames) * src.channels);
  dst.has_loop = src.has_loop;
  if (src.has_loop) {
    dst.loop_start_frame = static_cast<uint32_t>(std::llround(src.loop_start_frame * ratio));
    dst.loop_end_frame =
        std::min(dst_frames - 1, static_cast<uint32_t>(std::llround(src.loop_end_frame * ratio)));
  }

  auto get_sample = [&](int64_t frame, uint16_t ch) -> float {
    const int64_t f = std::max<int64_t>(0, std::min<int64_t>(src_frames - 1, frame));
    return src.samples[static_cast<size_t>(f) * src.channels + ch];
  };

  for (uint32_t i = 0; i < dst_frames; ++i) {
    const double src_pos = static_cast<double>(i) / ratio;
    const int64_t idx = static_cast<int64_t>(std::floor(src_pos));
    const float t = static_cast<float>(src_pos - static_cast<double>(idx));
    const float t2 = t * t;
    const float t3 = t2 * t;
    for (uint16_t ch = 0; ch < src.channels; ++ch) {
      const float y0 = get_sample(idx - 1, ch);
      const float y1 = get_sample(idx, ch);
      const float y2 = get_sample(idx + 1, ch);
      const float y3 = get_sample(idx + 2, ch);
      // Catmull-Rom cubic interpolation
      const float v = 0.5f * ((2.0f * y1) + (-y0 + y2) * t +
                              (2.0f * y0 - 5.0f * y1 + 4.0f * y2 - y3) * t2 +
                              (-y0 + 3.0f * y1 - 3.0f * y2 + y3) * t3);
      dst.samples[static_cast<size_t>(i) * src.channels + ch] = clampf(v, -1.0f, 1.0f);
    }
  }
  return dst;
}

}  // namespace iae::streaming
