#include "streaming/audio_streaming.hpp"

#include "core/audio_types.hpp"

#include <algorithm>
#include <cmath>

namespace iae::streaming {

std::shared_ptr<const AudioClip> AudioResourceCache::load_clip(const std::string& clip_id,
                                                               const std::string& path) {
  {
    std::lock_guard<std::mutex> lk(mutex_);
    auto it = clips_.find(clip_id);
    if (it != clips_.end()) return it->second;
  }

  WavData wav;
  std::string err;
  if (!load_wav_file(path, wav, &err)) {
    missing_count_.fetch_add(1, std::memory_order_relaxed);
    return nullptr;
  }
  if (wav.sample_rate != target_sample_rate_) {
    wav = resample_wav(wav, target_sample_rate_);
  }

  auto clip = std::make_shared<AudioClip>();
  clip->id = clip_id;
  clip->source_path = path;
  clip->sample_rate = wav.sample_rate;
  clip->channels = wav.channels;
  clip->frame_count = wav.frame_count();
  clip->has_loop = wav.has_loop;
  clip->loop_start_frame = wav.loop_start_frame;
  clip->loop_end_frame = wav.loop_end_frame;
  clip->mono_samples.resize(clip->frame_count);

  if (wav.channels == 1) {
    clip->mono_samples = std::move(wav.samples);
  } else {
    const float inv_ch = 1.0f / static_cast<float>(wav.channels);
    for (uint32_t f = 0; f < clip->frame_count; ++f) {
      float sum = 0.0f;
      for (uint16_t c = 0; c < wav.channels; ++c) {
        sum += wav.samples[static_cast<size_t>(f) * wav.channels + c];
      }
      clip->mono_samples[f] = sum * inv_ch;
    }
  }

  std::lock_guard<std::mutex> lk(mutex_);
  clips_[clip_id] = clip;
  return clip;
}

std::shared_ptr<const AudioClip> AudioResourceCache::get_clip(const std::string& clip_id) const {
  std::lock_guard<std::mutex> lk(mutex_);
  auto it = clips_.find(clip_id);
  return (it != clips_.end()) ? it->second : nullptr;
}

void AudioResourceCache::register_procedural_clip(std::shared_ptr<AudioClip> clip) {
  if (!clip) return;
  std::lock_guard<std::mutex> lk(mutex_);
  clips_[clip->id] = std::move(clip);
}

void AudioResourceCache::clear() {
  std::lock_guard<std::mutex> lk(mutex_);
  clips_.clear();
}

size_t AudioResourceCache::clip_count() const {
  std::lock_guard<std::mutex> lk(mutex_);
  return clips_.size();
}

uint64_t AudioResourceCache::total_memory_bytes() const {
  std::lock_guard<std::mutex> lk(mutex_);
  uint64_t bytes = 0;
  for (const auto& [k, v] : clips_) {
    if (v) bytes += v->mono_samples.size() * sizeof(float) + sizeof(AudioClip);
  }
  return bytes;
}

bool DoubleBufferedAudioStream::open(const std::string& wav_path, bool loop) {
  close();
  file_.open(wav_path, std::ios::binary | std::ios::ate);
  if (!file_.is_open()) return false;
  const std::streamoff raw_sz = file_.tellg();
  if (raw_sz < 44) {
    close();
    return false;
  }
  const uint64_t file_size = static_cast<uint64_t>(raw_sz);
  file_.seekg(0, std::ios::beg);

  uint8_t hdr[12]{};
  if (!file_.read(reinterpret_cast<char*>(hdr), 12)) {
    close();
    return false;
  }
  if (std::memcmp(hdr, "RIFF", 4) != 0 || std::memcmp(hdr + 8, "WAVE", 4) != 0) {
    close();
    return false;
  }

  auto rd16 = [](const uint8_t* p) -> uint16_t {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  };
  auto rd32 = [](const uint8_t* p) -> uint32_t {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
  };

  bool got_fmt = false, got_data = false;
  uint64_t data_bytes = 0;
  uint64_t pos = 12;
  while (pos + 8 <= file_size && file_.good()) {
    uint8_t chdr[8]{};
    if (!file_.read(reinterpret_cast<char*>(chdr), 8)) break;
    pos += 8;
    const uint64_t csz = rd32(chdr + 4);
    if (csz > file_size - pos) {
      if (std::memcmp(chdr, "data", 4) == 0) {
        data_offset_bytes_ = pos;
        data_bytes = file_size - pos;
        got_data = true;
      }
      break;
    }
    if (std::memcmp(chdr, "fmt ", 4) == 0 && csz >= 16) {
      uint8_t fbuf[16]{};
      if (!file_.read(reinterpret_cast<char*>(fbuf), 16)) break;
      audio_format_ = rd16(fbuf);
      channels_ = rd16(fbuf + 2);
      sample_rate_ = rd32(fbuf + 4);
      bits_per_sample_ = rd16(fbuf + 14);
      got_fmt = true;
    } else if (std::memcmp(chdr, "data", 4) == 0) {
      data_offset_bytes_ = pos;
      data_bytes = csz;
      got_data = true;
      break;
    }
    const uint64_t padded = csz + (csz & 1ull);
    if (padded > file_size - pos) break;
    pos += padded;
    file_.seekg(static_cast<std::streamoff>(pos), std::ios::beg);
  }

  const bool supported = (audio_format_ == 1 && bits_per_sample_ == 16) ||
                         (audio_format_ == 3 && bits_per_sample_ == 32);
  if (!got_fmt || !got_data || !supported || channels_ == 0 || channels_ > 8 ||
      sample_rate_ < 8000 || sample_rate_ > 192000) {
    close();
    return false;
  }

  const uint32_t frame_bytes = static_cast<uint32_t>(channels_) * (bits_per_sample_ / 8u);
  const uint64_t safe_data_bytes = std::min(data_bytes, file_size - data_offset_bytes_);
  total_frames_ = static_cast<uint32_t>(
      std::min<uint64_t>(safe_data_bytes / std::max(1u, frame_bytes), 0x7FFFFFFFull));
  if (total_frames_ == 0) {
    close();
    return false;
  }

  io_scratch_.resize(static_cast<size_t>(kPageFrames) * frame_bytes);
  path_ = wav_path;
  loop_ = loop;
  file_cursor_ = 0;
  rt_page_ = 0;
  rt_cursor_ = 0;
  refill_page(0);
  refill_page(1);
  open_.store(true, std::memory_order_release);
  return true;
}

void DoubleBufferedAudioStream::close() {
  open_.store(false, std::memory_order_release);
  for (auto& p : pages_) {
    p.ready.store(false, std::memory_order_release);
    p.valid_frames.store(0, std::memory_order_release);
  }
  if (file_.is_open()) file_.close();
  io_scratch_.clear();
  total_frames_ = 0;
  file_cursor_ = 0;
}

void DoubleBufferedAudioStream::refill_page(int page_idx) {
  Page& page = pages_[page_idx];
  if (!file_.is_open() || total_frames_ == 0 || channels_ == 0) {
    page.valid_frames.store(0, std::memory_order_release);
    page.ready.store(false, std::memory_order_release);
    return;
  }

  const uint32_t bps = bits_per_sample_ / 8u;
  const uint32_t frame_bytes = static_cast<uint32_t>(channels_) * bps;
  const float inv_ch = 1.0f / static_cast<float>(channels_);
  uint32_t filled = 0;

  while (filled < kPageFrames) {
    if (file_cursor_ >= total_frames_) {
      if (loop_) {
        file_cursor_ = 0;
      } else {
        break;
      }
    }
    const uint32_t want = std::min(static_cast<uint32_t>(kPageFrames) - filled,
                                   total_frames_ - file_cursor_);
    const uint64_t byte_off = data_offset_bytes_ + static_cast<uint64_t>(file_cursor_) * frame_bytes;
    file_.clear();
    file_.seekg(static_cast<std::streamoff>(byte_off), std::ios::beg);
    file_.read(reinterpret_cast<char*>(io_scratch_.data()),
               static_cast<std::streamsize>(want) * frame_bytes);
    const uint32_t got_frames = static_cast<uint32_t>(file_.gcount()) / frame_bytes;
    if (got_frames == 0) break;

    for (uint32_t f = 0; f < got_frames; ++f) {
      float sum = 0.0f;
      const uint8_t* fp = io_scratch_.data() + static_cast<size_t>(f) * frame_bytes;
      for (uint16_t c = 0; c < channels_; ++c) {
        if (audio_format_ == 1 && bits_per_sample_ == 16) {
          const int16_t s16 = static_cast<int16_t>(
              static_cast<uint16_t>(fp[c * 2]) | (static_cast<uint16_t>(fp[c * 2 + 1]) << 8));
          sum += static_cast<float>(s16) * (1.0f / 32768.0f);
        } else {
          float vf = 0.0f;
          std::memcpy(&vf, fp + c * 4, 4);
          sum += clampf(vf, -1.0f, 1.0f);
        }
      }
      page.samples[filled++] = sum * inv_ch;
    }
    file_cursor_ += got_frames;
  }

  page.valid_frames.store(filled, std::memory_order_release);
  page.ready.store(filled > 0, std::memory_order_release);
}

void DoubleBufferedAudioStream::service_io() {
  if (!open_.load(std::memory_order_acquire)) return;
  for (int i = 0; i < 2; ++i) {
    if (!pages_[i].ready.load(std::memory_order_acquire)) {
      refill_page(i);
    }
  }
}

float DoubleBufferedAudioStream::read_next_mono_rt() noexcept {
  if (!open_.load(std::memory_order_acquire)) return 0.0f;
  Page& cur = pages_[rt_page_];
  if (!cur.ready.load(std::memory_order_acquire)) {
    underruns_.fetch_add(1, std::memory_order_relaxed);
    return 0.0f;
  }
  const uint32_t valid = cur.valid_frames.load(std::memory_order_acquire);
  if (rt_cursor_ >= valid) {
    cur.ready.store(false, std::memory_order_release);
    rt_page_ ^= 1;
    rt_cursor_ = 0;
    Page& next = pages_[rt_page_];
    if (!next.ready.load(std::memory_order_acquire) ||
        next.valid_frames.load(std::memory_order_acquire) == 0) {
      underruns_.fetch_add(1, std::memory_order_relaxed);
      return 0.0f;
    }
    return next.samples[rt_cursor_++];
  }
  return cur.samples[rt_cursor_++];
}

}  // namespace iae::streaming
