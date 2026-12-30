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
  std::string err;
  if (!load_wav_file(wav_path, backing_file_, &err) || backing_file_.frame_count() == 0) {
    return false;
  }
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
  backing_file_ = WavData{};
}

void DoubleBufferedAudioStream::refill_page(int page_idx) {
  Page& page = pages_[page_idx];
  const uint32_t total = backing_file_.frame_count();
  const uint16_t ch = backing_file_.channels;
  if (total == 0 || ch == 0) {
    page.valid_frames.store(0, std::memory_order_release);
    page.ready.store(false, std::memory_order_release);
    return;
  }

  uint32_t filled = 0;
  const float inv_ch = 1.0f / static_cast<float>(ch);
  while (filled < kPageFrames) {
    if (file_cursor_ >= total) {
      if (loop_) {
        file_cursor_ = 0;
      } else {
        break;
      }
    }
    float sum = 0.0f;
    for (uint16_t c = 0; c < ch; ++c) {
      sum += backing_file_.samples[static_cast<size_t>(file_cursor_) * ch + c];
    }
    page.samples[filled++] = sum * inv_ch;
    ++file_cursor_;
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
  const uint32_t valid = cur.valid_frames.load(std::memory_order_relaxed);
  if (rt_cursor_ >= valid) {
    cur.ready.store(false, std::memory_order_release);
    rt_page_ ^= 1;
    rt_cursor_ = 0;
    Page& next = pages_[rt_page_];
    if (!next.ready.load(std::memory_order_acquire)) {
      underruns_.fetch_add(1, std::memory_order_relaxed);
      return 0.0f;
    }
    return next.samples[rt_cursor_++];
  }
  return cur.samples[rt_cursor_++];
}

}  // namespace iae::streaming
