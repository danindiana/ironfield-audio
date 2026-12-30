#pragma once

#include "core/audio_types.hpp"
#include "dsp/dsp_primitives.hpp"

#include <array>
#include <cstdint>
#include <string>

namespace iae::dialogue {

// Fictional language profile identifiers (original game factions, zero actor imitation)
enum class FactionLanguage : uint8_t {
  VanguardEn = 0,
  IronblocFictional = 1,
  SteppeFictional = 2,
  NeutralTactical = 3
};

struct SubtitleRecord {
  uint64_t sequence_id = 0;
  uint32_t entity_id = 0;
  int priority = 0;
  bool radio_filtered = false;
  char speaker_id[32]{};
  char cue_id[48]{};
  char language[24]{};
  char text[128]{};
  char translation_en[128]{};
  double start_sim_time = 0.0;
  float duration_sec = 2.0f;
  bool active = false;
};

struct DialogueRequest {
  uint64_t sequence_id = 0;
  uint32_t entity_id = 0;
  int priority = 1;  // 0=ambient chatter, 1=crew ack, 2=mech warning, 3=critical alert
  bool radio_filtered = true;
  bool interrupt_lower = true;
  FactionLanguage language = FactionLanguage::VanguardEn;
  char speaker_id[32]{};
  char cue_id[48]{};
  double sim_time_sec = 0.0;
};

// RT-safe fictional crew & radio dialogue engine with priority/interruption & subtitles
class DialogueSystem {
 public:
  void init(float sample_rate) noexcept;
  void reset() noexcept;

  // Enqueue or interrupt active line according to priority rules (zero heap alloc)
  bool request_line(const DialogueRequest& req) noexcept;

  // Render stereo output split between direct crew Voices bus and Radio bus
  void render_sample(float& voice_l, float& voice_r, float& radio_l, float& radio_r) noexcept;

  bool is_speaking() const noexcept { return speaking_; }
  int active_priority() const noexcept { return active_priority_; }
  const SubtitleRecord& active_subtitle() const noexcept { return active_sub_; }

 private:
  void begin_line(const DialogueRequest& req) noexcept;
  static void populate_fictional_subtitle(const DialogueRequest& req, SubtitleRecord& out) noexcept;

  float sample_rate_ = 48000.0f;
  float inv_sr_ = 1.0f / 48000.0f;
  bool speaking_ = false;
  bool radio_filtered_ = true;
  int active_priority_ = -1;
  float age_sec_ = 0.0f;
  float duration_sec_ = 1.6f;
  float base_pitch_hz_ = 128.0f;
  float glottal_phase_ = 0.0f;
  float syllable_phase_ = 0.0f;

  // 1-slot pending queue for non-interrupting higher/equal lines
  bool has_queued_ = false;
  DialogueRequest queued_{};
  SubtitleRecord active_sub_{};

  dsp::FastRng rng_{0xC1E0001u};
  dsp::BiquadFilter formant1_;
  dsp::BiquadFilter formant2_;
  dsp::RadioFilterChain radio_chain_;
};

}  // namespace iae::dialogue
