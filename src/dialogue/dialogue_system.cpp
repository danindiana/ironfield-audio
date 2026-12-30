#include "dialogue/dialogue_system.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace iae::dialogue {

void DialogueSystem::init(float sample_rate) noexcept {
  sample_rate_ = std::max(8000.0f, sample_rate);
  inv_sr_ = 1.0f / sample_rate_;
  radio_chain_.init(sample_rate_);
  reset();
}

void DialogueSystem::reset() noexcept {
  speaking_ = false;
  active_priority_ = -1;
  has_queued_ = false;
  age_sec_ = 0.0f;
  active_sub_ = SubtitleRecord{};
  formant1_.reset();
  formant2_.reset();
  radio_chain_.reset();
}

void DialogueSystem::populate_fictional_subtitle(const DialogueRequest& req,
                                                 SubtitleRecord& out) noexcept {
  out = SubtitleRecord{};
  out.active = true;
  out.sequence_id = req.sequence_id;
  out.entity_id = req.entity_id;
  out.priority = req.priority;
  out.radio_filtered = req.radio_filtered;
  out.start_sim_time = req.sim_time_sec;
  out.duration_sec = 1.65f;
  char safe_speaker[sizeof(req.speaker_id)]{};
  char safe_cue[sizeof(req.cue_id)]{};
  std::memcpy(safe_speaker, req.speaker_id, sizeof(safe_speaker) - 1);
  std::memcpy(safe_cue, req.cue_id, sizeof(safe_cue) - 1);
  copy_fixed_str(out.speaker_id, sizeof(out.speaker_id),
                 safe_speaker[0] ? safe_speaker : "Crew-1");
  copy_fixed_str(out.cue_id, sizeof(out.cue_id), safe_cue[0] ? safe_cue : "ack_move");

  const char* lang = "en-vanguard";
  if (req.language == FactionLanguage::IronblocFictional) lang = "ib-fictional";
  else if (req.language == FactionLanguage::SteppeFictional) lang = "st-fictional";
  else if (req.language == FactionLanguage::NeutralTactical) lang = "en-tactical";
  copy_fixed_str(out.language, sizeof(out.language), lang);

  // Original fictional crew callouts & translations
  if (std::strstr(safe_cue, "engine_warn") || std::strstr(safe_cue, "mech_warn")) {
    copy_fixed_str(out.translation_en, sizeof(out.translation_en),
                   "Warning: drivetrain pressure dropping, check powerplant.");
    if (req.language == FactionLanguage::IronblocFictional) {
      copy_fixed_str(out.text, sizeof(out.text), "Achtung: Antriebsdruck faellt, Motor pruefen.");
    } else if (req.language == FactionLanguage::SteppeFictional) {
      copy_fixed_str(out.text, sizeof(out.text), "Vnimanie: davlenie privoda padaet.");
    } else {
      copy_fixed_str(out.text, sizeof(out.text), out.translation_en);
    }
  } else if (std::strstr(safe_cue, "fire") || std::strstr(safe_cue, "damage")) {
    copy_fixed_str(out.translation_en, sizeof(out.translation_en),
                   "Hull compartment heat alert! Engaging suppression.");
    copy_fixed_str(out.text, sizeof(out.text), out.translation_en);
  } else if (std::strstr(safe_cue, "turret") || std::strstr(safe_cue, "track")) {
    copy_fixed_str(out.translation_en, sizeof(out.translation_en),
                   "Turret traverse locked onto sector bearing.");
    copy_fixed_str(out.text, sizeof(out.text), out.translation_en);
  } else {
    copy_fixed_str(out.translation_en, sizeof(out.translation_en),
                   "Acknowledged. Advancing to assigned waypoint.");
    if (req.language == FactionLanguage::IronblocFictional) {
      copy_fixed_str(out.text, sizeof(out.text), "Verstanden. Vorruecken zum Wegpunkt.");
    } else if (req.language == FactionLanguage::SteppeFictional) {
      copy_fixed_str(out.text, sizeof(out.text), "Prinyato. Dvizhenie k tochke.");
    } else {
      copy_fixed_str(out.text, sizeof(out.text), out.translation_en);
    }
  }
}

void DialogueSystem::begin_line(const DialogueRequest& req) noexcept {
  speaking_ = true;
  radio_filtered_ = req.radio_filtered;
  active_priority_ = req.priority;
  age_sec_ = 0.0f;
  duration_sec_ = 1.65f;
  // Distinct speaker fundamental pitch derived deterministically from speaker_id hash
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < sizeof(req.speaker_id) && req.speaker_id[i]; ++i) {
    h = (h ^ static_cast<uint8_t>(req.speaker_id[i])) * 16777619u;
  }
  base_pitch_hz_ = 105.0f + static_cast<float>(h % 75u);
  glottal_phase_ = 0.0f;
  syllable_phase_ = 0.0f;
  rng_.seed(h ^ static_cast<uint32_t>(req.sequence_id + 17));
  formant1_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 540.0f, 3.2f);
  formant2_.configure(dsp::BiquadFilter::Type::BandPass, sample_rate_, 1650.0f, 4.0f);
  radio_chain_.reset();
  populate_fictional_subtitle(req, active_sub_);
}

bool DialogueSystem::request_line(const DialogueRequest& req) noexcept {
  if (!speaking_) {
    begin_line(req);
    return true;
  }
  if (req.priority > active_priority_ && req.interrupt_lower) {
    begin_line(req);
    return true;
  }
  if (!has_queued_ || req.priority > queued_.priority) {
    queued_ = req;
    has_queued_ = true;
    return true;
  }
  return false;
}

void DialogueSystem::render_sample(float& voice_l, float& voice_r,
                                   float& radio_l, float& radio_r) noexcept {
  voice_l = voice_r = radio_l = radio_r = 0.0f;
  if (!speaking_) return;

  age_sec_ += inv_sr_;
  if (age_sec_ >= duration_sec_) {
    speaking_ = false;
    active_priority_ = -1;
    active_sub_.active = false;
    if (has_queued_) {
      const DialogueRequest next = queued_;
      has_queued_ = false;
      begin_line(next);
    } else {
      return;
    }
  }

  // Radio PTT squelch burst at start (first 45 ms) and end (last 55 ms)
  float squelch = 0.0f;
  if (radio_filtered_ && (age_sec_ < 0.045f || age_sec_ > duration_sec_ - 0.055f)) {
    squelch = rng_.next_bipolar() * 0.16f + std::sin(age_sec_ * kTwoPi * 1120.0f) * 0.08f;
  }

  // Procedural formant-synthesized speech cadence (original fictional voice envelope)
  const float syl_rate = 4.6f;
  syllable_phase_ += syl_rate * inv_sr_;
  const float syl_env = std::pow(std::max(0.0f, std::sin(syllable_phase_ * kPi)), 1.6f);
  const float word_gate =
      (age_sec_ > 0.06f && age_sec_ < duration_sec_ - 0.08f) ? syl_env : 0.0f;

  // Natural prosodic pitch inflection
  const float pitch = base_pitch_hz_ * (1.0f + 0.09f * std::sin(age_sec_ * 5.2f) - 0.06f * (age_sec_ / duration_sec_));
  glottal_phase_ += pitch * inv_sr_;
  if (glottal_phase_ >= 1.0f) glottal_phase_ -= 1.0f;

  // Sawtooth-like glottal pulse + subtle consonant aspiration
  const float glottal = (2.0f * glottal_phase_ - 1.0f) * 0.65f + rng_.next_bipolar() * 0.18f;
  const float vox = (formant1_.process(glottal) * 0.72f + formant2_.process(glottal) * 0.45f) *
                    word_gate * 0.48f;

  if (radio_filtered_) {
    const float rad = radio_chain_.process(vox + squelch, 0.012f);
    radio_l = rad;
    radio_r = rad;
  } else {
    voice_l = vox;
    voice_r = vox;
  }
}

}  // namespace iae::dialogue
