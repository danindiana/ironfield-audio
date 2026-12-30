#include "spatial/virtualizer.hpp"

#include <algorithm>
#include <cmath>

namespace iae::spatial {

SourceVirtualizer::SourceVirtualizer(size_t max_logical_sources) {
  sources_.reserve(max_logical_sources);
  scratch_candidates_.reserve(max_logical_sources);
  promoted_indices_.reserve(128);
  hash_table_.assign(kHashCap, HashSlot{});
  free_list_.reserve(max_logical_sources);
}

void SourceVirtualizer::clear() noexcept {
  sources_.clear();
  scratch_candidates_.clear();
  promoted_indices_.clear();
  free_list_.clear();
  for (auto& h : hash_table_) h = HashSlot{};
  tombstone_count_ = 0;
  for (auto& c : clusters_) c = DistantClusterSector{};
  stats_ = VirtualizerStats{};
}

int32_t SourceVirtualizer::hash_find(uint64_t key) const noexcept {
  size_t pos = static_cast<size_t>(hash_key(key)) & kHashMask;
  for (size_t step = 0; step < kHashCap; ++step) {
    const auto& s = hash_table_[pos];
    if (s.index == -1) return -1;
    if (s.index >= 0 && s.key == key) return s.index;
    pos = (pos + 1) & kHashMask;
  }
  return -1;
}

void SourceVirtualizer::hash_insert(uint64_t key, int32_t slot_index) noexcept {
  size_t pos = static_cast<size_t>(hash_key(key)) & kHashMask;
  int64_t first_tomb = -1;
  for (size_t step = 0; step < kHashCap; ++step) {
    auto& s = hash_table_[pos];
    if (s.index == -1) {
      if (first_tomb >= 0) {
        auto& dst = hash_table_[static_cast<size_t>(first_tomb)];
        dst.key = key;
        dst.index = slot_index;
        if (tombstone_count_ > 0) --tombstone_count_;
      } else {
        s.key = key;
        s.index = slot_index;
      }
      return;
    }
    if (s.index == -2 && first_tomb < 0) {
      first_tomb = static_cast<int64_t>(pos);
    } else if (s.index >= 0 && s.key == key) {
      s.index = slot_index;
      return;
    }
    pos = (pos + 1) & kHashMask;
  }
}

void SourceVirtualizer::hash_erase(uint64_t key) noexcept {
  size_t pos = static_cast<size_t>(hash_key(key)) & kHashMask;
  for (size_t step = 0; step < kHashCap; ++step) {
    auto& s = hash_table_[pos];
    if (s.index == -1) return;
    if (s.index >= 0 && s.key == key) {
      s.index = -2;  // Tombstone
      ++tombstone_count_;
      return;
    }
    pos = (pos + 1) & kHashMask;
  }
}

void SourceVirtualizer::compact_hash_table_inplace() noexcept {
  for (auto& h : hash_table_) h = HashSlot{};
  tombstone_count_ = 0;
  for (size_t i = 0; i < sources_.size(); ++i) {
    if (sources_[i].active) {
      hash_insert(make_key(sources_[i].entity_id, sources_[i].category), static_cast<int32_t>(i));
    }
  }
}

int32_t SourceVirtualizer::upsert_source(const VirtualSourceState& src) noexcept {
  const uint64_t key = make_key(src.entity_id, src.category);
  const int32_t existing = hash_find(key);
  if (existing >= 0 && static_cast<size_t>(existing) < sources_.size() &&
      sources_[static_cast<size_t>(existing)].active) {
    auto& dst = sources_[static_cast<size_t>(existing)];
    const auto prev_tier = dst.tier;
    const float prev_fade = dst.fade_gain_01;
    const float prev_dwell = dst.tier_dwell_sec;
    const int16_t prev_slot = dst.assigned_voice_slot;
    char prev_prof[48]{};
    std::memcpy(prev_prof, dst.profile_id, sizeof(prev_prof));
    dst = src;
    if (!dst.profile_id[0] && prev_prof[0]) {
      std::memcpy(dst.profile_id, prev_prof, sizeof(prev_prof));
    }
    dst.active = true;
    dst.tier = prev_tier;
    dst.fade_gain_01 = prev_fade;
    dst.tier_dwell_sec = prev_dwell;
    dst.assigned_voice_slot = prev_slot;
    return existing;
  }

  int32_t idx = -1;
  if (!free_list_.empty()) {
    idx = static_cast<int32_t>(free_list_.back());
    free_list_.pop_back();
    sources_[static_cast<size_t>(idx)] = src;
  } else {
    if (sources_.size() >= sources_.capacity()) return -1;
    idx = static_cast<int32_t>(sources_.size());
    sources_.push_back(src);
  }
  auto& dst = sources_[static_cast<size_t>(idx)];
  dst.active = true;
  dst.tier = VirtualizationTier::InactiveVirtual;
  dst.fade_gain_01 = 0.0f;
  dst.tier_dwell_sec = 0.0f;
  dst.assigned_voice_slot = -1;
  hash_insert(key, idx);
  return idx;
}

void SourceVirtualizer::remove_source(uint32_t entity_id, SourceCategory category) noexcept {
  const uint64_t key = make_key(entity_id, category);
  const int32_t idx = hash_find(key);
  if (idx < 0 || static_cast<size_t>(idx) >= sources_.size()) return;
  auto& s = sources_[static_cast<size_t>(idx)];
  if (s.active) {
    s.active = false;
    s.tier = VirtualizationTier::InactiveVirtual;
    s.fade_gain_01 = 0.0f;
    s.assigned_voice_slot = -1;
    hash_erase(key);
    if (free_list_.size() < free_list_.capacity()) {
      free_list_.push_back(static_cast<uint32_t>(idx));
    }
    if (tombstone_count_ > kHashCap / 4) {
      compact_hash_table_inplace();
    }
  }
}

void SourceVirtualizer::remove_source(uint32_t entity_id) noexcept {
  for (uint8_t c = 0; c < static_cast<uint8_t>(SourceCategory::Count); ++c) {
    remove_source(entity_id, static_cast<SourceCategory>(c));
  }
}

VirtualSourceState* SourceVirtualizer::find_source(uint32_t entity_id,
                                                   SourceCategory category) noexcept {
  const int32_t idx = hash_find(make_key(entity_id, category));
  if (idx >= 0 && static_cast<size_t>(idx) < sources_.size() &&
      sources_[static_cast<size_t>(idx)].active) {
    return &sources_[static_cast<size_t>(idx)];
  }
  return nullptr;
}

void SourceVirtualizer::update(const ListenerState& listener, float dt_sec) noexcept {
  const float dt = clampf(dt_sec, 0.0f, 0.25f);
  scratch_candidates_.clear();
  promoted_indices_.clear();

  for (size_t s = 0; s < kClusterSectors; ++s) {
    clusters_[s] = DistantClusterSector{};
    clusters_[s].azimuth_rad = -kPi + (static_cast<float>(s) + 0.5f) * (kTwoPi / kClusterSectors);
  }

  const Vec3 fwd = normalize_safe(listener.forward, {1.0f, 0.0f, 0.0f});
  const Vec3 up = normalize_safe(listener.up, {0.0f, 1.0f, 0.0f});
  const Vec3 right = normalize_safe(cross(fwd, up), {0.0f, 0.0f, 1.0f});

  uint32_t total_logical = 0;
  for (uint32_t i = 0; i < static_cast<uint32_t>(sources_.size()); ++i) {
    auto& src = sources_[i];
    if (!src.active) continue;
    ++total_logical;
    src.tier_dwell_sec += dt;

    const Vec3 delta = src.position - listener.position;
    const float dist = length(delta);
    src.distance_m = dist;

    // Priority score with hysteresis bonus for currently-active audible voices
    const float inv_dist = 1.0f / (1.0f + dist * 0.025f);
    float score = src.base_priority * (0.25f + 0.75f * clampf(src.activity_energy, 0.0f, 2.0f)) *
                  inv_dist;
    if (src.is_focused_entity || src.entity_id == listener.focused_entity_id) {
      score += 5.0f;
    }
    if (src.tier == VirtualizationTier::FullFidelity ||
        src.tier == VirtualizationTier::Intermediate) {
      score *= (1.0f + budgets_.hysteresis_bonus);
      if (src.tier_dwell_sec < budgets_.min_dwell_sec) {
        score *= 1.15f;
      }
    }
    src.computed_score = score;

    if (dist <= std::max(src.max_audible_dist_m, budgets_.cluster_dist_m)) {
      scratch_candidates_.push_back({i, score});
    } else {
      if (src.tier != VirtualizationTier::InactiveVirtual) {
        ++stats_.tier_transitions;
        src.tier = VirtualizationTier::InactiveVirtual;
        src.tier_dwell_sec = 0.0f;
      }
      src.assigned_voice_slot = -1;
      src.fade_gain_01 = std::max(0.0f, src.fade_gain_01 - dt * 5.0f);
    }
  }

  // Partial sort only the top active voice slots (O(N) + O(K log K), super fast even at 10,000!)
  const size_t total_physical_budget =
      static_cast<size_t>(budgets_.max_full_fidelity + budgets_.max_intermediate);
  const size_t k_select = std::min(scratch_candidates_.size(), total_physical_budget * 2);
  if (k_select > 0 && k_select < scratch_candidates_.size()) {
    std::nth_element(scratch_candidates_.begin(), scratch_candidates_.begin() + k_select,
                     scratch_candidates_.end(),
                     [](const CandidateRef& a, const CandidateRef& b) { return a.score > b.score; });
    std::sort(scratch_candidates_.begin(), scratch_candidates_.begin() + k_select,
              [](const CandidateRef& a, const CandidateRef& b) { return a.score > b.score; });
  } else {
    std::sort(scratch_candidates_.begin(), scratch_candidates_.end(),
              [](const CandidateRef& a, const CandidateRef& b) { return a.score > b.score; });
  }

  uint32_t full_used = 0;
  uint32_t inter_used = 0;
  uint32_t clustered_count = 0;
  std::array<uint32_t, static_cast<size_t>(SourceCategory::Count)> cat_used{};
  const std::array<uint32_t, static_cast<size_t>(SourceCategory::Count)> cat_limits = {
      budgets_.max_category_vehicle,
      budgets_.max_category_fire,
      budgets_.max_category_environment,
      16u,
      8u};

  for (size_t rank = 0; rank < scratch_candidates_.size(); ++rank) {
    auto& src = sources_[scratch_candidates_[rank].idx];
    const size_t cat_idx = static_cast<size_t>(src.category);
    VirtualizationTier desired = VirtualizationTier::InactiveVirtual;

    const bool within_cat_budget = cat_used[cat_idx] < cat_limits[cat_idx];
    if (rank < k_select && within_cat_budget) {
      if (src.category == SourceCategory::Transient) {
        desired = VirtualizationTier::HighPriorityTransient;
      } else if (full_used < budgets_.max_full_fidelity &&
                 (src.distance_m <= budgets_.full_fidelity_dist_m || src.is_focused_entity ||
                  src.entity_id == listener.focused_entity_id)) {
        desired = VirtualizationTier::FullFidelity;
        ++full_used;
        ++cat_used[cat_idx];
      } else if (inter_used < budgets_.max_intermediate &&
                 src.distance_m <= budgets_.intermediate_dist_m) {
        desired = VirtualizationTier::Intermediate;
        ++inter_used;
        ++cat_used[cat_idx];
      }
    }

    if (desired == VirtualizationTier::InactiveVirtual && src.distance_m <= budgets_.cluster_dist_m) {
      desired = VirtualizationTier::DistantClustered;
      ++clustered_count;
      // Aggregate into 8 directional azimuth sectors around listener
      const Vec3 d = src.position - listener.position;
      const float az = std::atan2(dot(d, right), dot(d, fwd));  // [-pi, pi]
      const float norm = (az + kPi) / kTwoPi;
      const size_t sector = std::min(kClusterSectors - 1,
                                     static_cast<size_t>(clampf(norm, 0.0f, 0.9999f) * kClusterSectors));
      const float att = 1.0f / (1.0f + src.distance_m * 0.015f);
      clusters_[sector].total_energy += clampf(src.activity_energy, 0.1f, 2.0f) * att;
      clusters_[sector].centroid += src.position;
      ++clusters_[sector].source_count;
    }

    if (desired != src.tier) {
      // Hysteresis: prevent rapid oscillation between Full/Inter unless dwell elapsed
      const bool rapid_demote =
          (src.tier == VirtualizationTier::FullFidelity &&
           desired == VirtualizationTier::Intermediate && src.tier_dwell_sec < budgets_.min_dwell_sec);
      if (!rapid_demote) {
        src.tier = desired;
        src.tier_dwell_sec = 0.0f;
        ++stats_.tier_transitions;
      }
    }

    if (src.tier == VirtualizationTier::FullFidelity ||
        src.tier == VirtualizationTier::Intermediate) {
      if (promoted_indices_.size() < promoted_indices_.capacity()) {
        promoted_indices_.push_back(scratch_candidates_[rank].idx);
      }
    }

    // Smooth gain ramp for click-free voice promotion/demotion
    const float target_fade = (src.tier == VirtualizationTier::FullFidelity ||
                               src.tier == VirtualizationTier::Intermediate ||
                               src.tier == VirtualizationTier::HighPriorityTransient)
                                  ? 1.0f
                                  : 0.0f;
    const float fade_rate = dt * 6.0f;
    if (src.fade_gain_01 < target_fade) {
      src.fade_gain_01 = std::min(target_fade, src.fade_gain_01 + fade_rate);
    } else {
      src.fade_gain_01 = std::max(target_fade, src.fade_gain_01 - fade_rate);
    }
  }

  uint32_t active_clusters = 0;
  for (auto& c : clusters_) {
    if (c.source_count > 0) {
      c.centroid = c.centroid / static_cast<float>(c.source_count);
      ++active_clusters;
    }
  }

  stats_.total_logical = total_logical;
  stats_.full_fidelity = full_used;
  stats_.intermediate = inter_used;
  stats_.distant_clustered = clustered_count;
  stats_.inactive_virtual =
      (total_logical >= (full_used + inter_used + clustered_count))
          ? (total_logical - full_used - inter_used - clustered_count)
          : 0;
  stats_.active_clusters = active_clusters;
}

uint64_t SourceVirtualizer::estimated_memory_bytes() const noexcept {
  return static_cast<uint64_t>(sources_.capacity() * sizeof(VirtualSourceState) +
                               scratch_candidates_.capacity() * sizeof(CandidateRef) +
                               hash_table_.capacity() * sizeof(HashSlot) +
                               free_list_.capacity() * sizeof(uint32_t) + sizeof(*this));
}

}  // namespace iae::spatial
