#pragma once

#include "core/audio_types.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace iae::spatial {

// Source virtualization categories (Directive Section 21)
enum class VirtualizationTier : uint8_t {
  InactiveVirtual = 0,
  DistantClustered = 1,
  Intermediate = 2,
  FullFidelity = 3,
  HighPriorityTransient = 4
};

enum class SourceCategory : uint8_t {
  Vehicle = 0,
  FireDamage = 1,
  Environment = 2,
  Transient = 3,
  Dialogue = 4,
  Count = 5
};

struct VirtualSourceState {
  uint32_t entity_id = 0;
  SourceCategory category = SourceCategory::Vehicle;
  Vec3 position{0.0f, 0.0f, 0.0f};
  Vec3 velocity{0.0f, 0.0f, 0.0f};
  Vec3 forward{1.0f, 0.0f, 0.0f};
  float base_priority = 1.0f;
  float max_audible_dist_m = 450.0f;
  float activity_energy = 1.0f;  // e.g. RPM/speed/fire intensity
  bool is_focused_entity = false;
  bool engine_running = true;
  char profile_id[48]{};
  bool active = false;

  // Virtualizer outputs (preserved across tier switches for smooth fade restoration)
  VirtualizationTier tier = VirtualizationTier::InactiveVirtual;
  float computed_score = 0.0f;
  float distance_m = 0.0f;
  float fade_gain_01 = 0.0f;
  float tier_dwell_sec = 0.0f;
  int16_t assigned_voice_slot = -1;
};

struct DistantClusterSector {
  float total_energy = 0.0f;
  uint32_t source_count = 0;
  Vec3 centroid{0.0f, 0.0f, 0.0f};
  float azimuth_rad = 0.0f;
};

struct VirtualizerBudgets {
  uint32_t max_full_fidelity = 24;
  uint32_t max_intermediate = 32;
  uint32_t max_category_vehicle = 28;
  uint32_t max_category_fire = 10;
  uint32_t max_category_environment = 12;
  float full_fidelity_dist_m = 90.0f;
  float intermediate_dist_m = 260.0f;
  float cluster_dist_m = 650.0f;
  float hysteresis_bonus = 0.18f;    // Score bonus for already-promoted sources
  float min_dwell_sec = 0.25f;       // Minimum time before demotion to stop thrashing
};

struct VirtualizerStats {
  uint32_t total_logical = 0;
  uint32_t full_fidelity = 0;
  uint32_t intermediate = 0;
  uint32_t distant_clustered = 0;
  uint32_t inactive_virtual = 0;
  uint32_t active_clusters = 0;
  uint64_t tier_transitions = 0;
};

// Pre-allocated large-scale sound source virtualizer supporting 10,000+ logical sources
// with zero per-frame heap allocation after reserve().
class SourceVirtualizer {
 public:
  static constexpr size_t kClusterSectors = 8;

  explicit SourceVirtualizer(size_t max_logical_sources = 12000);

  void set_budgets(const VirtualizerBudgets& b) noexcept { budgets_ = b; }
  const VirtualizerBudgets& budgets() const noexcept { return budgets_; }

  void clear() noexcept;

  // Register or update logical source (zero heap alloc within reserved capacity)
  int32_t upsert_source(const VirtualSourceState& src) noexcept;
  void remove_source(uint32_t entity_id) noexcept;
  void remove_source(uint32_t entity_id, SourceCategory category) noexcept;
  VirtualSourceState* find_source(uint32_t entity_id,
                                  SourceCategory category = SourceCategory::Vehicle) noexcept;

  // Run one virtualization & spatial clustering update (strictly zero heap allocs!)
  void update(const ListenerState& listener, float dt_sec) noexcept;

  const std::vector<VirtualSourceState>& sources() const noexcept { return sources_; }
  const std::vector<uint32_t>& promoted_indices() const noexcept { return promoted_indices_; }
  const std::array<DistantClusterSector, kClusterSectors>& clusters() const noexcept {
    return clusters_;
  }
  const VirtualizerStats& stats() const noexcept { return stats_; }
  uint64_t estimated_memory_bytes() const noexcept;
  uint32_t tombstone_count() const noexcept { return tombstone_count_; }

 private:
  struct CandidateRef {
    uint32_t idx;
    float score;
  };
  struct HashSlot {
    uint64_t key = 0;    // Composite (entity_id << 8) | category
    int32_t index = -1;  // -1 empty, -2 tombstone
  };
  static constexpr size_t kHashCap = 32768;  // Power of two; zero RT allocs, O(1) lookup!
  static constexpr size_t kHashMask = kHashCap - 1;
  static uint64_t make_key(uint32_t eid, SourceCategory cat) noexcept {
    return (static_cast<uint64_t>(eid) << 8) | static_cast<uint64_t>(cat);
  }
  static uint64_t hash_key(uint64_t k) noexcept {
    k ^= k >> 33;
    k *= 0xff51afd7ed558ccdULL;
    k ^= k >> 33;
    k *= 0xc4ceb9fe1a85ec53ULL;
    k ^= k >> 33;
    return k;
  }
  int32_t hash_find(uint64_t key) const noexcept;
  void hash_insert(uint64_t key, int32_t slot_index) noexcept;
  void hash_erase(uint64_t key) noexcept;
  void compact_hash_table_inplace() noexcept;

  VirtualizerBudgets budgets_{};
  std::vector<VirtualSourceState> sources_;
  std::vector<CandidateRef> scratch_candidates_;  // Pre-allocated! Zero RT allocs!
  std::vector<uint32_t> promoted_indices_;        // Pre-allocated O(1) promoted list!
  std::vector<HashSlot> hash_table_;              // Pre-allocated O(1) index
  std::vector<uint32_t> free_list_;               // Pre-allocated reusable slot stack
  uint32_t tombstone_count_ = 0;
  std::array<DistantClusterSector, kClusterSectors> clusters_{};
  VirtualizerStats stats_{};
};

}  // namespace iae::spatial
