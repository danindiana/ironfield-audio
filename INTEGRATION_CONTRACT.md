# Ironfield Audio Engine ↔ Ironfield Simulation Integration Contract

**Contract Version:** `1.0.0` (`kAudioContractVersion = 1`)  
**Aligned With:** `../ironfield` (`schema_version = 2`, Directives 001–005) and `../ironfield-asset-factory` (`Contract Version 1.0.0`). Both external repositories were inspected read-only and remain unmodified.

---

## 1. Strict Decoupling & Read-Only Simulation Guarantee

1. The Ironfield simulation engine pushes timestamped **events** and immutable **snapshots** into `iae::AudioEngine` via lock-free bounded queues.
2. `iae::AudioEngine` **never** reads mutable simulation pointers on the audio thread and **never** mutates authoritative simulation state, entity transforms, vehicle mechanics, or deterministic RNG streams.
3. Audio stalls or device failures (`AudioDeviceMode::Null` fallback) **never** block or alter authoritative simulation ticks.

---

## 2. Coordinate System & Units

Exact match with Project Ironfield (`VEHICLE_SCHEMA.md` & `ironfield-asset-factory/INTEGRATION_CONTRACT.md`):

| Quantity | Standard |
|---|---|
| Coordinate Frame | Right-handed: **+Y Up**, **+X Forward**, **+Z Right** |
| Distance / Velocity | Meters (`m`), meters/second (`m/s`) |
| Orientation | Unit quaternions (`w, x, y, z`) or forward/up orthonormal vectors |
| Simulation Time | Seconds (`double sim_time_sec`) + `time_scale` (`1.0` real-time, `< 1.0` slow-mo, `> 1.0` fast-forward) |
| Sound Speed | Configurable, default `343.0 m/s` (adjusted mildly by temperature if desired) |

---

## 3. Canonical Enum Parity with Project Ironfield

### 3.1 Camera Perspectives (`iae::CameraPerspective` ↔ `ironfield::input::CameraMode`)

| `ironfield::input::CameraMode` | `iae::CameraPerspective` | Acoustic Behavior |
|---|---|---|
| `Driver` (0) | `FirstPersonDriver` (0) | Interior hull resonance, exterior LPF (~1.4 kHz), loud local engine/transmission/chassis rattles |
| `Commander` (1) | `Commander` (1) | Hatch-dependent exposure blend (`hatch_open` 0..1), local cupola motor, wind & medium exterior detail |
| `EquipmentOperator` (2) | `EquipmentOperator` (2) | Interior/semi-enclosed mount resonance, loud turret/elevation drive & breech/recoil transients |
| `FirstPersonObservation` (3) | `FirstPersonObservation` (3) | Periscope/viewport interior dampening with directional forward awareness |
| `ThirdPersonChase` (4) | `ThirdPersonChase` (4) | Distance-dependent exterior mix, balanced exhaust/locomotion + nearby battlefield ambience |
| `ThirdPersonOrbit` (5) | `ExternalOrbit` (5) | Independent listener azimuth/elevation orbiting vehicle directional emitters (exhaust rear, intake front) |
| `ElevatedFollow` (6) | `ElevatedFollow` (6) | Moderately elevated exterior perspective with wider environmental blend |
| `FreeObserver` (7) | `FreeObserver` (7) | Neutral exterior world-space acoustic observer |
| `TacticalOverhead` (8) | `TacticalOverhead` (8) | Broad environmental soundscape, prioritized major events (explosions/discharges), attenuated near-field detail |

Camera perspective transitions always crossfade smoothly (default `120 ms` exponential smoothing) and **never** restart active looping voices.

### 3.2 Terrain Surface Materials (`iae::TerrainSurface` ↔ `ironfield::environment::TerrainMaterialId`)

| IAE ID | Name | Maps from `ironfield::environment::TerrainMaterialId` |
|---|---|---|
| 0 | `Grass` | `Grass` (0) |
| 1 | `DryDirt` | `Dirt` (1) |
| 2 | `Mud` | `Mud` (2) |
| 3 | `Gravel` | `Gravel` (4) |
| 4 | `Asphalt` | `Asphalt` (6) |
| 5 | `Cobblestone` | `Cobblestone` (7) |
| 6 | `Sand` | `Sand` (3) |
| 7 | `Snow` | `Snow` (8) |
| 8 | `ShallowWater` | `WaterQueryResult::in_water` (`depth_m > 0`) |
| 9 | `Rubble` | `Rock` (5) / destructible building rubble zones |

### 3.3 Vehicle Locomotion Archetypes

Matches `ironfield::vehicles::LocomotionArchetype`: `Tracked`, `Wheeled`, `HalfTrack`, `Towed`, `Static`, `Transport`, `Engineering`.

---

## 4. Versioned Audio Event Contract (`schema_version = 1`)

All 20 canonical events (defined in `src/events/audio_events.hpp` and `schemas/audio_event_v1.schema.json`):

| Event Type | Key Payload Fields |
|---|---|
| `EntitySpawned` | `entity_id`, `profile_id`, `archetype`, `pos`, `forward`, `vel`, `engine_running` |
| `EntityRemoved` | `entity_id` (cleanly fades out & releases all attached continuous emitters/fires) |
| `EngineStarted` | `entity_id`, `profile_id`, `pos` |
| `EngineStopped` | `entity_id`, `pos` |
| `EngineStateUpdated` | `entity_id`, `rpm`, `idle_rpm`, `max_rpm`, `load_01`, `throttle_01`, `engine_damage_01`, `cooling_fan_01` |
| `VehicleMotionUpdated` | `entity_id`, `pos`, `vel`, `forward`, `speed_mps`, `left_track_mps`, `right_track_mps`, `brake_01`, `suspension_vel`, `chassis_damage_01`, `wetness_01` |
| `TerrainMaterialChanged` | `entity_id`, `terrain_surface`, `wetness_01` |
| `GearChanged` | `entity_id`, `prev_gear`, `new_gear`, `rpm` |
| `ArticulationStarted` | `entity_id`, `component_id`, `articulation_kind` (Turret/Elevation/Hatch/Door/Crane), `angular_speed_rad_s`, `damage_01`, `world_pos` |
| `ArticulationStopped` | `entity_id`, `component_id`, `hit_mechanical_stop` (bool), `world_pos` |
| `GameplayDischarge` | `entity_id`, `component_id`, `effect_profile_id`, `pos`, `forward`, `intensity_01`, `caliber_class` |
| `GameplayImpact` | `entity_id`, `effect_profile_id`, `pos`, `surface_kind` (Metal/Ground/Glass/Wood/Debris/Water), `intensity_01` |
| `ExplosionVisualCreated` | `entity_id`, `effect_profile_id`, `pos`, `yield_class` (Small/Medium/Large/Ammo), `intensity_01` |
| `BuildingStateChanged` | `entity_id`, `pos`, `half_extents`, `intact_ratio_01`, `collapsed` (updates acoustic occlusion proxies!) |
| `VehicleComponentDamaged` | `entity_id`, `component_id`, `damage_ratio_01`, `pos` |
| `VehicleIgnited` | `entity_id`, `fire_intensity_01`, `fire_kind` (Small/Large/Vehicle/Structure), `pos` |
| `VehicleFireExtinguished` | `entity_id`, `pos` (terminates continuous fire emitter cleanly) |
| `WeatherStateChanged` | `wind_speed_mps`, `wind_dir_rad`, `rain_intensity_01`, `thunder_activity_01`, `wetness_01`, `time_of_day_hours`, `temperature_c`, `snow_01`, `sheltered_01`, `rain_surface` |
| `ListenerChanged` | `pos`, `forward`, `up`, `vel`, `perspective`, `focused_entity_id`, `hatch_open_01`, `acoustic_zone_id`, `sheltered_01` |
| `DialogueRequested` | `entity_id`, `cue_id`, `faction_lang`, `speaker_id`, `priority`, `radio_filtered`, `interrupt_lower`, `pos` |

Every event carries `uint32_t contract_version`, `uint64_t sequence_id`, `double sim_time_sec`, and `uint32_t entity_id`.

---

## 5. Sound Package Format (`v1`)

Self-contained directory layout matching Directive Section 25 and validated by `schemas/sound_package_manifest.schema.json`:

```text
assets/<category>/<asset_id>/v1/
  manifest.json         # Package version, files, content hashes, sample rate, channels, duration, loudness, loop regions
  provenance.json       # Origin ("original_procedural_iae"), generator version, deterministic seed, synthesis params
  profile.json          # Runtime audio behavior parameters
  samples/              # Lossless master WAV assets (48 kHz PCM16 / Float32)
  runtime/              # Runtime assets (compressed OGG/Opus via FFmpeg when available, or validated runtime WAV)
  previews/             # Normalized short preview WAV clip
  quality_report.json   # Peak dBFS, RMS dBFS, integrated LUFS approx, DC offset, spectral centroid, loop-seam dB, pass verdict
  LICENSES/
    LICENSE.txt         # Original Ironfield Audio Engine MIT/CC0 provenance statement
```
