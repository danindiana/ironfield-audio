#!/usr/bin/env python3
"""
Ironfield Asset Factory & Engine Vehicle Audio Interoperability Scanner (Directive Sec. 23).
Reads ../ironfield/assets/vehicles/*.json and ../ironfield-asset-factory/artifacts/packages/
strictly READ-ONLY, resolves compatible IAE audio profiles, detects missing sound definitions,
and generates sound-production task manifests.
"""

import argparse
import json
import pathlib
import sys


def load_iae_profiles(profiles_dir: pathlib.Path, assets_dir: pathlib.Path) -> tuple[dict, set]:
    alias_map = {}
    profiles = {}
    for pfile in sorted(profiles_dir.glob("*.json")):
        data = json.loads(pfile.read_text(encoding="utf-8"))
        pid = data["profile_id"]
        profiles[pid] = data
        alias_map[pid] = pid
        for cid in data.get("compatible_engine_ids", []):
            alias_map[cid] = pid

    generated_packages = set()
    for mfile in assets_dir.rglob("manifest.json"):
        try:
            m = json.loads(mfile.read_text(encoding="utf-8"))
            generated_packages.add(m.get("package_id", ""))
        except Exception:
            pass
    return alias_map, generated_packages


def infer_recommended_family(vehicle_id: str, archetype: str) -> str:
    vid = vehicle_id.lower()
    if any(k in vid for k in ("tiger", "is2", "churchill", "behemoth", "bastion", "panther")):
        return "heavy_tracked_v12"
    if any(k in vid for k in ("sdkfz", "halftrack", "m3_halftrack", "mule")):
        return "halftrack_6cyl"
    if any(k in vid for k in ("greyhound", "jackal", "m8_")):
        return "wheeled_recon_6cyl"
    if any(k in vid for k in ("bedford", "cckw", "atlas", "steppe", "pioneer")):
        return "heavy_diesel_transport"
    if any(k in vid for k in ("courier", "utility")):
        return "light_utility_4cyl"
    if archetype == "wheeled":
        return "wheeled_recon_6cyl"
    if archetype == "halftrack":
        return "halftrack_6cyl"
    return "medium_tracked_v8"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ironfield-vehicles", default="../ironfield/assets/vehicles")
    ap.add_argument("--iaf-packages", default="../ironfield-asset-factory/artifacts/packages")
    ap.add_argument("--audio-profiles", default="profiles")
    ap.add_argument("--assets-dir", default="assets")
    ap.add_argument("--report", default="reports/interop_audio_gaps.json")
    args = ap.parse_args()

    alias_map, gen_pkgs = load_iae_profiles(pathlib.Path(args.audio_profiles), pathlib.Path(args.assets_dir))

    ironfield_vehicles = []
    missing_tasks = []
    veh_dir = pathlib.Path(args.ironfield_vehicles)
    if veh_dir.is_dir():
        for vf in sorted(veh_dir.glob("*.json")):
            v = json.loads(vf.read_text(encoding="utf-8"))
            audio = v.get("audio", {})
            eng_id = audio.get("engine_loop_id", "")
            weap_id = audio.get("weapon_fire_id", "none")
            loco = v.get("locomotion", {}).get("archetype", "tracked")
            resolved = alias_map.get(eng_id)
            has_engine_pkg = eng_id in gen_pkgs
            entry = {
                "source": "ironfield_engine",
                "vehicle_id": v.get("id", vf.stem),
                "display_name": v.get("display_name", vf.stem),
                "locomotion_archetype": loco,
                "declared_engine_loop_id": eng_id,
                "declared_weapon_fire_id": weap_id,
                "resolved_iae_profile": resolved,
                "engine_package_present": has_engine_pkg,
                "status": "mapped" if (resolved and has_engine_pkg) else "needs_production",
            }
            ironfield_vehicles.append(entry)
            if not resolved or not has_engine_pkg:
                missing_tasks.append({
                    "task_type": "produce_vehicle_audio_profile",
                    "source": "ironfield_engine",
                    "asset_id": entry["vehicle_id"],
                    "missing_engine_id": eng_id,
                    "recommended_family": infer_recommended_family(entry["vehicle_id"], loco),
                })

    iaf_vehicles = []
    iaf_dir = pathlib.Path(args.iaf_packages)
    if iaf_dir.is_dir():
        for pkg_dir in sorted(iaf_dir.iterdir()):
            if not pkg_dir.is_dir() or pkg_dir.name.startswith("env_") or pkg_dir.name.startswith("img2glb_"):
                continue
            man_files = sorted(pkg_dir.rglob("manifest.json"))
            has_declared_audio = False
            if man_files:
                try:
                    m = json.loads(man_files[0].read_text(encoding="utf-8"))
                    has_declared_audio = "audio_profile" in m or "required_audio_profiles" in m
                except Exception:
                    pass
            rec_family = infer_recommended_family(pkg_dir.name, "tracked")
            iaf_vehicles.append({
                "source": "ironfield_asset_factory",
                "asset_id": pkg_dir.name,
                "declares_audio_profile_in_manifest": has_declared_audio,
                "recommended_iae_family": rec_family,
                "status": "mapped" if has_declared_audio else "missing_audio_declaration",
            })
            if not has_declared_audio:
                missing_tasks.append({
                    "task_type": "attach_audio_profile_declaration",
                    "source": "ironfield_asset_factory",
                    "asset_id": pkg_dir.name,
                    "recommended_iae_family": rec_family,
                    "required_emitters": ["engine", "exhaust", "locomotion", "turret", "damage_fire"],
                })

    report = {
        "schema_version": 1,
        "ironfield_vehicles_scanned": len(ironfield_vehicles),
        "ironfield_vehicles_mapped": sum(1 for x in ironfield_vehicles if x["status"] == "mapped"),
        "iaf_vehicle_packages_scanned": len(iaf_vehicles),
        "production_tasks_generated": len(missing_tasks),
        "ironfield_vehicles": ironfield_vehicles,
        "iaf_vehicles": iaf_vehicles,
        "sound_production_tasks": missing_tasks,
    }
    report_path = pathlib.Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(
        f"Interop scan complete: {report['ironfield_vehicles_mapped']}/{report['ironfield_vehicles_scanned']} "
        f"Ironfield vehicles mapped; {report['iaf_vehicle_packages_scanned']} IAF vehicle packages scanned; "
        f"{report['production_tasks_generated']} production tasks generated -> {report_path}"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
