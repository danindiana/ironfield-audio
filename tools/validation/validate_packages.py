#!/usr/bin/env python3
"""Independent sound package validator for Ironfield Audio Engine (stdlib only)."""

import argparse
import hashlib
import json
import pathlib
import sys
import wave


def sha256_file(path: pathlib.Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while True:
            chunk = f.read(65536)
            if not chunk:
                break
            h.update(chunk)
    return h.hexdigest()


def validate_package(manifest_path: pathlib.Path) -> dict:
    pkg_dir = manifest_path.parent
    errors = []
    try:
        man = json.loads(manifest_path.read_text(encoding="utf-8"))
    except Exception as exc:
        return {"package": str(pkg_dir), "passed": False, "errors": [f"invalid manifest JSON: {exc}"]}

    required_keys = [
        "schema_version", "package_id", "category", "version", "license",
        "sample_rate_hz", "channels", "files", "provenance_path", "quality_report_path"
    ]
    for k in required_keys:
        if k not in man:
            errors.append(f"missing required key: {k}")

    for sidecar in ("provenance_path", "profile_path", "quality_report_path"):
        rel = man.get(sidecar)
        if rel and not (pkg_dir / rel).is_file():
            errors.append(f"missing sidecar file: {rel}")

    if not (pkg_dir / "LICENSES" / "LICENSE.txt").is_file():
        errors.append("missing LICENSES/LICENSE.txt")

    files = man.get("files", [])
    if not files:
        errors.append("manifest lists zero audio files")

    for entry in files:
        rel = entry.get("relative_path", "")
        wav_path = pkg_dir / rel
        if not wav_path.is_file():
            errors.append(f"missing WAV: {rel}")
            continue
        actual_sha = sha256_file(wav_path)
        if actual_sha != entry.get("sha256"):
            errors.append(f"sha256 mismatch on {rel}")
        if entry.get("peak_dbfs", 0.0) > 0.0:
            errors.append(f"clipped peak_dbfs on {rel}: {entry.get('peak_dbfs')}")
        try:
            with wave.open(str(wav_path), "rb") as wf:
                if wf.getframerate() != man.get("sample_rate_hz"):
                    errors.append(f"sample rate mismatch on {rel}")
                if wf.getnframes() <= 0:
                    errors.append(f"zero-length WAV: {rel}")
        except Exception as exc:
            errors.append(f"unreadable WAV {rel}: {exc}")

    qa_path = pkg_dir / man.get("quality_report_path", "quality_report.json")
    if qa_path.is_file():
        qa = json.loads(qa_path.read_text(encoding="utf-8"))
        if not qa.get("all_passed", False):
            errors.append("quality_report.json reports all_passed=false")

    return {
        "package_id": man.get("package_id", pkg_dir.name),
        "category": man.get("category", "unknown"),
        "path": str(pkg_dir),
        "file_count": len(files),
        "passed": len(errors) == 0,
        "errors": errors,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--assets-dir", default="assets")
    ap.add_argument("--report", default="reports/package_validation.json")
    args = ap.parse_args()

    assets_dir = pathlib.Path(args.assets_dir)
    manifests = sorted(assets_dir.rglob("manifest.json"))
    results = [validate_package(m) for m in manifests]
    passed = sum(1 for r in results if r["passed"])
    failed = len(results) - passed

    report = {
        "assets_dir": str(assets_dir),
        "total_packages": len(results),
        "passed_packages": passed,
        "failed_packages": failed,
        "results": results,
    }
    report_path = pathlib.Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    print(f"Validated {len(results)} packages: {passed} passed, {failed} failed -> {report_path}")
    return 0 if failed == 0 and len(results) > 0 else 1


if __name__ == "__main__":
    sys.exit(main())
