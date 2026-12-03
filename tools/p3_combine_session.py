#!/usr/bin/env python3
"""Combine P3 bag summaries into one calibration/time-sync report."""

import argparse
import json
from pathlib import Path


def number(value):
  return value if isinstance(value, (int, float)) else None


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("session_dir", type=Path)
  args = parser.parse_args()
  session = args.session_dir.resolve()
  if not session.is_dir():
    raise SystemExit(f"session directory not found: {session}")

  captures = []
  for path in sorted(session.glob("*.summary.json")):
    data = json.loads(path.read_text(encoding="utf-8"))
    captures.append({
      "label": path.name.removesuffix(".summary.json"),
      "summary": path.name,
      "image_count": data.get("image", {}).get("count"),
      "image_header_reversed": data.get("image", {}).get("header_reversed"),
      "image_latency_p95_ms": data.get("image", {}).get("header_to_receive_p95_ms"),
      "tracking_ratio": data.get("tracker", {}).get("tracking_ratio"),
      "measurement_accepted_ratio": data.get("tracker", {}).get(
        "measurement_accepted_ratio"),
      "target_z_p2p_m": data.get("tracker", {}).get("target_z_p2p"),
      "pitch_correlation": data.get("static_pitch_check", {}).get(
        "target_z_vs_gimbal_pitch_correlation"),
      "pitch_slope_m_per_rad": data.get("static_pitch_check", {}).get(
        "target_z_per_pitch_slope_m_per_rad"),
    })

  by_label = {capture["label"]: capture for capture in captures}
  checks = {}
  if "static_time_sync" in by_label:
    value = number(by_label["static_time_sync"]["target_z_p2p_m"])
    checks["static_z_stable"] = value is not None and value <= 0.10
  if "pitch_sweep" in by_label:
    correlation = number(by_label["pitch_sweep"]["pitch_correlation"])
    slope = number(by_label["pitch_sweep"]["pitch_slope_m_per_rad"])
    checks["pitch_independent_height"] = (
      correlation is not None and abs(correlation) <= 0.30 and
      slope is not None and abs(slope) <= 0.05)
  checks["timestamps_monotonic"] = all(
    capture["image_header_reversed"] in (0, None) for capture in captures)
  checks["image_latency_p95_under_50ms"] = all(
    value is None or value <= 50.0
    for value in (capture["image_latency_p95_ms"] for capture in captures))
  for distance in (2, 4, 6, 8):
    label = f"static_{distance}m"
    if label not in by_label:
      checks[f"{label}_tracking"] = False
      continue
    capture = by_label[label]
    tracking = number(capture["tracking_ratio"])
    accepted = number(capture["measurement_accepted_ratio"])
    checks[f"{label}_tracking"] = tracking is not None and tracking >= 0.95
    checks[f"{label}_measurement_accepted"] = accepted is not None and accepted >= 0.90

  intrinsics_status_path = session / "intrinsics.status.json"
  intrinsics = (
    json.loads(intrinsics_status_path.read_text(encoding="utf-8"))
    if intrinsics_status_path.exists() else {"intrinsics_skipped": False})
  report = {
    "session_dir": str(session),
    "intrinsics": intrinsics,
    "captures": captures,
    "checks": checks,
    "all_required_checks_pass": all(checks.values()) if checks else False,
    "production_configuration_modified": False,
  }
  json_path = session / "p3_session_report.json"
  json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

  lines = [
    "# P3 calibration and time-sync session",
    "",
    f"- Session: `{session}`",
    f"- Intrinsics skipped: `{str(intrinsics.get('intrinsics_skipped', False)).lower()}`",
    f"- Production configuration modified: `false`",
    "",
    "| Capture | Images | Header reversed | Image p95 ms | Tracking | Accepted | Z P2P m | Pitch corr | Pitch slope m/rad |",
    "|---|---:|---:|---:|---:|---:|---:|---:|---:|",
  ]
  for capture in captures:
    lines.append(
      f"| {capture['label']} | {capture['image_count']} | "
      f"{capture['image_header_reversed']} | {capture['image_latency_p95_ms']} | "
      f"{capture['tracking_ratio']} | {capture['measurement_accepted_ratio']} | "
      f"{capture['target_z_p2p_m']} | {capture['pitch_correlation']} | "
      f"{capture['pitch_slope_m_per_rad']} |")
  lines.extend(["", "## Checks", ""])
  for name, passed in checks.items():
    lines.append(f"- `{name}`: `{str(bool(passed)).lower()}`")
  lines.append("")
  markdown_path = session / "p3_session_report.md"
  markdown_path.write_text("\n".join(lines), encoding="utf-8")

  print(json.dumps(report, indent=2, ensure_ascii=False))
  print(f"\nreport: {markdown_path}")


if __name__ == "__main__":
  main()
