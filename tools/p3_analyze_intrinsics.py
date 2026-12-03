#!/usr/bin/env python3
"""Validate a camera_calibration archive and create a candidate CameraInfo."""

import argparse
import json
import math
import re
import tarfile
import tempfile
from pathlib import Path

import yaml


def load_camera_info(path):
  data = yaml.safe_load(path.read_text(encoding="utf-8"))
  if not isinstance(data, dict):
    raise ValueError(f"invalid CameraInfo YAML: {path}")
  return data


def numbers(info, key):
  try:
    return [float(value) for value in info[key]["data"]]
  except (KeyError, TypeError, ValueError) as ex:
    raise ValueError(f"missing or invalid {key}") from ex


def reprojection_error(directory):
  patterns = [
    re.compile(r"average\s+reprojection\s+error[^0-9]*([0-9.]+)", re.IGNORECASE),
    re.compile(r"avg\s+reprojection\s+error[^0-9]*([0-9.]+)", re.IGNORECASE),
  ]
  for path in directory.glob("*.txt"):
    text = path.read_text(encoding="utf-8", errors="replace")
    for pattern in patterns:
      match = pattern.search(text)
      if match:
        return float(match.group(1))
  return None


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("archive", type=Path, help="calibrationdata.tar.gz or extracted directory")
  parser.add_argument(
    "--baseline", type=Path,
    default=Path(__file__).resolve().parents[1] /
    "src/rm_vision_bringup/config/camera_info.yaml")
  parser.add_argument("--output-dir", type=Path)
  args = parser.parse_args()

  temporary = None
  source = args.archive
  if source.is_file() and tarfile.is_tarfile(source):
    temporary = tempfile.TemporaryDirectory(prefix="p3-intrinsics-")
    with tarfile.open(source, "r:*") as archive:
      destination = Path(temporary.name).resolve()
      for member in archive.getmembers():
        target = (destination / member.name).resolve()
        if destination != target and destination not in target.parents:
          raise SystemExit(f"unsafe archive member: {member.name}")
        if not (member.isfile() or member.isdir()):
          raise SystemExit(f"unsupported archive member: {member.name}")
      archive.extractall(destination)
    source = Path(temporary.name)
  elif not source.is_dir():
    raise SystemExit(f"archive or directory not found: {source}")

  matches = sorted(source.rglob("ost.yaml"))
  if not matches:
    raise SystemExit(f"ost.yaml not found under {source}")
  calibrated = load_camera_info(matches[0])
  baseline = load_camera_info(args.baseline)

  width = int(calibrated.get("image_width", 0))
  height = int(calibrated.get("image_height", 0))
  k = numbers(calibrated, "camera_matrix")
  d = numbers(calibrated, "distortion_coefficients")
  if len(k) != 9 or len(d) < 5:
    raise SystemExit("camera matrix must have 9 values and distortion at least 5")
  if width <= 0 or height <= 0 or not all(math.isfinite(value) for value in k + d):
    raise SystemExit("calibration contains invalid dimensions or non-finite values")
  if k[0] <= 0.0 or k[4] <= 0.0:
    raise SystemExit("calibration focal lengths must be positive")

  baseline_k = numbers(baseline, "camera_matrix")
  baseline_d = numbers(baseline, "distortion_coefficients")
  output_dir = args.output_dir or matches[0].parent
  output_dir.mkdir(parents=True, exist_ok=True)

  candidate = dict(calibrated)
  candidate["camera_name"] = baseline.get("camera_name", calibrated.get("camera_name"))
  candidate_path = output_dir / "camera_info.candidate.yaml"
  candidate_path.write_text(
    yaml.safe_dump(candidate, sort_keys=False, allow_unicode=True), encoding="utf-8")

  summary = {
    "source": str(matches[0]),
    "candidate": str(candidate_path),
    "image_width": width,
    "image_height": height,
    "fx": k[0],
    "fy": k[4],
    "cx": k[2],
    "cy": k[5],
    "fx_change_ratio": (k[0] - baseline_k[0]) / baseline_k[0] if baseline_k[0] else None,
    "fy_change_ratio": (k[4] - baseline_k[4]) / baseline_k[4] if baseline_k[4] else None,
    "cx_change_px": k[2] - baseline_k[2],
    "cy_change_px": k[5] - baseline_k[5],
    "distortion_model": calibrated.get("distortion_model"),
    "distortion_coefficients": d,
    "average_reprojection_error_px": reprojection_error(matches[0].parent),
    "measurement_ok": {
      "dimensions_are_640": width == 640 and height == 640,
      "principal_point_inside_margin": (
        0 < k[2] < width and 0 < k[5] < height),
      "focal_change_under_10_percent": (
        abs((k[0] - baseline_k[0]) / baseline_k[0]) < 0.10 and
        abs((k[4] - baseline_k[4]) / baseline_k[4]) < 0.10),
      "principal_change_under_10_percent": (
        abs(k[2] - baseline_k[2]) < 0.10 * width and
        abs(k[5] - baseline_k[5]) < 0.10 * height),
    },
    "baseline_distortion_coefficients": baseline_d,
    "production_file_modified": False,
  }
  summary_path = output_dir / "intrinsics.summary.json"
  summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print(json.dumps(summary, indent=2, ensure_ascii=False))
  print(f"\ncandidate: {candidate_path}")
  print(f"summary:   {summary_path}")

  if temporary is not None:
    temporary.cleanup()


if __name__ == "__main__":
  main()
