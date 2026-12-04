#!/usr/bin/env python3
"""Recover chessboard corners from annotated guided-capture samples."""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def detect_annotated(path, size):
  image = cv2.imread(str(path))
  if image is None:
    return None
  hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
  color_mask = ((hsv[:, :, 1] > 70) & (hsv[:, :, 2] > 60)).astype(np.uint8) * 255
  clean = cv2.inpaint(image, color_mask, 3, cv2.INPAINT_TELEA)
  gray = cv2.cvtColor(clean, cv2.COLOR_BGR2GRAY)
  found, corners = cv2.findChessboardCornersSB(
    gray, size,
    flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
  return corners.astype(np.float32) if found else None


def calibrate(object_points, image_points, image_size, flags):
  rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
    [object_points] * len(image_points), image_points, image_size, None, None, flags=flags,
    criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-8))
  errors = []
  for index, points in enumerate(image_points):
    projected, _ = cv2.projectPoints(
      object_points, rvecs[index], tvecs[index], matrix, distortion)
    errors.append(float(cv2.norm(points, projected, cv2.NORM_L2) / len(points)))
  return float(rms), matrix, distortion, errors


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("samples", type=Path)
  parser.add_argument("--output", type=Path, required=True)
  parser.add_argument("--size", default="8x11")
  parser.add_argument("--square", type=float, default=0.003)
  parser.add_argument("--image-size", default="640x640")
  parser.add_argument("--max-view-error", type=float, default=2.0)
  parser.add_argument("--camera-name", default="narrow_stereo")
  parser.add_argument("--fix-k3", action="store_true")
  parser.add_argument("--zero-tangent", action="store_true")
  args = parser.parse_args()

  columns, rows = [int(value) for value in args.size.lower().split("x")]
  image_size = tuple(int(value) for value in args.image_size.lower().split("x"))
  flags = 0
  if args.fix_k3:
    flags |= cv2.CALIB_FIX_K3
  if args.zero_tangent:
    flags |= cv2.CALIB_ZERO_TANGENT_DIST
  object_points = np.zeros((columns * rows, 3), np.float32)
  object_points[:, :2] = np.mgrid[
    0:columns, 0:rows].T.reshape(-1, 2) * args.square

  records = []
  for path in sorted(args.samples.glob("sample_*.png")):
    corners = detect_annotated(path, (columns, rows))
    if corners is not None:
      records.append({"image": str(path), "corners": corners})
  if len(records) < 30:
    raise SystemExit(f"only recovered {len(records)} samples")

  active = records
  for _ in range(3):
    image_points = [record["corners"] for record in active]
    rms, matrix, distortion, errors = calibrate(
      object_points, image_points, image_size, flags)
    keep = [record for record, error in zip(active, errors) if error <= args.max_view_error]
    if len(keep) == len(active) or len(keep) < 30:
      break
    active = keep

  image_points = [record["corners"] for record in active]
  rms, matrix, distortion, errors = calibrate(
    object_points, image_points, image_size, flags)
  args.output.mkdir(parents=True, exist_ok=True)
  info = {
    "image_width": image_size[0],
    "image_height": image_size[1],
    "camera_name": args.camera_name,
    "camera_matrix": {"rows": 3, "cols": 3, "data": matrix.reshape(-1).tolist()},
    "distortion_model": "plumb_bob",
    "distortion_coefficients": {
      "rows": 1,
      "cols": int(distortion.size),
      "data": distortion.reshape(-1).tolist(),
    },
    "rectification_matrix": {
      "rows": 3, "cols": 3, "data": np.eye(3).reshape(-1).tolist()},
    "projection_matrix": {
      "rows": 3,
      "cols": 4,
      "data": [
        float(matrix[0, 0]), 0.0, float(matrix[0, 2]), 0.0,
        0.0, float(matrix[1, 1]), float(matrix[1, 2]), 0.0,
        0.0, 0.0, 1.0, 0.0,
      ],
    },
  }
  candidate = args.output / "ost.yaml"
  candidate.write_text(
    yaml.safe_dump(info, sort_keys=False, allow_unicode=True), encoding="utf-8")
  summary = {
    "input_samples": len(records),
    "used_samples": len(active),
    "discarded_samples": len(records) - len(active),
    "rms_reprojection_error_px": rms,
    "per_view_errors_px": errors,
    "camera_matrix": matrix.tolist(),
    "distortion_coefficients": distortion.reshape(-1).tolist(),
    "candidate": str(candidate),
  }
  (args.output / "recovery.summary.json").write_text(
    json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
  main()
