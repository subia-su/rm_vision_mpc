#!/usr/bin/env python3
"""Guided chessboard capture and intrinsic calibration without a GUI."""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


SENSOR_QOS = QoSProfile(
  depth=5,
  history=HistoryPolicy.KEEP_LAST,
  reliability=ReliabilityPolicy.BEST_EFFORT,
)


def feature_vector(rvec, tvec, corners, image_shape):
  points = corners.reshape(-1, 2)
  span = points.max(axis=0) - points.min(axis=0)
  center = (points.max(axis=0) + points.min(axis=0)) * 0.5
  depth = max(float(tvec[2, 0]), 1e-6)
  return np.array([
    *rvec.reshape(-1),
    float(tvec[0, 0]) / depth,
    float(tvec[1, 0]) / depth,
    math.log(depth),
    float(center[0]) / image_shape[1],
    float(center[1]) / image_shape[0],
    float(span[0]) / image_shape[1],
    float(span[1]) / image_shape[0],
  ])


def unique_enough(features, candidate):
  weights = np.array([1.0, 1.0, 1.0, 1.5, 1.5, 0.5, 1.5, 1.5, 1.0, 1.0])
  return all(np.linalg.norm((candidate - existing) * weights) >= 0.12 for existing in features)


def coverage(samples):
  x_centers = [sample["center_x"] for sample in samples]
  y_centers = [sample["center_y"] for sample in samples]
  scales = [sample["scale"] for sample in samples]
  tilts = [sample["tilt_norm"] for sample in samples]
  return {
    "x_min": min(x_centers, default=0.0),
    "x_max": max(x_centers, default=0.0),
    "y_min": min(y_centers, default=0.0),
    "y_max": max(y_centers, default=0.0),
    "scale_min": min(scales, default=0.0),
    "scale_max": max(scales, default=0.0),
    "tilt_max": max(tilts, default=0.0),
  }


def coverage_ready(samples, target):
  stats = coverage(samples)
  return (
    len(samples) >= target and
    stats["x_max"] - stats["x_min"] >= 0.40 and
    stats["y_max"] - stats["y_min"] >= 0.35 and
    stats["scale_min"] > 0.0 and stats["scale_max"] / stats["scale_min"] >= 1.25 and
    stats["tilt_max"] >= 0.30)


def guidance(samples):
  stats = coverage(samples)
  suggestions = []
  if stats["x_min"] > 0.20:
    suggestions.append("move toward LEFT image edge")
  if stats["x_max"] < 0.80:
    suggestions.append("move toward RIGHT image edge")
  if stats["y_min"] > 0.20:
    suggestions.append("move toward TOP image edge")
  if stats["y_max"] < 0.80:
    suggestions.append("move toward BOTTOM image edge")
  if stats["scale_max"] / max(stats["scale_min"], 1e-6) < 1.25:
    suggestions.append("alternate CLOSER and FARTHER")
  if stats["tilt_max"] < 0.30:
    suggestions.append("tilt around BOTH axes")
  return "; ".join(suggestions[:2]) if suggestions else "hold a new stable pose"


class AutoIntrinsicNode(Node):
  def __init__(self, args):
    super().__init__("p3_auto_intrinsics")
    self.args = args
    self.bridge = CvBridge()
    self.camera_matrix = None
    self.distortion = None
    self.features = []
    self.samples = []
    self.last_capture = 0.0
    self.last_status = 0.0
    self.done = False
    self.started = time.monotonic()
    self.output = Path(args.output)
    self.sample_dir = self.output / "samples"
    self.sample_dir.mkdir(parents=True, exist_ok=False)
    self.columns, self.rows = [int(value) for value in args.size.lower().split("x")]
    self.object_points = np.zeros((self.columns * self.rows, 3), np.float32)
    self.object_points[:, :2] = np.mgrid[
      0:self.columns, 0:self.rows].T.reshape(-1, 2) * args.square
    self.create_subscription(CameraInfo, "/camera_info", self.on_camera_info, SENSOR_QOS)
    self.create_subscription(Image, "/image_raw", self.on_image, SENSOR_QOS)
    self.get_logger().info(
      f"Guided capture: {self.columns}x{self.rows}, square={args.square}m, "
      f"target={args.target_samples}, timeout={args.timeout}s")

  def on_camera_info(self, message):
    matrix = np.array(message.k, dtype=np.float64).reshape(3, 3)
    distortion = np.array(message.d, dtype=np.float64).reshape(1, -1)
    if np.isfinite(matrix).all() and np.isfinite(distortion).all():
      self.camera_matrix = matrix
      self.distortion = distortion

  def on_image(self, message):
    if self.done or self.camera_matrix is None or self.distortion is None:
      return
    now = time.monotonic()
    if now - self.started > self.args.timeout:
      self.done = True
      return
    image = self.bridge.imgmsg_to_cv2(message, "bgr8")
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    flags = cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCornersSB(gray, (self.columns, self.rows), flags=flags)
    if not found:
      found, corners = cv2.findChessboardCornersSB(
        gray, (self.columns, self.rows),
        flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not found:
      return
    points = corners.reshape(-1, 2)
    margin = 4.0
    if (
      points[:, 0].min() < margin or points[:, 1].min() < margin or
      points[:, 0].max() > image.shape[1] - 1 - margin or
      points[:, 1].max() > image.shape[0] - 1 - margin):
      return

    solved, rvec, tvec = cv2.solvePnP(
      self.object_points, corners, self.camera_matrix, self.distortion,
      flags=cv2.SOLVEPNP_IPPE)
    if not solved or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
      return
    candidate_feature = feature_vector(rvec, tvec, corners, image.shape[:2])
    if now - self.last_capture >= self.args.min_interval and unique_enough(
        self.features, candidate_feature):
      index = len(self.samples)
      annotated = image.copy()
      cv2.drawChessboardCorners(
        annotated, (self.columns, self.rows), corners, True)
      path = self.sample_dir / f"sample_{index:03d}.png"
      cv2.imwrite(str(path), annotated)
      center = points.mean(axis=0)
      span = points.max(axis=0) - points.min(axis=0)
      sample = {
        "index": index,
        "image": str(path),
        "corners": points.tolist(),
        "rvec": rvec.reshape(-1).tolist(),
        "tvec": tvec.reshape(-1).tolist(),
        "center_x": float(center[0] / image.shape[1]),
        "center_y": float(center[1] / image.shape[0]),
        "scale": float(math.sqrt(span[0] * span[1]) / image.shape[0]),
        "tilt_norm": float(np.linalg.norm(rvec)),
      }
      self.features.append(candidate_feature)
      self.samples.append(sample)
      self.last_capture = now
      print(
        f"CAPTURE {len(self.samples):02d}: center=({sample['center_x']:.2f},"
        f"{sample['center_y']:.2f}) scale={sample['scale']:.3f} "
        f"tilt={sample['tilt_norm']:.2f}", flush=True)

      if coverage_ready(self.samples, self.args.target_samples):
        self.done = True
        return

    if now - self.last_status >= 1.0:
      self.last_status = now
      stats = coverage(self.samples)
      print(
        f"STATUS samples={len(self.samples)}/{self.args.target_samples} "
        f"x={stats['x_min']:.2f}..{stats['x_max']:.2f} "
        f"y={stats['y_min']:.2f}..{stats['y_max']:.2f} "
        f"scale={stats['scale_min']:.3f}..{stats['scale_max']:.3f} "
        f"tilt={stats['tilt_max']:.2f} | NEXT: {guidance(self.samples)}",
        flush=True)


def calibrate(args, samples):
  columns, rows = [int(value) for value in args.size.lower().split("x")]
  object_points = np.zeros((columns * rows, 3), np.float32)
  object_points[:, :2] = np.mgrid[
    0:columns, 0:rows].T.reshape(-1, 2) * args.square
  image_points = [np.asarray(sample["corners"], np.float32).reshape(-1, 1, 2)
                  for sample in samples]
  objects = [object_points for _ in image_points]
  rms, matrix, distortion, rvecs, tvecs = cv2.calibrateCamera(
    objects, image_points, args.image_size, None, None,
    criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 100, 1e-8))
  per_view = []
  for index, sample in enumerate(samples):
    projected, _ = cv2.projectPoints(
      objects[index], rvecs[index], tvecs[index], matrix, distortion)
    error = cv2.norm(image_points[index], projected, cv2.NORM_L2) / len(projected)
    per_view.append(error)
  return rms, matrix, distortion, per_view


def camera_info_yaml(args, matrix, distortion):
  data = {
    "image_width": args.image_size[0],
    "image_height": args.image_size[1],
    "camera_name": args.camera_name,
    "camera_matrix": {
      "rows": 3,
      "cols": 3,
      "data": matrix.reshape(-1).tolist(),
    },
    "distortion_model": "plumb_bob",
    "distortion_coefficients": {
      "rows": 1,
      "cols": int(distortion.size),
      "data": distortion.reshape(-1).tolist(),
    },
    "rectification_matrix": {
      "rows": 3,
      "cols": 3,
      "data": np.eye(3).reshape(-1).tolist(),
    },
    "projection_matrix": {
      "rows": 3,
      "cols": 4,
      "data": np.array([
        matrix[0, 0], 0.0, matrix[0, 2], 0.0,
        0.0, matrix[1, 1], matrix[1, 2], 0.0,
        0.0, 0.0, 1.0, 0.0,
      ]).tolist(),
    },
  }
  return data


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("--size", default="8x11", help="interior corners as COLxROW")
  parser.add_argument("--square", type=float, default=0.003, help="square size in meters")
  parser.add_argument("--output", type=Path, required=True)
  parser.add_argument("--target-samples", type=int, default=50)
  parser.add_argument("--min-samples", type=int, default=40)
  parser.add_argument("--timeout", type=float, default=180.0)
  parser.add_argument("--min-interval", type=float, default=0.6)
  parser.add_argument("--image-size", default="640x640")
  parser.add_argument("--camera-name", default="narrow_stereo")
  args = parser.parse_args()
  args.image_size = tuple(int(value) for value in args.image_size.lower().split("x"))

  rclpy.init()
  node = AutoIntrinsicNode(args)
  try:
    while rclpy.ok() and not node.done:
      rclpy.spin_once(node, timeout_sec=0.1)
  finally:
    node.destroy_node()
    rclpy.shutdown()

  if len(node.samples) < args.min_samples:
    raise SystemExit(
      f"only {len(node.samples)} valid samples; need at least {args.min_samples}")
  rms, matrix, distortion, per_view = calibrate(args, node.samples)
  candidate = camera_info_yaml(args, matrix, distortion)
  candidate_path = args.output / "ost.yaml"
  candidate_path.write_text(
    yaml.safe_dump(candidate, sort_keys=False, allow_unicode=True), encoding="utf-8")
  summary = {
    "samples": len(node.samples),
    "rms_reprojection_error_px": float(rms),
    "camera_matrix": matrix.tolist(),
    "distortion_coefficients": distortion.reshape(-1).tolist(),
    "per_view_errors_px": per_view,
    "coverage": coverage(node.samples),
    "candidate": str(candidate_path),
  }
  (args.output / "intrinsics.summary.json").write_text(
    json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  (args.output / "samples.json").write_text(
    json.dumps(node.samples, indent=2) + "\n", encoding="utf-8")
  print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)


if __name__ == "__main__":
  main()
