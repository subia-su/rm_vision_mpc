#!/usr/bin/env python3
"""Offline time-sync and static-Pitch analysis for a P3 ROS 2 bag."""

import argparse
import bisect
import json
import math
from pathlib import Path

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


IMAGE_TOPIC = "/image_raw"
CAMERA_INFO_TOPIC = "/camera_info"
TARGET_TOPIC = "/tracker/target"
PNP_TOPIC = "/detector/pnp_candidates"
TRAJECTORY_TOPIC = "/serial_driver/trajectory"
TF_TOPIC = "/tf"


def stamp_ns(msg):
  return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def percentile(values, fraction):
  if not values:
    return None
  ordered = sorted(values)
  index = min(len(ordered) - 1, max(0, round((len(ordered) - 1) * fraction)))
  return ordered[index]


def median(values):
  value = percentile(values, 0.50)
  return value


def timing_stats(header_stamps, receive_stamps):
  header_steps = [
    (header_stamps[i] - header_stamps[i - 1]) / 1e6
    for i in range(1, len(header_stamps))
  ]
  receive_steps = [
    (receive_stamps[i] - receive_stamps[i - 1]) / 1e6
    for i in range(1, len(receive_stamps))
  ]
  transport_latency = [
    (receive_stamps[i] - header_stamps[i]) / 1e6
    for i in range(min(len(header_stamps), len(receive_stamps)))
  ]
  return {
    "count": len(header_stamps),
    "header_step_p50_ms": percentile(header_steps, 0.50),
    "header_step_p95_ms": percentile(header_steps, 0.95),
    "header_step_max_ms": max(header_steps, default=None),
    "receive_step_p50_ms": percentile(receive_steps, 0.50),
    "receive_step_p95_ms": percentile(receive_steps, 0.95),
    "receive_step_max_ms": max(receive_steps, default=None),
    "header_to_receive_p50_ms": percentile(transport_latency, 0.50),
    "header_to_receive_p95_ms": percentile(transport_latency, 0.95),
    "header_to_receive_max_ms": max(transport_latency, default=None),
    "header_reversed": sum(
      1 for i in range(1, len(header_stamps)) if header_stamps[i] <= header_stamps[i - 1]
    ),
    "receive_reversed": sum(
      1 for i in range(1, len(receive_stamps)) if receive_stamps[i] <= receive_stamps[i - 1]
    ),
  }


def nearest_delta_ms(reference_stamps, samples):
  deltas = []
  reference_stamps = sorted(reference_stamps)
  if not reference_stamps:
    return deltas
  for sample in samples:
    stamp = sample[0] if isinstance(sample, (tuple, list)) else sample
    index = bisect.bisect_left(reference_stamps, stamp)
    candidates = reference_stamps[max(0, index - 1):index + 1]
    if candidates:
      deltas.append((stamp - min(candidates, key=lambda value: abs(value - stamp))) / 1e6)
  return deltas


def rpy(transform):
  x = transform.rotation.x
  y = transform.rotation.y
  z = transform.rotation.z
  w = transform.rotation.w
  roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
  pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
  yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
  return roll, pitch, yaw


def correlation(xs, ys):
  if len(xs) < 3 or len(xs) != len(ys):
    return None
  mean_x = sum(xs) / len(xs)
  mean_y = sum(ys) / len(ys)
  covariance = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys))
  variance_x = sum((x - mean_x) ** 2 for x in xs)
  variance_y = sum((y - mean_y) ** 2 for y in ys)
  denominator = math.sqrt(variance_x * variance_y)
  return covariance / denominator if denominator > 1e-12 else None


def linear_slope(xs, ys):
  if len(xs) < 2 or len(xs) != len(ys):
    return None
  mean_x = sum(xs) / len(xs)
  mean_y = sum(ys) / len(ys)
  variance_x = sum((x - mean_x) ** 2 for x in xs)
  if variance_x <= 1e-12:
    return None
  return sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / variance_x


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("bag", type=Path)
  parser.add_argument("--output", type=Path)
  args = parser.parse_args()

  reader = rosbag2_py.SequentialReader()
  reader.open(
    rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3"),
    rosbag2_py.ConverterOptions(
      input_serialization_format="cdr", output_serialization_format="cdr"))

  images = []
  camera_info = []
  targets = []
  pnp_samples = []
  trajectories = []
  transforms = {}
  type_names = {entry.name: entry.type for entry in reader.get_all_topics_and_types()}
  message_types = {
    topic: get_message(type_name) for topic, type_name in type_names.items()
    if topic in {
      IMAGE_TOPIC, CAMERA_INFO_TOPIC, TARGET_TOPIC, PNP_TOPIC,
      TRAJECTORY_TOPIC, TF_TOPIC,
    }
  }

  while reader.has_next():
    topic, serialized, receive_ns = reader.read_next()
    message_type = message_types.get(topic)
    if message_type is None:
      continue
    message = deserialize_message(serialized, message_type)
    if topic == IMAGE_TOPIC:
      images.append((stamp_ns(message), receive_ns))
    elif topic == CAMERA_INFO_TOPIC:
      camera_info.append((stamp_ns(message), receive_ns))
    elif topic == TARGET_TOPIC:
      targets.append((receive_ns, message))
    elif topic == PNP_TOPIC:
      pnp_samples.append((receive_ns, message))
    elif topic == TRAJECTORY_TOPIC:
      trajectories.append((receive_ns, message))
    elif topic == TF_TOPIC:
      for transform in message.transforms:
        child = transform.child_frame_id
        transforms.setdefault(child, []).append(
          (receive_ns, stamp_ns(transform), *rpy(transform.transform)))

  image_stamps = [stamp for stamp, _ in images]
  image_receives = [receive for _, receive in images]
  camera_stamps = [stamp for stamp, _ in camera_info]
  camera_receives = [receive for _, receive in camera_info]
  summary = {
    "bag": str(args.bag),
    "topics": sorted(message_types),
    "image": timing_stats(image_stamps, image_receives),
    "camera_info": timing_stats(camera_stamps, camera_receives),
    "camera_info_vs_image_header_ms": {
      "count": len(camera_stamps),
      "p50": percentile(nearest_delta_ms(image_stamps, camera_info), 0.50),
      "p95": percentile(nearest_delta_ms(image_stamps, camera_info), 0.95),
      "max_abs": max(map(abs, nearest_delta_ms(image_stamps, camera_info)), default=None),
    },
  }

  target_receives = [receive for receive, _ in targets]
  target_headers = [stamp_ns(msg) for _, msg in targets]
  target_receive_ages = nearest_delta_ms(image_stamps, target_receives)
  target_header_offsets = nearest_delta_ms(image_stamps, target_headers)
  summary["target_receive_to_nearest_image_header_ms"] = {
    "count": len(target_receive_ages),
    "p50": percentile(target_receive_ages, 0.50),
    "p95": percentile(target_receive_ages, 0.95),
    "max_abs": max(map(abs, target_receive_ages), default=None),
  }
  summary["target_header_to_nearest_image_header_ms"] = {
    "count": len(target_header_offsets),
    "p50": percentile(target_header_offsets, 0.50),
    "p95": percentile(target_header_offsets, 0.95),
    "max_abs": max(map(abs, target_header_offsets), default=None),
  }
  summary["target_header_to_receive"] = timing_stats(target_headers, target_receives)

  target_z = [
    float(msg.position.z) for _, msg in targets
    if msg.tracking and math.isfinite(msg.position.z)
  ]
  target_quality = [
    float(msg.pnp_quality) for _, msg in targets
    if msg.tracking and math.isfinite(msg.pnp_quality)
  ]
  target_x = [float(msg.position.x) for _, msg in targets if msg.tracking]
  target_y = [float(msg.position.y) for _, msg in targets if msg.tracking]
  summary["tracker"] = {
    "target_messages": len(targets),
    "tracking_ratio": (
      sum(1 for _, msg in targets if msg.tracking) / len(targets) if targets else None),
    "measurement_accepted_ratio": (
      sum(1 for _, msg in targets if msg.measurement_accepted) / len(targets)
      if targets else None),
    "target_z_min": min(target_z, default=None),
    "target_z_max": max(target_z, default=None),
    "target_z_p2p": (max(target_z) - min(target_z)) if target_z else None,
    "target_x_median": median(target_x),
    "target_y_median": median(target_y),
    "target_z_median": median(target_z),
    "target_xy_distance_median": (
      math.hypot(median(target_x), median(target_y)) if target_x and target_y else None),
    "pnp_quality_p50": percentile(target_quality, 0.50),
    "pnp_quality_p95": percentile(target_quality, 0.95),
  }

  pnp_reasons = {}
  pnp_quality = []
  for _, msg in pnp_samples:
    for candidate in msg.candidates:
      pnp_quality.append(float(candidate.quality))
      reason = candidate.reason or "accepted"
      pnp_reasons[reason] = pnp_reasons.get(reason, 0) + 1
  summary["pnp_candidates"] = {
    "messages": len(pnp_samples),
    "count": len(pnp_quality),
    "quality_p50": percentile(pnp_quality, 0.50),
    "quality_p95": percentile(pnp_quality, 0.95),
    "reasons": pnp_reasons,
  }

  gimbal = transforms.get("gimbal_link", [])
  gimbal_receives = [entry[0] for entry in gimbal]
  summary["tf"] = {
    child: {
      "count": len(entries),
      "header_to_receive_p95_ms": percentile(
        [(receive - header) / 1e6 for receive, header, *_ in entries], 0.95),
      "receive_reversed": sum(
        1 for i in range(1, len(entries)) if entries[i][0] <= entries[i - 1][0]),
    }
    for child, entries in transforms.items()
  }

  z_values = []
  pitch_values = []
  command_pitch = []
  valid_command_pitch = []
  command_validity = []
  if gimbal and targets:
    for receive, msg in targets:
      if not msg.tracking or not math.isfinite(msg.position.z):
        continue
      index = bisect.bisect_left(gimbal_receives, receive)
      candidates = gimbal[max(0, index - 1):index + 1]
      if not candidates:
        continue
      nearest = min(candidates, key=lambda entry: abs(entry[0] - receive))
      if abs(nearest[0] - receive) > 50_000_000:
        continue
      z_values.append(float(msg.position.z))
      pitch_values.append(nearest[3])
  trajectory_receives = [receive for receive, _ in trajectories]
  for receive, msg in trajectories:
    if len(msg.data) >= 7 and math.isfinite(msg.data[6]):
      valid = bool(msg.data[0] > 0.5)
      pitch = float(msg.data[6])
      command_pitch.append(pitch)
      command_validity.append(valid)
      if valid:
        valid_command_pitch.append((receive, pitch))
  valid_pitch_steps = [
    abs(valid_command_pitch[index][1] - valid_command_pitch[index - 1][1])
    for index in range(1, len(valid_command_pitch))
    if valid_command_pitch[index][0] - valid_command_pitch[index - 1][0] <= 50_000_000
  ]
  validity_transitions = sum(
    1 for index in range(1, len(command_validity))
    if command_validity[index] != command_validity[index - 1]
  )
  summary["static_pitch_check"] = {
    "paired_samples": len(z_values),
    "target_z_vs_gimbal_pitch_correlation": correlation(pitch_values, z_values),
    "target_z_per_pitch_slope_m_per_rad": linear_slope(pitch_values, z_values),
    "gimbal_pitch_p2p_rad": (
      max(pitch_values) - min(pitch_values) if pitch_values else None),
    "target_z_p2p_m": (max(z_values) - min(z_values) if z_values else None),
    "command_pitch_p2p_rad": (
      max(command_pitch) - min(command_pitch) if command_pitch else None),
    "valid_command_pitch_p2p_rad": (
      max(pitch for _, pitch in valid_command_pitch) -
      min(pitch for _, pitch in valid_command_pitch)
      if valid_command_pitch else None),
    "valid_command_pitch_max_step_rad": (
      max(valid_pitch_steps) if valid_pitch_steps else None),
    "invalid_command_frames": sum(1 for valid in command_validity if not valid),
    "command_validity_transitions": validity_transitions,
    "gimbal_pitch_median_rad": median(pitch_values),
  }

  output = args.output or args.bag / "p3_summary.json"
  output.parent.mkdir(parents=True, exist_ok=True)
  output.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
  print(json.dumps(summary, indent=2, ensure_ascii=False))
  print(f"\nsummary: {output}")


if __name__ == "__main__":
  main()
