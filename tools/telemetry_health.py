#!/usr/bin/env python3
"""Read-only receipt accounting. Does not open a device or publish commands."""
import argparse
import csv
import json
import math
from pathlib import Path
import time


def crc_status(value):
    """Check a captured host frame, without claiming device acceptance."""
    if value is None:
        return 'not_observed'
    try:
        raw = bytes.fromhex(value)
    except (TypeError, ValueError):
        return 'malformed_hex'
    if len(raw) != 38 or raw[0] != 0xA6:
        return 'wrong_format'
    crc = 0xFFFF
    for byte in raw[:-2]:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return 'passed' if crc == int.from_bytes(raw[-2:], 'little') else 'failed'


class Spacing:
    def __init__(self, resolution_ms):
        if not math.isfinite(resolution_ms) or resolution_ms <= 0:
            raise ValueError('resolution_ms must be finite and positive')
        self.resolution_ms = resolution_ms
        self.previous = None
        self.intervals = 0
        self.reversed_timestamps = 0
        self.total_ms = 0.0
        self.minimum_ms = None
        self.maximum_ms = None
        self.over_resolution = 0

    def add(self, stamp_ns):
        if self.previous is not None:
            elapsed = (stamp_ns - self.previous) / 1e6
            if elapsed < 0:
                self.reversed_timestamps += 1
            else:
                self.intervals += 1
                self.total_ms += elapsed
                self.minimum_ms = elapsed if self.minimum_ms is None else min(self.minimum_ms, elapsed)
                self.maximum_ms = elapsed if self.maximum_ms is None else max(self.maximum_ms, elapsed)
                self.over_resolution += elapsed > self.resolution_ms
        self.previous = stamp_ns

    def report(self):
        if not self.intervals or self.reversed_timestamps:
            coverage = 'insufficient_or_invalid_timestamps'
        elif self.over_resolution:
            coverage = 'insufficient_for_requested_resolution'
        else:
            coverage = 'sample_spacing_within_requested_resolution'
        return {
            'intervals': self.intervals,
            'minimum_ms': self.minimum_ms,
            'maximum_ms': self.maximum_ms,
            'mean_ms': self.total_ms / self.intervals if self.intervals else None,
            'resolution_ms': self.resolution_ms,
            'intervals_over_resolution': self.over_resolution,
            'reversed_timestamps': self.reversed_timestamps,
            'coverage': coverage,
            'packet_delivery': 'not_verified_by_sampling',
        }


class ReceiptHealth:
    def __init__(self, timeout_ms=200.0, resolution_ms=40.0):
        if not math.isfinite(timeout_ms) or timeout_ms <= 0:
            raise ValueError('timeout_ms must be finite and positive')
        self.timeout_ns = timeout_ms * 1e6
        self.spacing = Spacing(resolution_ms)
        self.last_event = None
        self.last_frame = None
        self.previous_identity = None
        self.received = 0
        self.parsed = 0
        self.malformed = 0
        self.sequence_duplicates = 0
        self.sequence_backward = 0
        self.sequence_unobserved = 0
        self.run_changes = 0
        self.crc_failures = 0

    def observe(self, payload, received_ns=None, wall_ns=None):
        now = time.monotonic_ns() if received_ns is None else received_ns
        event = {
            'readonly_telemetry_health': 1,
            'received_steady_ns': now,
            'received_wall_ns': time.time_ns() if wall_ns is None else wall_ns,
            'parse_error': None,
        }
        self.received += 1
        self.spacing.add(now)
        try:
            frame = json.loads(payload) if isinstance(payload, str) else payload
            if not isinstance(frame, dict):
                raise ValueError('diagnostic must be an object')
            wire = frame['wire']
            sequence = wire['sequence']
            if type(wire['valid']) is not bool:
                raise ValueError('wire.valid must be boolean')
            if type(sequence) is not int or not 0 <= sequence <= 65535:
                raise ValueError('wire.sequence must be uint16')
            for key in ('age_ms', 'ttl_ms'):
                value = wire[key]
                if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                    raise ValueError('invalid wire.' + key)
            if wire['ttl_ms'] == 0:
                raise ValueError('wire.ttl_ms must be positive')
            run = frame['run_id']
            if not isinstance(run, str) or not run:
                raise ValueError('run_id must be a nonempty string')
            event['diagnostic'] = frame
            event['host_frame_crc'] = crc_status(wire.get('hex'))
            self.crc_failures += event['host_frame_crc'] == 'failed'
            next_identity = (run, sequence)
            if self.previous_identity is not None:
                previous_run, previous_sequence = self.previous_identity
                if previous_run != run:
                    self.run_changes += 1
                else:
                    delta = (sequence - previous_sequence) & 0xFFFF
                    if delta == 0:
                        self.sequence_duplicates += 1
                    elif delta < 0x8000:
                        self.sequence_unobserved += delta - 1
                    else:
                        self.sequence_backward += 1
                        next_identity = self.previous_identity
            self.previous_identity = next_identity
            self.last_frame = frame
            self.parsed += 1
        except (ValueError, TypeError, KeyError) as error:
            self.malformed += 1
            event['parse_error'] = str(error)
            event['raw_payload'] = payload
        self.last_event = event
        return event

    def snapshot(self, now_ns=None):
        now = time.monotonic_ns() if now_ns is None else now_ns
        event = self.last_event
        result = {
            'state': 'not_received', 'receipt_age_ms': None,
            'received': self.received, 'parsed': self.parsed, 'malformed': self.malformed,
            'host_frame_crc': 'not_observed', 'reported_valid_at_send': None,
            'host_write_complete': None, 'sequence': None,
            'device_acceptance': 'not_observed', 'motor_execution': 'not_observed',
            'rc_mode': 'not_observed', 'rc_online': 'not_observed',
            'stop_reason': 'not_observed',
        }
        if event is None:
            return result
        elapsed = now - event['received_steady_ns']
        result['receipt_age_ms'] = elapsed / 1e6
        if elapsed < 0:
            result['state'] = 'invalid_observer_clock'
        elif elapsed > self.timeout_ns:
            result['state'] = 'receive_timeout'
        elif event['parse_error'] is not None:
            result['state'] = 'received_malformed'
        else:
            wire = event['diagnostic']['wire']
            result.update(host_frame_crc=event['host_frame_crc'],
                          reported_valid_at_send=wire['valid'],
                          host_write_complete=wire.get('write_complete'),
                          sequence=wire['sequence'])
            if not wire['valid']:
                result['state'] = 'received_invalid'
            elif event['host_frame_crc'] not in ('passed', 'not_observed'):
                result['state'] = 'received_invalid_host_frame'
            elif wire['age_ms'] + elapsed / 1e6 > wire['ttl_ms']:
                result['state'] = 'expired_at_observer'
            else:
                result['state'] = 'received_valid_report'
        return result

    def report(self):
        return {
            'received': self.received, 'parsed': self.parsed, 'malformed': self.malformed,
            'host_frame_crc_failures': self.crc_failures,
            'sequence_duplicates': self.sequence_duplicates,
            'sequence_backward_observations': self.sequence_backward,
            'sequence_values_unobserved': self.sequence_unobserved,
            'run_changes': self.run_changes,
            'sequence_caveat': 'Unobserved values are not proof of serial or CAN loss.',
            'spacing': self.spacing.report(),
            'device_acceptance': 'not_observed', 'motor_execution': 'not_observed',
            'rc_mode': 'not_observed', 'rc_online': 'not_observed',
            'stop_reason': 'not_observed',
        }


def audit_file(path, timestamp_field='host_ns', resolution_ms=40.0):
    if path.suffix.lower() == '.csv':
        spacing = Spacing(resolution_ms)
        count = 0
        with path.open(newline='', encoding='utf-8-sig') as stream:
            for row in csv.DictReader(stream):
                spacing.add(int(row[timestamp_field]))
                count += 1
        return {'rows': count, 'timestamp_basis': 'csv.' + timestamp_field,
                'spacing': spacing.report(), 'device_acceptance': 'not_observed'}
    health = ReceiptHealth(resolution_ms=resolution_ms)
    basis = None
    with path.open(encoding='utf-8') as stream:
        for number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            record = json.loads(line)
            observed = record.get('readonly_telemetry_health') == 1
            current_basis = 'observer_receipt' if observed else 'producer_log_only'
            if basis not in (None, current_basis):
                raise ValueError('Mixed clock sources at line ' + str(number))
            basis = current_basis
            stamp = record['received_steady_ns'] if observed else record['origin_steady_ns']
            payload = record.get('diagnostic', record.get('raw_payload')) if observed else record
            health.observe(payload, received_ns=stamp, wall_ns=record.get('received_wall_ns', 0))
    return dict(health.report(), timestamp_basis=basis or 'empty')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--timestamp-field', default='host_ns')
    parser.add_argument('--resolution-ms', type=float, default=40.0)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    report = dict(source=str(args.input), **audit_file(
        args.input, args.timestamp_field, args.resolution_ms))
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(text + '\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    main()
