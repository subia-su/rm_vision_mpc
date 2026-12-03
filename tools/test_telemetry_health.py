#!/usr/bin/env python3
import json
from pathlib import Path
import tempfile
import unittest

from telemetry_health import ReceiptHealth, Spacing, audit_file, crc_status


def frame(sequence=1, valid=True, run='run-1', age=0, ttl=40):
    return {'run_id': run, 'frame_id': sequence, 'origin_steady_ns': 1000000000,
            'wire': {'valid': valid, 'sequence': sequence, 'age_ms': age,
                     'ttl_ms': ttl, 'write_complete': True, 'mcu_ack_available': False}}


class HealthTests(unittest.TestCase):
    def test_initial_unknown(self):
        self.assertEqual(ReceiptHealth().snapshot(0)['state'], 'not_received')

    def test_valid_invalid_and_timeout_are_distinct(self):
        health = ReceiptHealth(timeout_ms=50)
        health.observe(frame(), 0)
        self.assertEqual(health.snapshot(1)['state'], 'received_valid_report')
        health.observe(frame(2, False), 1000000)
        self.assertEqual(health.snapshot(2000000)['state'], 'received_invalid')
        self.assertEqual(health.snapshot(52000000)['state'], 'receive_timeout')

    def test_inclusive_ttl_and_observer_timeout_boundaries(self):
        health = ReceiptHealth(timeout_ms=50)
        health.observe(frame(age=10), 0)
        self.assertEqual(health.snapshot(30000000)['state'], 'received_valid_report')
        self.assertEqual(health.snapshot(30000001)['state'], 'expired_at_observer')
        self.assertEqual(health.snapshot(50000000)['state'], 'expired_at_observer')
        self.assertEqual(health.snapshot(50000001)['state'], 'receive_timeout')

    def test_producer_clock_does_not_replace_receipt_clock(self):
        health = ReceiptHealth()
        data = frame()
        data['origin_steady_ns'] = 10**22
        health.observe(data, 100)
        self.assertEqual(health.snapshot(101)['state'], 'received_valid_report')

    def test_malformed_overrides_old_valid_display(self):
        health = ReceiptHealth()
        health.observe(frame(), 0)
        for i, value in enumerate(['{', [], {}, {'wire': None}]):
            health.observe(value, i + 1)
            self.assertEqual(health.snapshot(i + 1)['state'], 'received_malformed')
        self.assertEqual(health.report()['malformed'], 4)

    def test_invalid_diagnostics_are_rejected(self):
        for key, value in [('valid', 1), ('sequence', -1), ('sequence', 65536),
                           ('age_ms', float('nan')), ('ttl_ms', 0), ('ttl_ms', float('inf'))]:
            data = frame()
            data['wire'][key] = value
            health = ReceiptHealth()
            health.observe(data, 0)
            self.assertEqual(health.snapshot(0)['state'], 'received_malformed')

    def test_counter_rollover_and_duplicates(self):
        health = ReceiptHealth()
        for i, sequence in enumerate([65535, 0, 0, 2]):
            health.observe(frame(sequence), i)
        self.assertEqual(health.report()['sequence_duplicates'], 1)
        self.assertEqual(health.report()['sequence_values_unobserved'], 1)
        self.assertEqual(health.report()['sequence_backward_observations'], 0)

    def test_run_change_restarts_sequence_baseline(self):
        health = ReceiptHealth()
        health.observe(frame(100), 0)
        health.observe(frame(0, run='new-run'), 1)
        self.assertEqual(health.report()['run_changes'], 1)
        self.assertEqual(health.report()['sequence_backward_observations'], 0)

    def test_backward_sequence_is_visible(self):
        health = ReceiptHealth()
        health.observe(frame(10), 0)
        health.observe(frame(9), 1)
        health.observe(frame(11), 2)
        self.assertEqual(health.report()['sequence_backward_observations'], 1)
        self.assertEqual(health.report()['sequence_values_unobserved'], 0)

    def test_missing_ack_never_becomes_execution_confirmation(self):
        data = frame()
        data['wire']['mcu_ack_available'] = True
        data['feedback'] = {'available': True, 'counter': 100, 'rc_mode_available': False}
        health = ReceiptHealth()
        health.observe(data, 0)
        state = health.snapshot(0)
        for name in ('device_acceptance', 'motor_execution', 'rc_mode', 'rc_online', 'stop_reason'):
            self.assertEqual(state[name], 'not_observed')

    def test_crc_known_capture_and_corruption(self):
        value = 'a600dc5f4254083b030028000000000000000000000000000000000000000000000000001e88'
        self.assertEqual(crc_status(value), 'passed')
        raw = bytearray.fromhex(value)
        raw[12] ^= 1
        self.assertEqual(crc_status(raw.hex()), 'failed')
        self.assertEqual(crc_status(None), 'not_observed')
        self.assertEqual(crc_status('xx'), 'malformed_hex')
        self.assertEqual(crc_status('a6'), 'wrong_format')

    def test_failed_host_crc_display(self):
        data = frame()
        data['wire']['hex'] = 'a6' + '00' * 37
        health = ReceiptHealth()
        health.observe(data, 0)
        self.assertEqual(health.snapshot(0)['state'], 'received_invalid_host_frame')

    def test_sparse_coverage_does_not_certify_packet_delivery(self):
        spacing = Spacing(40)
        for stamp in (0, 200000000, 500000000):
            spacing.add(stamp)
        result = spacing.report()
        self.assertEqual(result['intervals_over_resolution'], 2)
        self.assertEqual(result['coverage'], 'insufficient_for_requested_resolution')
        self.assertEqual(result['packet_delivery'], 'not_verified_by_sampling')

    def test_dense_coverage_still_does_not_certify_packet_delivery(self):
        spacing = Spacing(40)
        spacing.add(0)
        spacing.add(20000000)
        result = spacing.report()
        self.assertEqual(result['coverage'], 'sample_spacing_within_requested_resolution')
        self.assertEqual(result['packet_delivery'], 'not_verified_by_sampling')

    def test_clock_reversal_is_visible(self):
        health = ReceiptHealth()
        health.observe(frame(), 100)
        self.assertEqual(health.snapshot(99)['state'], 'invalid_observer_clock')
        health.observe(frame(2), 90)
        self.assertEqual(health.report()['spacing']['reversed_timestamps'], 1)

    def test_observer_log_round_trip(self):
        health = ReceiptHealth()
        events = [health.observe(frame(), 0, 1000), health.observe('bad', 20000000, 2000)]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'receipt.jsonl'
            path.write_text(''.join(json.dumps(e) + '\n' for e in events))
            result = audit_file(path)
        self.assertEqual(result['timestamp_basis'], 'observer_receipt')
        self.assertEqual(result['malformed'], 1)
        self.assertEqual(result['spacing']['maximum_ms'], 20)

    def test_producer_log_is_labelled(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'producer.jsonl'
            path.write_text(json.dumps(frame()) + '\n')
            self.assertEqual(audit_file(path)['timestamp_basis'], 'producer_log_only')

    def test_csv_spacing(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'probe.csv'
            path.write_text('host_ns,mode\n0,2\n307000000,2\n')
            result = audit_file(path)
        self.assertEqual(result['spacing']['maximum_ms'], 307)
        self.assertEqual(result['spacing']['coverage'], 'insufficient_for_requested_resolution')

    def test_mixed_clock_sources_are_rejected(self):
        event = ReceiptHealth().observe(frame(), 0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'mixed.jsonl'
            path.write_text(json.dumps(event) + '\n' + json.dumps(frame()) + '\n')
            with self.assertRaisesRegex(ValueError, 'Mixed clock'):
                audit_file(path)

    def test_configuration_validation(self):
        for value in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                ReceiptHealth(timeout_ms=value)
            with self.assertRaises(ValueError):
                Spacing(value)


if __name__ == '__main__':
    unittest.main(verbosity=2)
