"""Measured, joint-name-aware coherent state window. No ROS/control dependency.
Positions are never synthesized. Optional velocity/effort remain explicitly
missing/non-finite rather than being interpreted as zero force.
"""
import hashlib
import math
import threading
import xml.etree.ElementTree as ET
from pathlib import Path
import yaml


def fixture_spec(controllers_file, srdf_file):
    controllers_file, srdf_file = Path(controllers_file), Path(srdf_file)
    controllers = yaml.safe_load(controllers_file.read_text())
    arm = controllers['joint_trajectory_controller']['ros__parameters']['joints']
    fingers = controllers['gripper_controller']['ros__parameters']['joints']
    root = ET.parse(srdf_file).getroot()
    arm_values = {j.get('name'): float(j.get('value')) for j in root.find("group_state[@name='stowed'][@group='robot_arm']")}
    hand_values = {j.get('name'): float(j.get('value')) for j in root.find("group_state[@name='closed'][@group='hand']")}
    expected = {**arm_values, **hand_values}
    assert len(set(arm + fingers)) == len(arm + fingers)
    assert all(j in expected for j in arm + fingers)
    return {'arm': arm, 'fingers': fingers, 'expected': expected,
            'arm_tolerance': .01, 'finger_tolerance': .001,
            'max_age_sim_s': .5, 'max_coherence_sim_s': .1,
            'future_tolerance_sim_s': .02,
            'stopped_velocity_limits': {**{j:float(controllers['joint_trajectory_controller']['ros__parameters']['constraints']['stopped_velocity_tolerance']) for j in arm},**{j:float(controllers['gripper_controller']['ros__parameters']['constraints']['stopped_velocity_tolerance']) for j in fingers}},
            'required_controllers': ['joint_state_broadcaster', 'joint_trajectory_controller', 'gripper_controller'],
            'configuration': {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in [controllers_file, srdf_file]}}


class JointStateWindow:
    def __init__(self, spec):
        self.spec = spec
        self.required = set(spec['arm'] + spec['fingers'])
        self.values = {}
        self.invalid = {}
        self.last_clock = None
        self.clock_fault = False
        self.epoch = 0
        self.counters = {'accepted_joint_updates': 0, 'older_ignored': 0,
                         'irrelevant_packets': 0, 'rejected_packets': 0}
        self.lock = threading.RLock()

    def observe_clock(self, now):
        with self.lock:
            if self.last_clock is not None and now < self.last_clock - .002:
                self.epoch += 1
                self.clock_fault = True
                self.values.clear()
                self.invalid.clear()
            self.last_clock = now
            return not self.clock_fault

    def ingest(self, names, positions, stamp, receipt_sim, receipt_monotonic,
               receipt_unix, velocities=(), efforts=(), source='unknown',
               dds_source_timestamp=0):
        with self.lock:
            if not self.observe_clock(receipt_sim):
                return {'accepted': False, 'reason': 'CLOCK_EPOCH_RESET'}
            relevant = self.required.intersection(names)
            if not relevant:
                self.counters['irrelevant_packets'] += 1
                return {'accepted': False, 'reason': 'UNRELATED_JOINTS'}
            bad = (not math.isfinite(stamp) or stamp < 0 or
                   stamp > receipt_sim + self.spec['future_tolerance_sim_s'] or
                   len(names) != len(positions) or len(set(names)) != len(names))
            if bad:
                for name in relevant:
                    if stamp >= self.values.get(name, {}).get('source_sim', -1):
                        self.invalid[name] = stamp if math.isfinite(stamp) else receipt_sim
                self.counters['rejected_packets'] += 1
                return {'accepted': False, 'reason': 'MALFORMED_DUPLICATE_OR_EPOCH_MISMATCH'}
            accepted = 0
            for i, name in enumerate(names):
                if name not in self.required:
                    continue
                value = positions[i]
                old = self.values.get(name)
                if old and stamp < old['source_sim']:
                    self.counters['older_ignored'] += 1
                    continue
                if not math.isfinite(value):
                    self.invalid[name] = stamp
                    continue
                if old and stamp == old['source_sim']:
                    if abs(value - old['position']) > 1e-9:
                        self.invalid[name] = stamp
                    continue
                if old and source != old['source'] and stamp-old['source_sim'] <= self.spec['max_coherence_sim_s'] and abs(value-old['position']) > 1e-4:
                    self.invalid[name] = stamp
                    continue
                self.values[name] = {
                    'position': value, 'velocity': velocities[i] if len(velocities) == len(names) and math.isfinite(velocities[i]) else None,
                    'effort': efforts[i] if len(efforts) == len(names) and math.isfinite(efforts[i]) else None,
                    'effort_present': len(efforts) == len(names),
                    'source_sim': stamp, 'receipt_sim': receipt_sim,
                    'receipt_monotonic': receipt_monotonic, 'receipt_unix': receipt_unix,
                    'source': source, 'dds_source_timestamp_ns': int(dds_source_timestamp),
                    'clock_epoch': self.epoch}
                if stamp > self.invalid.get(name, -1):
                    self.invalid.pop(name, None)
                accepted += 1
            self.counters['accepted_joint_updates'] += accepted
            return {'accepted': bool(accepted), 'reason': 'MEASURED_UPDATES' if accepted else 'NO_NEWER_COMPATIBLE_UPDATES'}

    def snapshot(self, now, require_fixture=True):
        with self.lock:
            self.observe_clock(now)
            reasons = []
            if self.clock_fault:
                reasons.append('CLOCK_EPOCH_RESET_REQUIRES_FRESH_INSTANCE')
            joints = {name: dict(self.values[name]) for name in sorted(self.required) if name in self.values}
            missing = sorted(self.required - joints.keys())
            if missing:
                reasons.append('MISSING_REQUIRED:' + ','.join(missing))
            for name, value in joints.items():
                age = now - value['source_sim']
                value['age_sim_s'] = age
                if not -self.spec['future_tolerance_sim_s'] <= age <= self.spec['max_age_sim_s']:
                    reasons.append('STALE_OR_FUTURE:' + name)
                if self.invalid.get(name, -1) >= value['source_sim']:
                    reasons.append('CONFLICTING_OR_INVALID_UPDATE:' + name)
                if require_fixture:
                    tolerance = self.spec['arm_tolerance'] if name in self.spec['arm'] else self.spec['finger_tolerance']
                    if abs(value['position']-self.spec['expected'][name]) >= tolerance:
                        reasons.append('OUTSIDE_INITIAL_FIXTURE:' + name)
            stamps = [v['source_sim'] for v in joints.values()]
            span = max(stamps)-min(stamps) if stamps else None
            if span is not None and span > self.spec['max_coherence_sim_s']:
                reasons.append('INCOHERENT_SOURCE_TIMESTAMPS')
            return {'ready': not reasons, 'reasons': reasons, 'captured_sim': now,
                    'clock_epoch': self.epoch, 'required_joints': sorted(self.required),
                    'joints': joints, 'source_span_sim_s': span,
                    'limits': {k: self.spec[k] for k in ['max_age_sim_s', 'max_coherence_sim_s', 'future_tolerance_sim_s', 'arm_tolerance', 'finger_tolerance']},
                    'configuration': self.spec['configuration'], 'counters': dict(self.counters),
                    'clock_domains': {'source_sim': 'ROS simulation time', 'receipt_sim': 'ROS simulation time', 'receipt_monotonic': 'Linux monotonic seconds', 'receipt_unix': 'Unix wall seconds', 'dds_source_timestamp_ns': 'RMW publisher timestamp; not used as ROS time'},
                    'effort_policy': 'Optional actual field only; missing/nonfinite is null, NOT zero force'}


def validate_fixture_window(snapshot, spec, require_velocity=True):
    """Recompute numeric checks from evidence, never trust a green flag alone."""
    failures = []
    if not snapshot or not snapshot.get('ready') or snapshot.get('clock_epoch') != 0:
        failures.append('missing/rejected/changed-epoch snapshot')
    now = snapshot.get('captured_sim', float('nan')) if snapshot else float('nan')
    values = snapshot.get('joints', {}) if snapshot else {}
    names = spec['arm'] + spec['fingers']
    stamps = []
    if not math.isfinite(now):
        failures.append('invalid snapshot clock')
    for name in names:
        v = values.get(name, {})
        p, t, received = v.get('position'), v.get('source_sim'), v.get('receipt_sim')
        if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in [p, t, received]):
            failures.append('missing/nonfinite measured position/time: '+name)
            continue
        stamps.append(t)
        if not -spec['future_tolerance_sim_s'] <= now-t <= spec['max_age_sim_s'] or received > now+1e-6:
            failures.append('stale/future or post-snapshot receipt: '+name)
        tolerance = spec['arm_tolerance'] if name in spec['arm'] else spec['finger_tolerance']
        if abs(p-spec['expected'][name]) >= tolerance:
            failures.append('initial pose outside unchanged limit: '+name)
        if require_velocity:
            velocity = v.get('velocity')
            # Both installed JTCs already declare stopped_velocity_tolerance=.2.
            if not isinstance(velocity, (int, float)) or not math.isfinite(velocity) or abs(velocity) > spec['stopped_velocity_limits'][name]:
                failures.append('missing/nonfinite or moving velocity: '+name)
    if len(stamps) != len(names) or max(stamps, default=0)-min(stamps, default=0) > spec['max_coherence_sim_s']:
        failures.append('missing/incoherent required joints')
    if snapshot and snapshot.get('configuration') != spec['configuration']:
        failures.append('required joint configuration mismatch')
    return {'passed': not failures, 'failures': failures}
