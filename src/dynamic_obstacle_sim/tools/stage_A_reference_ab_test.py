#!/usr/bin/env python3
"""Exact-map offline old/new reference comparison; never publishes a flight command."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import time

import numpy as np
import rosbag

from dynamic_obstacle_sim.candidate_refiner import Refiner, basis, derivative_matrix, span_matrices
from dynamic_obstacle_sim.collision_monitor import Spline, assess
from dynamic_obstacle_sim.prediction_geometry import cover_execution
from dynamic_obstacle_sim.static_free_space import FreeGrid


def curve(value):
    return Spline(value['order'], value['knots'], value['points'], value['start'], value['id']) if value else None


def percentile(values, q):
    if not values:
        return None
    s = sorted(values)
    pos = (len(s) - 1) * q
    lo = int(pos)
    return s[lo] + (s[min(lo + 1, len(s) - 1)] - s[lo]) * (pos - lo)


def summary(values):
    return {key: percentile(values, q) for key, q in [('p50', .5), ('p95', .95), ('p99', .99), ('max', 1.)]}


def independently_check(result, grid, data):
    candidate = result.get('candidate')
    if candidate is None:
        return {'accepted': False, 'unsafe_accept': False}
    static_ok, static_reason = grid.verify(span_matrices(candidate), candidate.points)
    prediction = cover_execution(data['prediction'], candidate.end)
    settings = data.get('settings') or {}
    radius = float(settings.get('radius', .4))
    margin = float(settings.get('margin', .1))
    max_age = float(settings.get('max_age', .2))
    max_speed = float(settings.get('max_speed', 1.))
    max_acc = float(settings.get('max_acc', 1.))
    dynamic = assess(candidate, prediction, data['evaluation_time'], radius, True, margin=margin,
        horizon=candidate.end - candidate.start, check_start=candidate.start,
        step=.01, max_age=max_age, planning_frame=grid.frame)
    speed = float(np.abs(derivative_matrix(candidate, 1) @ candidate.points).max())
    acceleration = float(np.abs(derivative_matrix(candidate, 2) @ candidate.points).max())
    boundary = np.array([basis(candidate)(candidate.u[3], k) @ candidate.points for k in range(3)])
    c2_error = float(np.abs(boundary - np.asarray(data['state'])).max())
    unsafe = not (static_ok and dynamic['status'] == 'NOMINAL_CLEAR' and dynamic['full_window']
                  and speed <= max_speed + 1e-5 and acceleration <= max_acc + 1e-5 and c2_error <= 1e-5)
    return {'accepted': True, 'unsafe_accept': unsafe, 'static_ok': bool(static_ok),
            'static_reason': static_reason, 'dynamic_status': dynamic['status'],
            'dynamic_full_window': bool(dynamic['full_window']), 'speed': speed,
            'acceleration': acceleration, 'c2_error': c2_error,
            'progress_m': float(np.linalg.norm(candidate.evaluate(candidate.end)-candidate.evaluate(candidate.start)))}


def run(bag_path, output_dir, repeats):
    output_dir.mkdir(parents=True, exist_ok=True)
    maps = {}
    details = []
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, message, _ in bag.read_messages(topics=[
                '/ego_shadow/collision_snapshot', '/ego_shadow/dynamic_candidate_refiner/solve_details']):
            if topic.endswith('collision_snapshot') and message.valid and len(message.collision) == math.prod(message.shape) > 0:
                maps[(message.map_id, int(message.revision))] = message
            elif topic.endswith('solve_details'):
                data = json.loads(message.data)
                if data.get('source') and data.get('state') and data.get('goal') is not None:
                    details.append(data)
    rows = []
    if not maps:
        report = {'status': 'NOT_RECORDED', 'reason': 'bag_has_no_full_collision_snapshot',
                  'valid_maps': 0, 'input_cycles': len(details), 'results': []}
        (output_dir / 'stage_A_metrics.json').write_text(json.dumps(report, indent=2))
        return report
    for repeat in range(repeats):
        solvers = {}
        for data in details:
            key = (data.get('map_id'), data.get('map_revision'))
            message = maps.get(key)
            if (message is None or data.get('map_stamp') is None or
                    abs(message.header.stamp.to_sec()-data['map_stamp']) > 1e-6 or
                    message.scene_session != data.get('map_scene_session')):
                rows.append({'repeat': repeat, 'release_sequence': data.get('release_sequence'),
                             'map_id': key[0], 'map_revision': key[1], 'status': 'NOT_RECORDED',
                             'reason': 'exact_solve_map_missing_or_stamp_mismatch'})
                continue
            settings = data.get('settings') or {}
            try:
                grid = FreeGrid(message, settings.get('radius', .4), settings.get('static_margin', .1),
                                planning_frame=settings.get('frame', 'map'))
            except ValueError as error:
                rows.append({'repeat': repeat, 'release_sequence': data.get('release_sequence'),
                             'status': 'FAIL', 'reason': 'map_contract:' + str(error)})
                continue
            for variant, enabled in [('old', False), ('A1', True)]:
                if variant not in solvers:
                    solvers[variant] = Refiner(robot_radius=settings.get('radius', .4),
                        margin=settings.get('margin', .1), max_speed=settings.get('max_speed', 1.),
                        max_acc=settings.get('max_acc', 1.), max_displacement=settings.get('displacement', 2.),
                        lead=settings.get('lead', .1), horizon=settings.get('horizon', 3.),
                        max_age=settings.get('max_age', .2), budget=settings.get('budget', .075),
                        require_static=True, static_margin=settings.get('static_margin', .1),
                        max_map_age=settings.get('max_map_age', 1.), planning_frame=settings.get('frame', 'map'),
                        feasible_reference=enabled)
                solver = solvers[variant]
                start_wall = time.perf_counter()
                result = solver.refine(curve(data['source']), data['prediction'], data['evaluation_time'], True,
                    grid, state=data['state'], goal=data['goal'], previous=curve(data.get('previous')),
                    start_time=(data.get('reference') or {}).get('start'))
                elapsed = (time.perf_counter() - start_wall) * 1000
                independent = independently_check(result, grid, data)
                rows.append(dict(repeat=repeat, release_sequence=data.get('release_sequence'), variant=variant,
                    map_id=key[0], map_revision=key[1], status=result['status'], reason=result['reason'],
                    processing_ms=result.get('processing_ms'), full_refine_wall_ms=elapsed,
                    projection=result.get('reference_projection'), **independent))
    grouped = {}
    for variant in ('old', 'A1'):
        subset = [r for r in rows if r.get('variant') == variant]
        grouped[variant] = {'samples': len(subset), 'accepted': sum(r.get('accepted', False) for r in subset),
            'unsafe_accept': sum(r.get('unsafe_accept', False) for r in subset),
            'fast_projected': sum(r.get('reason') == 'projected_reference_passes_full_checks' for r in subset),
            'full_refine_wall_ms': summary([r['full_refine_wall_ms'] for r in subset]),
            'projection_total_ms': summary([r['projection']['total_ms'] for r in subset
                if isinstance(r.get('projection'), dict) and r['projection'].get('total_ms') is not None])}
    report = {'status': 'MEASURED_OFFLINE_REQUIRES_REVIEW', 'bag': str(bag_path),
              'valid_maps': len(maps), 'input_cycles': len(details), 'repeats': repeats,
              'unmatched_or_invalid': sum(r.get('status') in ('NOT_RECORDED', 'FAIL') for r in rows),
              'scope': 'Refiner only; excludes backup preparation, submission, ACK, executor and PX4',
              'variants': grouped, 'results': rows}
    (output_dir / 'stage_A_metrics.json').write_text(json.dumps(report, indent=2, default=str))
    with (output_dir / 'stage_A_ablation.csv').open('w', newline='') as file:
        fields = ['repeat', 'release_sequence', 'variant', 'map_id', 'map_revision', 'status', 'reason',
                  'processing_ms', 'full_refine_wall_ms', 'accepted', 'unsafe_accept', 'static_ok',
                  'dynamic_status', 'speed', 'acceleration', 'c2_error', 'progress_m']
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, 'NOT_RECORDED') for key in fields})
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('output_dir')
    parser.add_argument('--repeats', type=int, default=3)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error('repeats must be >=1')
    result = run(Path(args.bag), Path(args.output_dir), args.repeats)
    print(json.dumps({key: result.get(key) for key in ('status', 'reason', 'valid_maps', 'input_cycles', 'unmatched_or_invalid')}))
    return 0 if result['status'] == 'MEASURED_OFFLINE_REQUIRES_REVIEW' and not result['unmatched_or_invalid'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
