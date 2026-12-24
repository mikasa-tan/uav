#!/usr/bin/env python3
"""Combine exact-map offline A/B, old run02 reproduction and live shadow diagnostics."""
import argparse
from collections import Counter
import json
from pathlib import Path

import rosbag


def quantiles(values):
    values = sorted(float(x) for x in values if x is not None)
    if not values:
        return {'p50': 'NOT_RECORDED', 'p95': 'NOT_RECORDED', 'p99': 'NOT_RECORDED', 'max': 'NOT_RECORDED'}
    def at(q):
        pos = (len(values) - 1) * q
        lo = int(pos)
        return values[lo] + (values[min(lo + 1, len(values) - 1)] - values[lo]) * (pos - lo)
    return {'p50': at(.5), 'p95': at(.95), 'p99': at(.99), 'max': values[-1]}


def pick(rows, key):
    return quantiles(row.get(key) for row in rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True)
    parser.add_argument('--ab', required=True)
    parser.add_argument('--run02-baseline', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--live-code-label', default='NOT_RECORDED')
    parser.add_argument('--offline-code-label', default='NOT_RECORDED')
    args = parser.parse_args()
    ab = json.loads(Path(args.ab).read_text())
    baseline = json.loads(Path(args.run02_baseline).read_text())
    live = []
    with rosbag.Bag(args.bag) as bag:
        for _, msg, _ in bag.read_messages(topics=['/ego_shadow/dynamic_candidate_refiner/solve_details']):
            row = json.loads(msg.data)
            if row.get('source') and row.get('state'):
                live.append(row)
    variants = {}
    for variant in ('old', 'A1'):
        rows = [r for r in ab['results'] if r.get('variant') == variant]
        safe = [r for r in rows if r.get('accepted')]
        fast = [r for r in rows if r.get('reason') == 'projected_reference_passes_full_checks']
        projection = [r['projection'] for r in rows if isinstance(r.get('projection'), dict)]
        variants[variant] = {
            'sample_runs': len(rows), 'unique_input_cycles': len(set(r.get('release_sequence') for r in rows)),
            'status_counts': dict(Counter(r.get('status') for r in rows)),
            'reason_counts': dict(Counter(r.get('reason') for r in rows)),
            'safe_accepted_count': len(safe),
            'unsafe_accepted_count': sum(bool(r.get('unsafe_accept')) for r in rows),
            'static_continuous_verified_count': sum(bool(r.get('static_ok')) for r in safe),
            'dynamic_continuous_clear_count': sum(r.get('dynamic_status') == 'NOMINAL_CLEAR' for r in safe),
            'fast_projected_count': len(fast),
            'full_refiner_wall_ms': pick(rows, 'full_refine_wall_ms'),
            'fast_projected_full_refiner_wall_ms': pick(fast, 'full_refine_wall_ms'),
            'accepted_speed_bound_mps': pick(safe, 'speed'),
            'accepted_acceleration_bound_mps2': pick(safe, 'acceleration'),
            'accepted_c2_error': pick(safe, 'c2_error'),
            'accepted_progress_m': pick(safe, 'progress_m'),
            'projection_total_ms': quantiles(p.get('total_ms') for p in projection),
            'projection_setup_ms': quantiles(p.get('setup_ms') for p in projection),
            'projection_update_ms': quantiles(p.get('matrix_update_ms') for p in projection),
            'projection_solve_ms': quantiles(p.get('solve_ms') for p in projection),
            'projection_status_counts': dict(Counter(p.get('status') for p in projection)),
        }
    result = {
        'status': 'PARTIAL_A_ACCEPTANCE',
        'run02_old_reference': {
            'input_cycles': len(baseline),
            'acceleration_over_1_count': sum(x['recomputed_max_axis_acceleration'] > 1. for x in baseline),
            'acceleration_bound_mps2': quantiles(x['recomputed_max_axis_acceleration'] for x in baseline),
            'static_safety': 'NOT_RECORDED',
        },
        'new_shadow_capture': {
            'bag': args.bag, 'source_state_cycles': len(live),
            'code_label': args.live_code_label,
            'statuses': dict(Counter(x.get('status') for x in live)),
            'reasons': dict(Counter(x.get('reason') for x in live)),
            'processing_ms': pick(live, 'processing_ms'),
            'backup_preparation_ms': pick(live, 'backup_preparation_ms'),
            'solver_processing_ms': pick(live, 'solver_processing_ms'),
            'source_maintenance_ms': pick(live, 'source_maintenance_ms'),
            'projection_total_ms': quantiles((x.get('reference_projection') or {}).get('total_ms') for x in live),
            'execution_enabled': False,
            'goal_reached': 'NOT_RUN', 'permit_continuity': 'NOT_RUN',
            'release_to_commit_ms': 'NOT_RECORDED',
        },
        'offline_same_input': {
            'bag': ab['bag'], 'input_cycles': ab['input_cycles'], 'repeats': ab['repeats'],
            'code_label': args.offline_code_label,
            'exact_map_mismatches': ab['unmatched_or_invalid'], 'variants': variants,
            'scope': ab['scope'],
        },
    }
    Path(args.output).write_text(json.dumps(result, indent=2, allow_nan=False))
    print(json.dumps({'status': result['status'], 'cycles': len(live), 'A1': variants['A1']['status_counts']}))


if __name__ == '__main__':
    main()
