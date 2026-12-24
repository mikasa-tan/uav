"""Fixed-structure, bounded projection of a rolling reference onto the original C2/dynamics limits."""
import time

import numpy as np
import osqp
from scipy import sparse


class ReferenceProjector:
    def __init__(self):
        self.key = None
        self.knot_key = None
        self.matrix_pattern = None
        self.workspace = None

    def project(self, reference, d1, d2, max_speed, max_acc, deadline):
        began = time.perf_counter()
        if time.perf_counter() + .005 >= deadline:
            return None, {'status': 'no_projection_budget'}
        n = len(reference.points)
        knot_key = tuple(reference.u)
        key = len(reference.points)
        target = reference.points.ravel()
        low = np.r_[target[:9], np.full(len(d1) * 3, -max_speed), np.full(len(d2) * 3, -max_acc)]
        high = np.r_[target[:9], np.full(len(d1) * 3, max_speed), np.full(len(d2) * 3, max_acc)]
        setup_ms = 0.
        matrix_update_ms = 0.
        try:
            if self.knot_key != knot_key or self.key != key:
                p = sparse.csc_matrix(np.triu(2 * (np.eye(n * 3) + .01 * np.kron(d2.T @ d2, np.eye(3)))))
                a = sparse.vstack((sparse.eye(n * 3, format='csc')[:9],
                    sparse.csc_matrix(np.kron(d1, np.eye(3))),
                    sparse.csc_matrix(np.kron(d2, np.eye(3)))), format='csc')
                pattern = (tuple(p.indptr), tuple(p.indices), tuple(a.indptr), tuple(a.indices))
            else:
                pattern = self.matrix_pattern
            if self.key != key or pattern != self.matrix_pattern:
                workspace = osqp.OSQP()
                setup_began = time.perf_counter()
                workspace.setup(P=p, q=-2 * target, A=a, l=low, u=high, verbose=False,
                    eps_abs=1e-6, eps_rel=0., max_iter=4000, polishing=True,
                    time_limit=max(.001, min(.004, deadline - time.perf_counter() - .005)))
                setup_ms = (time.perf_counter() - setup_began) * 1000
                self.workspace, self.key = workspace, key
                self.matrix_pattern = pattern
                self.knot_key = knot_key
            else:
                update_began = time.perf_counter()
                if self.knot_key != knot_key:
                    self.workspace.update(Px=p.data, Ax=a.data, q=-2 * target, l=low, u=high)
                    self.knot_key = knot_key
                else:
                    self.workspace.update(q=-2 * target, l=low, u=high)
                matrix_update_ms = (time.perf_counter() - update_began) * 1000
                self.workspace.update_settings(time_limit=max(.001, min(.004, deadline - time.perf_counter() - .005)))
            if time.perf_counter() + .005 >= deadline:
                return None, {'status': 'no_projection_solve_budget', 'setup_ms': setup_ms}
            solved = self.workspace.solve(raise_error=False)
        except (ValueError, osqp.OSQPException) as error:
            self.workspace, self.key, self.knot_key, self.matrix_pattern = None, None, None, None
            return None, {'status': 'projection_solver_error', 'error': str(error)}
        info = {'status': solved.info.status, 'setup_ms': setup_ms, 'matrix_update_ms': matrix_update_ms,
                'solve_ms': float(getattr(solved.info, 'solve_time', 0.)) * 1000,
                'total_ms': (time.perf_counter() - began) * 1000}
        if (solved.info.status_val != 1 or solved.x is None or
                not np.isfinite(solved.x).all() or time.perf_counter() >= deadline):
            return None, info
        points = solved.x.reshape(n, 3)
        # Independent original-unit checks; OSQP status alone never authorizes a candidate.
        info['speed_bound'] = float(np.max(np.abs(d1 @ points)))
        info['acceleration_bound'] = float(np.max(np.abs(d2 @ points)))
        info['fixed_control_error'] = float(np.max(np.abs(points[:3] - reference.points[:3])))
        if (info['speed_bound'] > max_speed + 1e-5 or info['acceleration_bound'] > max_acc + 1e-5 or
                info['fixed_control_error'] > 1e-5):
            info['status'] = 'projection_original_unit_residual_failed'
            return None, info
        return points, info
