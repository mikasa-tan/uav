"""Persistent spawn-context subprocess worker for GIL-free 3-axis S1 brake OSQP solving."""
import atexit
import multiprocessing
import os
import struct
import time
import weakref
import numpy as np

# Request: 15 float64s = 9 (state) + 6 (horizon, speed, acc, acc_z, jerk, budget_s)
_REQ_FMT = '15d'
_REQ_SIZE = struct.calcsize(_REQ_FMT)
# Header: int32 status_code, int32 m, int32 err_len, 4 doubles (worker_wall_ms, construct_ms, sum_osqp_run_ms, remaining_ms)
# + 3 axes * (int32 skipped, int32 mode_code, int32 osqp_status_code, int32 osqp_iter, 5 doubles: su_ms, rem_ms, sv_wall_ms, osqp_solve_ms, osqp_run_ms)
_HDR_FMT = '3i4d'
_AX_FMT = '4i5d'
_HDR_SIZE = struct.calcsize(_HDR_FMT)
_AX_SIZE = struct.calcsize(_AX_FMT)

_STATUS_NAMES = {
    0: 'ok',
    1: 'brake_solver_budget',
    2: 'tracking_brake:maximum iterations reached',
    3: 'tracking_brake:run time limit',
    4: 'tracking_brake:solved inaccurate',
    5: 'tracking_brake_original_unit_residual',
    6: 'tracking_brake:other',
}


def _worker_main(conn):
    os.environ.setdefault('OMP_NUM_THREADS', '1')
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    os.environ.setdefault('MKL_NUM_THREADS', '1')
    import osqp
    from dynamic_obstacle_sim.tracking_brake import structure

    workspaces = {}
    last_ok = {}
    buffers = {}

    def solve_one(state, horizon, speed, acc, acc_z, jerk, budget_s):
        t0 = time.monotonic()
        h = round(min(3.0, float(horizon)), 9)
        (knots, d, terminal, transfer, v, a, A, P, A_dense, base_mat,
         bv_mat, ba_mat, bnd_mat, q_mat, dx, dr, P_sc, A_sc, initial) = structure(h)
        m = transfer.shape[1]
        base_v = bv_mat @ state
        base_a = ba_mat @ state
        boundary_all = bnd_mat @ state
        q_all = q_mat @ state
        nv = base_v.shape[0]
        na = base_a.shape[0]
        n_rows = A_dense.shape[0]
        buf = buffers.get(n_rows)
        if buf is None:
            buf = (np.empty(n_rows, dtype=float), np.empty(n_rows, dtype=float))
            buffers[n_rows] = buf
        lower, upper = buf
        lower[2 + nv + na:] = -jerk
        upper[2 + nv + na:] = jerk
        deadline = t0 + max(0.0, float(budget_s))
        jerks = np.zeros((m, 3), dtype=float)
        ax_records = []
        sum_osqp_run_ms = 0.0
        construct_ms = (time.monotonic() - t0) * 1000.0
        err_code = 0
        err_msg = b''

        for axis in range(3):
            if abs(state[1, axis]) + abs(state[2, axis]) < 1e-12:
                ax_records.append((1, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0))
                continue
            lower[:2] = boundary_all[:, axis]
            upper[:2] = boundary_all[:, axis]
            lower[2:2 + nv] = -speed - base_v[:, axis]
            upper[2:2 + nv] = speed - base_v[:, axis]
            lower[2 + nv:2 + nv + na] = -(acc_z if axis==2 else acc) - base_a[:, axis]
            upper[2 + nv:2 + nv + na] = (acc_z if axis==2 else acc) - base_a[:, axis]
            q_sc = q_all[:, axis] * dx
            l_sc = lower * dr
            u_sc = upper * dr
            key = (h, axis)
            solver = workspaces.get(key)
            t_su = time.monotonic()
            if solver is None:
                mode_code = 0
                solver = osqp.OSQP()
                solver.setup(P=P_sc, q=q_sc, A=A_sc, l=l_sc, u=u_sc, verbose=False,
                             eps_abs=1e-7, eps_rel=1e-7, max_iter=4000, polishing=True)
                workspaces[key] = solver
            else:
                mode_code = 1
                solver.update(q=q_sc, l=l_sc, u=u_sc)
                if not last_ok.get(key, True) and hasattr(solver, 'warm_start'):
                    solver.warm_start(x=np.zeros(m), y=np.zeros(n_rows))
            su_ms = (time.monotonic() - t_su) * 1000.0
            remaining = deadline - time.monotonic()
            if remaining <= 0.001:
                ax_records.append((0, mode_code, 99, 0, su_ms, remaining * 1000.0, 0.0, 0.0, 0.0))
                err_code = 1
                err_msg = b'brake_solver_budget'
                break
            solver.update_settings(time_limit=remaining)
            t_sv = time.monotonic()
            answer = solver.solve(raise_error=False)
            sv_ms = (time.monotonic() - t_sv) * 1000.0
            info = answer.info
            osqp_solve_ms = float(getattr(info, 'solve_time', 0.0) or 0.0) * 1000.0
            osqp_run_ms = float(getattr(info, 'run_time', 0.0) or 0.0) * 1000.0
            osqp_iter = int(getattr(info, 'iter', 0) or 0)
            status_val = int(getattr(info, 'status_val', -99))
            sum_osqp_run_ms += osqp_run_ms
            ok = (status_val == 1 and answer.x is not None)
            last_ok[key] = ok
            ax_records.append((0, mode_code, status_val, osqp_iter, su_ms, remaining * 1000.0, sv_ms, osqp_solve_ms, osqp_run_ms))
            if not ok:
                st_str = str(getattr(info, 'status', 'unknown'))
                if 'maximum iterations' in st_str:
                    err_code = 2
                elif 'run time limit' in st_str:
                    err_code = 3
                elif 'inaccurate' in st_str:
                    err_code = 4
                else:
                    err_code = 6
                err_msg = ('tracking_brake:' + st_str).encode('utf-8')
                break
            j_orig = answer.x * dx
            if not np.isfinite(j_orig).all():
                err_code = 6
                err_msg = b'tracking_brake_nonfinite_solution'
                break
            residual = A_dense @ j_orig
            if np.any(residual < lower - 1e-5) or np.any(residual > upper + 1e-5):
                err_code = 5
                err_msg = b'tracking_brake_original_unit_residual'
                break
            jerks[:, axis] = j_orig

        while len(ax_records) < 3:
            ax_records.append((1, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0))
        rem_end_ms = (deadline - time.monotonic()) * 1000.0
        if err_code == 0 and rem_end_ms < 0.0:
            err_code = 1
            err_msg = b'brake_solver_budget'
        worker_wall_ms = (time.monotonic() - t0) * 1000.0
        hdr = struct.pack(_HDR_FMT, err_code, m, len(err_msg), worker_wall_ms, construct_ms, sum_osqp_run_ms, rem_end_ms)
        ax_bytes = b''.join(struct.pack(_AX_FMT, *rec) for rec in ax_records)
        return hdr + ax_bytes + err_msg + (jerks.tobytes() if err_code == 0 else b'')

    # Pre-warm structure(3.0) and all 3 OSQP workspaces before signalling RDY
    dummy_state = np.array([[0.0, 0.0, 1.2], [0.15, 0.02, -0.01], [-0.01, 0.005, 0.002]], dtype=float)
    solve_one(dummy_state, 3.0, 0.17, 0.17, 0.17, 0.17, 0.500)
    conn.send_bytes(b'RDY')

    while True:
        try:
            payload = conn.recv_bytes()
        except (EOFError, OSError):
            break
        if payload == b'STOP':
            break
        if len(payload) != _REQ_SIZE:
            continue
        vals = struct.unpack(_REQ_FMT, payload)
        state = np.asarray(vals[:9], dtype=float).reshape((3, 3))
        horizon, speed, acc, acc_z, jerk, budget_s = vals[9:]
        resp = solve_one(state, horizon, speed, acc, acc_z, jerk, budget_s)
        conn.send_bytes(resp)


def _cleanup_proc(proc, conn):
    try:
        if conn is not None:
            try:
                conn.send_bytes(b'STOP')
            except Exception:
                pass
            try:
                conn.close()
            except Exception:
                pass
    finally:
        if proc is not None and proc.is_alive():
            proc.join(timeout=0.5)
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=0.5)
            if proc.is_alive():
                proc.kill()
                proc.join(timeout=0.2)


class SubprocessBrakeClient:
    """Persistent spawn-context subprocess client for 3-axis S1 brake solving."""

    def __init__(self):
        self._ctx = multiprocessing.get_context('spawn')
        self._proc = None
        self._conn = None
        self._finalizer = None
        self.startup_ms = None
        self.restarts = 0
        self.start()

    def start(self):
        self.shutdown()
        t0 = time.monotonic()
        parent_conn, child_conn = self._ctx.Pipe(duplex=True)
        proc = self._ctx.Process(target=_worker_main, args=(child_conn,), daemon=True, name='brake_osqp_worker')
        proc.start()
        child_conn.close()
        if not parent_conn.poll(15.0):
            _cleanup_proc(proc, parent_conn)
            raise RuntimeError('brake_worker_startup_timeout')
        ready = parent_conn.recv_bytes()
        if ready != b'RDY':
            _cleanup_proc(proc, parent_conn)
            raise RuntimeError('brake_worker_bad_ready')
        self._proc = proc
        self._conn = parent_conn
        self._finalizer = weakref.finalize(self, _cleanup_proc, proc, parent_conn)
        self.startup_ms = (time.monotonic() - t0) * 1000.0

    def shutdown(self):
        if self._finalizer is not None:
            self._finalizer()
            self._finalizer = None
        self._proc = None
        self._conn = None

    def solve(self, state, horizon, speed, acc, jerk, deadline_mono, acc_z=None):
        if self._proc is None or not self._proc.is_alive():
            self.restarts += 1
            self.start()
        rem = deadline_mono - time.monotonic()
        if rem <= 0.001:
            raise ValueError('brake_solver_budget')
        t_ipc0 = time.monotonic()
        req = struct.pack(_REQ_FMT, *np.asarray(state, dtype=float).ravel(),
                          float(horizon), float(speed), float(acc), float(acc_z or acc), float(jerk), float(rem))
        try:
            self._conn.send_bytes(req)
            wait_s = max(0.0005, deadline_mono - time.monotonic())
            if not self._conn.poll(wait_s):
                # Restart worker on timeout so pipe stays synchronized
                self.restarts += 1
                self.start()
                raise ValueError('brake_solver_budget')
            resp = self._conn.recv_bytes()
        except (EOFError, BrokenPipeError, OSError):
            self.restarts += 1
            self.start()
            raise ValueError('brake_worker_disconnected')
        total_ipc_ms = (time.monotonic() - t_ipc0) * 1000.0

        err_code, m, err_len, worker_wall_ms, construct_ms, sum_osqp_run_ms, rem_end_ms = struct.unpack_from(_HDR_FMT, resp, 0)
        offset = _HDR_SIZE
        axes_diag = []
        for ax in range(3):
            skipped, mode_code, status_val, osqp_iter, su_ms, rem_ms, sv_ms, osqp_solve_ms, osqp_run_ms = struct.unpack_from(_AX_FMT, resp, offset)
            offset += _AX_SIZE
            if skipped:
                axes_diag.append(dict(axis=ax, skipped=True))
            else:
                st_str = 'solved' if status_val == 1 else ('budget_pre_check' if status_val == 99 else f'status_{status_val}')
                axes_diag.append(dict(
                    axis=ax, skipped=False, mode='setup' if mode_code == 0 else 'update',
                    setup_update_ms=su_ms, remaining_ms=rem_ms, solve_wall_ms=sv_ms,
                    osqp_solve_ms=osqp_solve_ms, osqp_run_ms=osqp_run_ms,
                    osqp_iter=osqp_iter, osqp_status=st_str,
                ))
        err_msg = resp[offset:offset + err_len].decode('utf-8') if err_len else ''
        offset += err_len
        ipc_roundtrip_ms = max(0.0, total_ipc_ms - worker_wall_ms)
        diag = dict(
            construct_ms=construct_ms,
            axes=axes_diag,
            remaining_ms=rem_end_ms,
            worker_wall_ms=worker_wall_ms,
            ipc_roundtrip_ms=ipc_roundtrip_ms,
            sum_osqp_run_ms=sum_osqp_run_ms,
            worker_overhead_ms=max(0.0, worker_wall_ms - sum_osqp_run_ms),
            subprocess=True,
        )
        if err_code != 0:
            raise ValueError(err_msg or _STATUS_NAMES.get(err_code, 'tracking_brake:error'), diag)
        jerks = np.frombuffer(resp[offset:], dtype=float).reshape((m, 3)).copy()
        return jerks, diag
