"""Orderly Stage G shutdown. No arming service is used here."""
import signal
import time
import traceback

from sitl_ulog import write


def confirm_ground(next_ground, next_state, deadline, evidence):
    # Observe fresh messages after AUTO.LAND. Recheck ground after disarm.
    while time.monotonic() < deadline:
        evidence['landed'] = next_ground(deadline)
        if not evidence['landed']:
            continue
        state = next_state(deadline)
        if state.connected and not state.armed and next_ground(deadline):
            evidence.update(disarmed=True, confirmed_monotonic=time.monotonic())
            return
    raise TimeoutError('landed and connected disarmed state not confirmed')


def finish(fp, children, land, disable_follow, ground, state, restore, deadline):
    evidence = dict(explicit_post_capture_landing=False, landed=False, disarmed=False, errors=[])
    def error(stage):
        evidence['errors'].append(dict(stage=stage, traceback=traceback.format_exc()))
        traceback.print_exc()

    try:
        evidence['explicit_post_capture_landing'] = land()
    except Exception:
        error('AUTO.LAND')
    try:
        if disable_follow() is False:
            raise RuntimeError('disable follow rejected')
    except Exception:
        error('follow')
    try:
        confirm_ground(ground, state, min(deadline,time.monotonic()+40), evidence)
    except Exception:
        error('ground/disarm')
    write(fp/'shutdown.json', evidence)
    if evidence['disarmed']:
        try:
            rollback = restore()
            write(fp/'parameter_rollback.json', rollback)
            print('PARAMETER_RESTORED',rollback['restored'],flush=True)
        except Exception:
            error('rollback')
    evidence['children'] = {}
    for name,p in zip(('capture','generator','tf'),children):
        if p is None:
            continue
        entry = evidence['children'][name] = dict(returncode=None)
        try:
            entry['stop_requested'] = p.poll() is None
            if entry['stop_requested']:
                p.send_signal(signal.SIGINT)
                entry['returncode'] = p.wait(timeout=max(0,min(5,deadline-time.monotonic())))
            else:
                entry['returncode'] = p.returncode
            if name == 'capture':
                ok = not entry['stop_requested'] and entry['returncode'] == 0
            else:
                ok = entry['stop_requested'] and entry['returncode'] in (0,-signal.SIGINT,130)
            if not ok:
                raise RuntimeError(f'unexpected {name} exit: {entry}')
        except Exception:
            error(name)
    write(fp/'shutdown.json', evidence)
    return evidence
