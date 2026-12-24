"""Stage G PX4 full-log evidence. The raw file is never moved or repaired."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import time
import traceback

STREAMS = ('trajectory_setpoint', 'vehicle_local_position_setpoint', 'vehicle_local_position',
           'vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_rates_setpoint',
           'actuator_controls_0', 'actuator_outputs', 'vehicle_attitude_groundtruth',
           'vehicle_local_position_groundtruth')


def counts(streams):
    return {name: len(streams.get(name, {}).get('timestamp', [])) for name in STREAMS}


def complete(values):
    return all(type(values.get(k)) is int and values[k] > 0 for k in STREAMS)


def write(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, indent=2, allow_nan=False))
    tmp.replace(path)


def fingerprint(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda: f.read(1048576), b''):
            h.update(chunk)
    return h.hexdigest()


def closure(log):
    # SDLOG_MISSION=0. Reject ambiguous opens or close records.
    lines = log.read_text(errors='replace').split('Opened full log file:')
    if len(lines) != 2:
        return None, None
    path = re.match(r'\s*\./log/(\d{4}-\d\d-\d\d/\d\d_\d\d_\d\d\.ulg)\s', lines[1])
    closed = re.findall(r'closed logfile, bytes written:\s*(\d+)\s', lines[1])
    return (path[1] if path else None, int(closed[0]) if len(closed)==1 else None)


def wait_closed(log, deadline):
    while time.monotonic() < deadline:
        name, size = closure(log)
        if name and size:
            return True
        time.sleep(.1)
    return False


def collect(run, fp, home):
    evidence = dict(exists=False, parsed=False, streams_ok=False, closed=False, archived=False,
                    launch=str(fp/'launch.log'), required=list(STREAMS))
    try:
        name, size = closure(fp/'launch.log')
        if not name:
            raise ValueError('missing or ambiguous PX4 full log path')
        src = home/'log'/name
        if src.resolve() != src.absolute():
            raise ValueError('unexpected log symlink')
        evidence.update(source=str(src), reported_bytes=size)
        stat = src.stat()
        evidence.update(exists=True, bytes=stat.st_size, closed=bool(size and size==stat.st_size),
                        sha256=fingerprint(src))
        from pyulog import ULog
        u = ULog(str(src))
        values = counts({d.name:d.data for d in u.data_list if d.multi_id==0})
        evidence.update(parsed=True, corruption=bool(u.file_corruption), dropouts=len(u.dropouts),
                        streams=values, streams_ok=complete(values))
        if u.file_corruption or u.dropouts or not complete(values):
            raise ValueError('corrupt, dropped or missing required ULog data')
        if not evidence['closed'] or u.initial_parameters.get('SDLOG_MISSION') != 0:
            raise ValueError('full log closure not verified')
        dst = run/'px4.ulg'
        temp = run/'px4.ulg.part'
        with src.open('rb') as raw, temp.open('xb') as out:
            shutil.copyfileobj(raw, out)
        if (fingerprint(temp)!=evidence['sha256'] or src.stat().st_mtime_ns!=stat.st_mtime_ns
                or fingerprint(src)!=evidence['sha256'] or closure(fp/'launch.log')!=(name,size)):
            raise ValueError('ULog changed during verification')
        os.link(temp, dst)  # exclusive publication, never overwrite an existing archive
        temp.unlink()
        (run/'px4_sha256.txt').write_text(evidence['sha256']+'  '+str(dst)+'\n')
        evidence.update(archived=True, destination=str(dst))
    except Exception as exc:
        evidence.update(error=type(exc).__name__, traceback=traceback.format_exc())
    write(run/'ulog_archive.json', evidence)
    return evidence


if __name__ == '__main__':
    proof = collect(Path(sys.argv[1]), Path(sys.argv[2]), Path(os.environ.get('ROS_HOME',Path.home()/'.ros')))
    print(json.dumps(proof))
    sys.exit(0 if proof['archived'] else 2)
