"""Shared V6 retirement protocol. History is not an active collision obstacle."""
import numpy as np


def retirements(message, seconds):
    names=('retired_risk_ids','retired_risk_stamps','retired_risk_reasons','retired_risk_sequences')
    arrays=[list(getattr(message,n,())) for n in names]
    if len({len(a) for a in arrays})!=1 or len(arrays[0])>4096:
        raise ValueError('invalid_retirement_arrays')
    result={}
    for oid,stamp,reason,seq in zip(*arrays):
        stamp=seconds(stamp)
        if oid<=0 or oid in result or not np.isfinite(stamp) or stamp<=0 or seq<=0 or reason not in ('expired_3s','out_of_local_range'):
            raise ValueError('invalid_risk_retirement')
        result[int(oid)]=dict(stamp=stamp,reason=reason,sequence=int(seq))
    return result


def write_retirements(message, records, time_from_sec):
    records=sorted(records.items())
    message.retired_risk_ids=[oid for oid,r in records]
    message.retired_risk_stamps=[time_from_sec(r['stamp']) for oid,r in records]
    message.retired_risk_reasons=[r['reason'] for oid,r in records]
    message.retired_risk_sequences=[r['sequence'] for oid,r in records]


def legal_retired_ids(prediction):
    records=prediction.get('retirements',{})
    ids=set()
    for oid,r in records.items():
        if (r['reason'] not in ('expired_3s','out_of_local_range') or
                not 0<r['stamp']<=prediction['stamp']+1e-9 or
                not 0<r['sequence']<=prediction['scene_sequence']):
            raise ValueError('invalid_retirement_provenance')
        ids.add(int(oid))
    if ids & {o['id'] for o in prediction['obstacles']}:
        raise ValueError('active_and_retired_risk')
    return ids


def outside_local_influence(position, velocity, size_cap, region, horizon=3., padding=.5):
    """Swept box disjointness, including its edge and every intermediate time."""
    lo,hi=map(np.asarray,region)
    end=position+velocity*horizon
    lower=np.minimum(position,end)-size_cap/2-padding
    upper=np.maximum(position,end)+size_cap/2+padding
    return bool(np.any(position<lo) or np.any(position>hi)) and bool(np.any(upper<lo) or np.any(lower>hi))
