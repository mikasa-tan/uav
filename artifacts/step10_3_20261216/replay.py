from pathlib import Path
import json,sys
from unittest.mock import patch
from stage_G_static import audit
import sitl_report
d=Path(__file__).parent
b=Path(sys.argv[1])
run=b/'data'; fp=b/'data_fingerprint'
load=lambda p:json.loads(p.read_text())
a=d.parent/'step10_2_20261216'
old=load(b/'report.json');analysis=load(run/'stage_G_analysis.json')
scope=load(a/'acceptance.json');window=load(a/'window.json')['pva']
assert old['run_id']==scope['run_id']==b.name
analysis['static_audit']=audit(run,fp,analysis['scenario'],window['first_ns']/1e9,window['last_ns']/1e9,analysis['cycles'])
orig=sitl_report.evidence
def read(path,errors):
    return analysis if path==run/'stage_G_analysis.json' else orig(path,errors)
errors=[]
with patch.object(sitl_report,'evidence',side_effect=read):
    checks=sitl_report.assess(run,fp,'T2',errors)
r=dict(run_id=b.name,static_audit=analysis['static_audit'],checks=checks,errors=errors,
       historical_step8_waiver=scope['waiver_applied'],historical_infrastructure=old['infrastructure_status'],
       engineering='PASS' if all(checks.values()) else 'FAIL')
(d/'replay.json').write_text(json.dumps(r,indent=2)+'\n')
print(checks,errors)
assert not errors and r['engineering']=='FAIL' and not r['historical_step8_waiver']
assert all(checks[k] for k in ['t2_wall','t2_permit_maps','t2_curves','t2_truth_window'])
assert all(not checks[k] for k in ['t2_crossing','goal_stop','permits','uninterrupted'])
assert all(v==checks[k] for k,v in old['result']['checks'].items() if k in checks and not k.startswith('t2_'))
