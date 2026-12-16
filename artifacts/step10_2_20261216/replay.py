import json,sys,gzip,re,rosbag
from pathlib import Path
from stage_G_static import *
b=Path(sys.argv[1])
run=b/'data'
fp=b/'data_fingerprint'
scene=json.loads((fp/'scenario.json').read_text())
x=json.loads((run/'stage_G_analysis.json').read_text())
params=yaml.safe_load((run/'params_ego_shadow.yaml').read_text())['dynamic_candidate_refiner']
permits,curves={},{}
with rosbag.Bag(str(run/'scene.bag')) as bag:
    for topic,m,t in bag.read_messages(topics=[PREFIX+'trajectory',PREFIX+'execution_permit']):
        if topic.endswith('/trajectory'):
            assert m.traj_id not in curves
            curves[m.traj_id]=Spline(m.order,m.knots,[xyz(p) for p in m.pos_pts],m.start_time.to_sec(),m.traj_id)
        elif not m.revoked:
            assert m.candidate_id not in permits
            permits[m.candidate_id]=m
    r=replay_maps(bag,permits,curves,params,x['cycles'])
r['fixture']=list(fixture(fp,scene))
r['revision_by_candidate']={i:p.map_revision for i,p in permits.items()}
w=json.loads(Path(__file__).with_name('window.json').read_text())['pva']
with gzip.open(fp/'gazebo_contacts_valid.log.gz','rt') as stream:
    ts=[int(m[1])*10**9+int(m[2]) for m in re.finditer(r'^time \{\s+sec: (\d+)\s+nsec: (\d+)\s*\}\s*\n',stream.read(),re.M)]
ts=[t for t in ts if w['first_ns']<=t<=w['last_ns']]
r['contacts_exact_ms_sequence']=ts==list(range(w['first_ns'],w['last_ns']+1,1000000))
print(json.dumps(r,indent=2))
