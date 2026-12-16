from pathlib import Path
import sys,rosbag,gzip,re,json
from genpy import Time
import numpy as np
b=Path(sys.argv[1])
fp=b/'data_fingerprint'
times={}
def bounds(seq):
    x=np.asarray(seq,dtype=np.int64)
    mid=x[(x>=lo)&(x<=hi)]
    return dict(count=len(x),first_ns=int(x[0]),last_ns=int(x[-1]),count_in_window=len(mid),
        max_gap_ns=int(np.diff(mid).max()) if len(mid)>1 else None,
        brackets=bool(x[0]<=lo<hi<=x[-1]),backsteps=int((np.diff(x)<0).sum()))
with rosbag.Bag(str(b/'data/scene.bag')) as bag:
    outputs=[m.header.stamp.to_nsec() for _,m,t in bag.read_messages(topics=['/mavros/setpoint_raw/local']) if m.type_mask==2048]
    lo,hi=min(outputs),max(outputs)
    times['pva']=bounds(outputs)
    for c in bag._get_connections(topics=['/gazebo/model_states','/gazebo/link_states','/clock']):
        stamps=[e.time.to_nsec() for e in bag._get_entries([c])]
        times[c.topic]=bounds(stamps)
    poses=[]
    for topic,m,t in bag.read_messages(topics=['/gazebo/model_states']):
        if lo<=t.to_nsec()<=hi:
            pos=m.pose[m.name.index('iris')].position
            w=m.pose[m.name.index('stage_G_static_wall')].position
            poses.append([t.to_sec(),pos.x,pos.y,pos.z,pos.x-w.x,pos.y-w.y,pos.z-w.z])
    poses=np.array(poses)
    times['crossing']={'start':poses[0].tolist(),'end':poses[-1].tolist(),'closest_plane':poses[np.argmin(abs(poses[:,4]))].tolist(),'max_x':float(max(poses[:,1]))}
    link=json.loads((fp/'frame_alignment.json').read_text())['link_name']
    for k,v in [('first',lo),('last',hi)]:
        samples={}
        for topic,m,t in bag.read_messages(topics=['/gazebo/model_states','/gazebo/link_states'],start_time=Time.from_sec(v/1e9-.03),end_time=Time.from_sec(v/1e9+.03)):
            entities=['iris','stage_G_static_wall'] if topic.endswith('model_states') else [link,'stage_G_static_wall::body']
            for name in entities:
                p=m.pose[m.name.index(name)].position
                samples.setdefault(name,[]).append([t.to_nsec(),p.x,p.y,p.z])
        times[k]= {name:[rows[0],rows[-1]] for name,rows in samples.items()}
with gzip.open(fp/'gazebo_contacts_valid.log.gz','rt') as stream:
    data=stream.read()
times['contacts']=bounds([int(m[1])*10**9+int(m[2]) for m in re.finditer(r'^time \{\s+sec: (\d+)\s+nsec: (\d+)\s*\}\s*\n',data,re.M)])
print(json.dumps(times,indent=2))
