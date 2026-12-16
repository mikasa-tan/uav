import json
from types import SimpleNamespace as O
from unittest.mock import patch,Mock
from test_static_free_space import StaticNodeTests
for name,now,elapsed in [('eligible',10.011,.021),('stalled',10.,.021),('long_stall',10.,.201),('replacement',10.019,.021),('snapshot_lag',10.,.021)]:
 n,m,ros=StaticNodeTests().setup_node()
 n.frame='map';n.odom=None;n.estimator=Mock();n.issued=[(151,None,10.3),(152,None,10.4)]
 n.cancel_pub=Mock();n.next_id=153;n.event_pub=Mock()
 def sample(stamp):
  v=O(x=0.,y=0.,z=0.)
  return O(header=O(frame_id='map',stamp=O(to_sec=lambda:stamp)),pose=O(pose=O(position=v)),twist=O(twist=O(linear=v)))
 with patch.object(m.time,'monotonic',return_value=1.) as mono:
  n.odom_received(sample(10.010))
  if name=='replacement':
   mono.return_value=1.009;ros.Time.now.return_value.to_sec.return_value=10.009;n.odom_received(sample(10.020))
  mono.return_value=1+elapsed;ros.Time.now.return_value.to_sec.return_value=10.024 if name=='snapshot_lag' else now
  with n.lock:n.release_odometry(now)
  print(json.dumps(dict(synthetic=name,issued=len(n.issued),cancel=n.cancel_pub.publish.called,odom=n.odom is not None,events=[json.loads(call.args[0]) for call in n.event_pub.publish.call_args_list if 'revoke' in call.args[0]])))
