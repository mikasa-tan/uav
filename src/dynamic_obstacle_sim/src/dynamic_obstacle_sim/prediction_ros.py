"""Shared ROS prediction messages and markers for truth and visual trackers."""
import rospy
from dynamic_obstacle_sim.risk_lifecycle import write_retirements
from geometry_msgs.msg import Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from dynamic_obstacle_sim.msg import PredictedObstacle, ObstaclePredictionArray


def prediction_message(result, frame):
    out = ObstaclePredictionArray()
    out.header.frame_id = frame
    out.header.stamp = rospy.Time.from_sec(result['query_time'])
    out.episode, out.seed = result['session'] or (0, 0)
    out.sample_index = result['index'] or 0
    out.valid, out.status = result['valid'], result['status']
    out.scene_session = result.get('scene_session', '')
    out.scene_sequence = result.get('scene_sequence', 0)
    out.separation_version = result.get('separation_version', 0)
    out.resolved_risk_ids = result.get('resolved_risk_ids', [])
    out.prediction_version = result.get('prediction_version',3) if out.separation_version==6 else 2
    write_retirements(out,result.get("retirements",{}),rospy.Time.from_sec)
    out.time_offsets = [rospy.Duration.from_sec(float(t)) for t in result['offsets']]
    for p in result['obstacles']:
        o = PredictedObstacle()
        o.id, o.model_name, o.radius = p['id'], p['model_name'], p['radius']
        o.tracking_state = p.get('tracking_state','observed')
        o.bounded_risk = p.get('bounded_risk',False)
        o.risk_speed_bound = p.get('risk_speed_bound',0.)
        o.measured_size = Vector3(*map(float,p.get('measured_size',p['size'])))
        o.state_stamp = rospy.Time.from_sec(p.get('state_time', p['observation_time']))
        o.observation_stamp = rospy.Time.from_sec(p['observation_time'])
        o.history_count = p['history_count']
        o.history_span = rospy.Duration.from_sec(float(p['history_span']))
        o.position_at_observation = Point(*map(float, p['position']))
        o.velocity = Vector3(*map(float, p['velocity']))
        o.size = Vector3(*map(float, p['size']))
        o.size_cap = Vector3(*map(float,p.get("size_cap",p["size"])))
        o.sizes = [Vector3(*map(float,s)) for s in p.get('sizes',[p['size']]*len(p['positions']))]
        o.size_rate = Vector3(*map(float,p.get('size_rate',[0.,0.,0.])))
        o.positions = [Point(*map(float, xyz)) for xyz in p['positions']]
        out.obstacles.append(o)
    return out


def prediction_markers(message):
    clear = Marker()
    clear.action = Marker.DELETEALL
    markers = [clear]
    for obstacle in message.obstacles:
        for kind in (Marker.LINE_STRIP,):
            m = Marker()
            m.header = message.header
            m.ns, m.id = 'cv/'+str(obstacle.id), kind
            m.type, m.action = kind, Marker.ADD
            m.pose.orientation.w = 1.
            m.scale.x = .025 if kind == Marker.LINE_STRIP else .07
            m.scale.y = m.scale.z = .07
            if kind == Marker.CUBE_LIST:
                m.scale = obstacle.size
                m.color.a = .15
            m.color.r, m.color.g, m.color.b, m.color.a = .2, 1., .3, .15 if kind == Marker.CUBE_LIST else .9
            m.points = obstacle.positions
            m.lifetime = rospy.Duration(.3)
            markers.append(m)
        for index in sorted(set(list(range(0,len(obstacle.positions),5))+[len(obstacle.positions)-1])):
            if index<0: continue
            m=Marker();m.header=message.header;m.ns='risk_boxes/'+str(obstacle.id);m.id=index
            m.type=Marker.CUBE;m.action=Marker.ADD;m.pose.orientation.w=1.
            m.pose.position=obstacle.positions[index]
            m.scale=obstacle.sizes[index]
            m.color.r,m.color.g,m.color.b,m.color.a=.2,1.,.3,.15
            m.lifetime=rospy.Duration(.3);markers.append(m)
    return MarkerArray(markers=markers)


