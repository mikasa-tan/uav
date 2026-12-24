"""Timestamped world-frame tracking for C++ depth detections, without object truth.

depth_objects remains the offline v3 baseline; the v4 launch uses onboard_detector.
shortcut: inseparable touching objects remain pending until observations separate them.
"""
from collections import deque
from dynamic_obstacle_sim.risk_lifecycle import outside_local_influence
import uuid
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.optimize import linear_sum_assignment


def depth_objects(depth, rotation, translation, intrinsics, stride=2, floor_z=.15, max_height=2.5):
    """Labels refer to actual depth endpoints, never to all points inside a box."""
    depth = np.asarray(depth, dtype=float)
    rotation, translation = np.asarray(rotation), np.asarray(translation)
    fx, fy, cx, cy = intrinsics
    if (depth.ndim != 2 or depth.size > 1280*720 or min(depth.shape) < 10
            or rotation.shape != (3,3) or translation.shape != (3,)
            or not np.isfinite(rotation).all() or not np.isfinite(translation).all()
            or not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-5)
            or abs(np.linalg.det(rotation)-1) > 1e-5
            or not np.isfinite(intrinsics).all() or min(fx,fy) <= 0):
        raise ValueError('invalid_visual_calibration')
    v, u = np.indices(depth.shape)
    valid = np.isfinite(depth) & (depth >= .2) & (depth <= 5.)
    if np.count_nonzero(valid) < 32:
        raise ValueError('insufficient_depth')
    if stride != 2:
        raise ValueError('visual_map_requires_margin1_skip2')
    # Segment the exact pixels fused by GridMap. Coarse nearest-neighbour label
    # transfer left foreground edge pixels at ID 0, permanently contaminating background.
    sampling = (slice(1, -1, stride), slice(1, -1, stride))
    z = depth[sampling]
    points = np.stack(((u[sampling]-cx)*z/fx,
                       (v[sampling]-cy)*z/fy,z), axis=-1) @ rotation.T+translation
    # Exclude horizontal floor surfaces, not the lower vertical face of a moving
    # box: a height-only cutoff used to leak that face into static background.
    with np.errstate(invalid='ignore'):
        normal = np.cross(np.gradient(points, axis=0), np.gradient(points, axis=1))
        norm = np.linalg.norm(normal, axis=-1)
        floor = (points[:,:,2] <= floor_z) & ((np.abs(normal[:,:,2]) >= .85*norm) | (norm < 1e-12))
    mask = valid[sampling] & ~floor
    # Organized 4-neighbour graph avoids connecting surfaces across depth edges.
    index = np.arange(z.size).reshape(z.shape)
    edges = []
    for a,b,ma,mb,ia,ib in (
            (points[:-1],points[1:],mask[:-1],mask[1:],index[:-1],index[1:]),
            (points[:,:-1],points[:,1:],mask[:,:-1],mask[:,1:],index[:,:-1],index[:,1:])):
        join = ma & mb & (np.linalg.norm(a-b,axis=-1) < .16)
        edges.append(np.stack((ia[join],ib[join])))
    edges = np.concatenate(edges,axis=1)
    graph = coo_matrix((np.ones(edges.shape[1]),edges),shape=(z.size,z.size)).tocsr()
    _, labels = connected_components(graph,directed=False)
    points = points.reshape(-1,3)
    sample_ids = np.zeros(z.size,dtype=np.int32)
    detections = []
    for label in np.unique(labels[mask.ravel()]):
        indices = np.flatnonzero((labels==label) & mask.ravel())
        if len(indices) < 72:
            continue
        group = points[indices]
        lo, hi = np.min(group,axis=0), np.max(group,axis=0)
        extent = hi-lo
        # Large surfaces remain unlabelled background, including ground and walls.
        if (max(extent[:2]) > 2. or extent[2] > max_height or len(indices) > 16200
                or np.sort(extent)[1] < .15):
            continue
        if len(detections) >= 32:
            raise ValueError('visual_cluster_limit')
        surface_center = (lo+hi)/2
        away = surface_center-translation
        away /= max(np.linalg.norm(away),1e-6)
        # Depth sees the near surface, not the hidden rear: reserve 0.4 m behind it.
        center = surface_center+.2*away
        size = np.maximum(extent+.4*np.abs(away),.2)+.10
        detections.append(dict(position=center,size=size,count=len(indices)))
        sample_ids[indices] = len(detections)
    label_image = np.zeros(depth.shape,dtype=np.int32)
    label_image[sampling] = sample_ids.reshape(z.shape)
    return detections, label_image


def observed_object_points(depth, labels, rotation, translation, intrinsics):
    """Measured foreground endpoints for display; never samples prediction boxes."""
    depth=np.asarray(depth)
    labels=np.asarray(labels)
    if depth.shape!=labels.shape or depth.ndim!=2:
        raise ValueError('invalid_label_image_shape')
    v,u=np.nonzero((labels>0) & np.isfinite(depth) & (depth>=.2) & (depth<=5.))
    fx,fy,cx,cy=intrinsics
    z=depth[v,u]
    points=np.column_stack(((u-cx)*z/fx,(v-cy)*z/fy,z))
    return np.asarray(points@np.asarray(rotation).T+translation,dtype=np.float32)


class VisualTracker:
    def __init__(self, frame='map', horizon=3., step=.1, obstacle_speed_bound=1.5, sensor_depth_max=5.):
        if horizon != 3. or step != .1:
            raise ValueError('visual_contract_requires_3s_0.1s')
        self.frame, self.horizon = frame, horizon
        self.offsets = np.linspace(0.,horizon,31)
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.stamp = None
        self.tracks = {}
        self.next_id = 1
        self.error = None
        self.retired_dynamic_ids = []
        self.retired_dynamic_tracks = 0
        if not np.isfinite(obstacle_speed_bound) or obstacle_speed_bound <= 0:
            raise ValueError('invalid_obstacle_speed_bound')
        self.speed_bound = float(obstacle_speed_bound)
        self.confirmed_ids = set()
        self.resolved_ids = set()
        self.retirements={}
        self.resolved_times={}
        self.local_region=None
        self.map_ack=None
        self.ambiguous = False
        if not np.isfinite(sensor_depth_max) or not 5<=sensor_depth_max<=60:
            raise ValueError('invalid_sensor_range')
        self.sensor_depth_max=sensor_depth_max
        self.association=[]

    def update(self, detections, stamp):
        if not np.isfinite(stamp) or stamp <= 0 or (self.stamp is not None and stamp <= self.stamp):
            self.error = 'visual_clock_reset_restart_required'
            raise ValueError(self.error)
        if self.error == 'visual_clock_reset_restart_required':
            raise ValueError(self.error)
        for d in detections:
            if any(np.shape(d[k])!=(3,) or not np.isfinite(d[k]).all() for k in ('position','size')) or np.any(d['size']<=0):
                raise ValueError('invalid_depth_detection')
        dt = 0. if self.stamp is None else stamp-self.stamp
        self.stamp = stamp
        self.sequence += 1
        self.error = None
        self.ambiguous = False
        self.association=[]
        transition = np.eye(6); transition[:3,3:] = np.eye(3)*dt
        g = np.vstack((np.eye(3)*dt*dt/2,np.eye(3)*dt))
        for track in self.tracks.values():
            track['x'] = transition@track['x']
            track['cov'] = transition@track['cov']@transition.T+g@g.T*.4**2
        # A lost dynamic object must neither restore old static hits nor silently
        # become a valid empty scene. Retain its identity for visual re-association.
        self.retired_dynamic_ids = []
        self.retire_lost(stamp)
        for oid in list(self.tracks):
            t = self.tracks[oid]
            if not t['dynamic'] and stamp-t['seen'] > 2.:
                del self.tracks[oid]
        ids = list(self.tracks)
        cost = np.full((len(ids),len(detections)),1e6)
        for row, oid in enumerate(ids):
            t = self.tracks[oid]
            for col,d in enumerate(detections):
                lost = t['dynamic'] and self.track_lost(t, stamp)
                # A returning/turning object need not be near an indefinitely
                # extrapolated CV center. Ambiguous recovery still blocks clearing.
                center = t['history'][-1][1] if lost else t['x'][:3]
                distance = np.linalg.norm(center-d['position'])
                # Prediction boxes retain conservative historical extents, while
                # association compares consecutive observed shapes. A partially
                # visible object can gradually narrow by more than a factor of 2.
                observed_size = t['size'] if lost else t['history'][-1][2]
                ratio = np.max(np.maximum(observed_size/d['size'],d['size']/observed_size))
                # A thin visible face is not a new object. Only allow this relaxed
                # shape gate inside a live object's extent or a bounded recovery region.
                partial=(ratio<3.5 and (t['dynamic'] if lost else stamp-t['seen']<=.2)
                    and np.all(np.abs(center-d['position'])<=t['size']/2+.08+(.5*self.speed_bound if lost else 0.))
                    and max(observed_size[2]/d['size'][2],d['size'][2]/observed_size[2])<1.3)
                eligible=distance < .35+min(stamp-t['seen'],3. if lost else .5)*self.speed_bound and (ratio<2. or partial)
                if eligible:
                    # A stale last-seen center must not steal an actively tracked
                    # object's observation. Recovery still works without a live rival.
                    cost[row,col] = distance+.1*float(np.linalg.norm(observed_size-d['size']))+(.4 if lost else 0.)
                self.association.append(dict(track_id=oid,detection=col,distance=float(distance),
                    size_ratio=float(ratio),partial=bool(partial),eligible=bool(eligible),lost=bool(lost)))
        assignment = {}
        if cost.size:
            rows, cols = linear_sum_assignment(cost)
            for row,col in zip(rows,cols):
                if cost[row,col] >= 1e5:
                    continue
                # Crossing/merge ambiguity: retain surfaces as static; do not clear on a guessed ID.
                alternatives = np.delete(cost[:,col],row)
                if len(alternatives) and np.min(alternatives)-cost[row,col] < .10:
                    continue
                oid=ids[row]; t=self.tracks[oid]; d=detections[col]
                if t['dynamic'] and self.track_lost(t, stamp):
                    # Re-estimate velocity after an unobserved turn; the old CV
                    # extrapolation is not a reliable prior for the returning object.
                    t['x']=np.r_[d['position'],np.zeros(3)]
                    t['cov']=np.diag([.04**2]*3+[.5**2]*3)
                    t['history'].clear()
                    t['reacquiring']=True; t.pop('face_hist',None)
                residual = np.asarray(d['position'])-t['x'][:3]
                if np.linalg.norm(residual) > .15:
                    # On any single-frame large position residual (regardless of dt
                    # or dynamic confirmation state), decouple position correction
                    # from velocity so a noisy or reacquiring detection cannot slam
                    # the CV estimate past speed_bound.
                    t['cov'][:3, 3:] = 0.
                    t['cov'][3:, :3] = 0.
                previous_size=t['history'][-1][2] if t['history'] else np.asarray(d['size'])
                # Only a growing raw cluster box is uncertainty evidence; a
                # shrinking one is not.  A single-frame jump is rejected by a
                # 3-frame median and the result is capped.  The .04 floor and
                # size_cap are unchanged.
                raw_change=.5*np.maximum(np.asarray(d['size'])-previous_size,0.)
                fh=t.setdefault('face_hist',deque(maxlen=3)); fh.append(raw_change)
                face_change=np.minimum(np.median(np.array(fh),axis=0),.08)
                measurement_cov=np.diag(.04**2+face_change**2)
                # Use full face-extent change (including FOV clipping/aspect shift)
                # for the KF gain only, preventing corner shifts from injecting fake
                # radial velocity while keeping box padding governed by face_change.
                kf_face=.5*np.abs(np.asarray(d['size'])-previous_size)
                kf_meas_cov=np.diag(.04**2+np.maximum(face_change,kf_face)**2)
                innovation_cov=t['cov'][:3,:3]+kf_meas_cov
                t['innovation_mahalanobis']=float(residual@np.linalg.solve(innovation_cov,residual))
                t['measurement_sigma']=np.sqrt(np.diag(measurement_cov))
                gain = np.linalg.solve(innovation_cov,t['cov'][:3,:]).T
                t['x'] += gain@residual
                residual_map=np.eye(6)-gain@np.eye(3,6)
                t['cov'] = residual_map@t['cov']@residual_map.T+gain@kf_meas_cov@gain.T
                t['cov'] = (t['cov']+t['cov'].T)/2
                t['seen']=stamp; t['history'].append((stamp,np.asarray(d['position']).copy(),np.array(d['size'])))
                t['size'] = np.maximum(d['size'],t['size']*.995)
                # Require sustained world displacement plus velocity, not one noisy difference.
                while len(t['history'])>2 and stamp-t['history'][0][0]>1.:
                    t['history'].popleft()
                history=t['history']; span=stamp-history[0][0]
                speed=np.linalg.norm(t['x'][3:])
                shape_change=np.ptp([h[2] for h in history],axis=0)
                # Discount motion explainable by a changing visible face, rather
                # than requiring all three visible extents to remain constant.
                displacement=np.maximum(np.abs(history[-1][1]-history[0][1])-.5*shape_change,0.)
                speed_uncertainty=2*np.sqrt(max(np.diag(t['cov'])[3:]))
                if span >= .3-1e-9 and speed_uncertainty < .35:
                    t['reacquiring']=False
                pos = t['x'][:3]
                in_workspace = (not getattr(self, 'forward_multi', False)
                                or (abs(pos[0]) <= 5.5 and abs(pos[1]) <= 4.5 and 0.15 <= pos[2] <= 2.3))
                if (in_workspace and span >= .3-1e-9 and shape_change[2]<.15
                        and speed-speed_uncertainty > .2 and np.linalg.norm(displacement) > .10):
                    t['dynamic']=True
                if t['dynamic']:
                    self.confirmed_ids.add(oid)
                t['anchor']=t['x'].copy()
                t['anchor_sigma']=np.sqrt(np.maximum(np.diag(t['cov'])[:3],0))
                assignment[col]=oid
        for col,d in enumerate(detections):
            if col in assignment:
                continue
            # A plausible but ambiguous match is not evidence of a new object.
            # Leave these pixels unlabelled instead of creating duplicates that
            # make association still more ambiguous on every subsequent frame.
            if len(ids) and np.any(cost[:,col] < 1e5):
                continue
            # New identities start as static occupancy until motion is confirmed.
            if len(self.tracks)>=32:
                self.error='visual_track_limit'; break
            oid=self.next_id; self.next_id+=1
            self.tracks[oid]=dict(x=np.r_[d['position'],np.zeros(3)],cov=np.diag([.04**2]*3+[.5**2]*3),
                seen=stamp,born=stamp,size=np.array(d['size']),dynamic=False,
                history=deque([(stamp,np.array(d['position']),np.array(d['size']))]))
            self.tracks[oid]['anchor']=self.tracks[oid]['x'].copy()
            self.tracks[oid]['anchor_sigma']=np.full(3,.04)
            assignment[col]=oid
        # Unassociated measured foreground remains in the pending obstacle map.
        # It does not invalidate unrelated, well tracked objects.
        self.ambiguous = len(assignment) != len(detections)
        for row in self.association:
            row['assigned']=assignment.get(row['detection'])==row['track_id']
        return assignment

    def classify_visibility(self, depth, rotation, translation, intrinsics):
        """Classify a missing CV box. Never use a visibility label as free evidence."""
        from itertools import product
        fx, fy, cx, cy = intrinsics
        h, w = depth.shape
        signs = np.array(list(product((-1., 1.), repeat=3)))
        for oid in self.dynamic_ids:
            t = self.tracks[oid]
            t['visibility_stamp'] = self.stamp
            t['visibility'] = 'unresolved'
            age = self.stamp - t['seen']
            if age <= 0:
                continue
            anchor = t.get('anchor', t['x'])
            center = anchor[:3] + age * anchor[3:]
            corners = (center + signs * t['size'] / 2 - translation) @ rotation
            z = corners[:, 2]
            if z.max() <= .2 or z.min() >= self.sensor_depth_max:
                t['visibility'] = 'out_of_fov'
                continue
            if z.min() <= .2:
                continue
            u, v = fx * corners[:, 0] / z + cx, fy * corners[:, 1] / z + cy
            if u.max() < 0 or v.max() < 0 or u.min() >= w or v.min() >= h:
                t['visibility'] = 'out_of_fov'
            elif u.min() >= 0 and v.min() >= 0 and u.max() < w and v.max() < h:
                patch = depth[int(v.min()):int(v.max())+1, int(u.min()):int(u.max())+1]
                if np.all(np.isfinite(patch) & (patch > .2) & (patch < z.min() - .05)):
                    t['visibility'] = 'occluded'

    def resolve_visible_absence(self, depth, rotation, translation, intrinsics):
        """Retire only if every bounded reachable center is ray-observed empty.

        Unknown/out-of-FOV/occluded pixels cannot retire an object. The configured
        speed bound is a physical operating assumption, not learned from truth.
        """
        from itertools import product
        depth=np.asarray(depth); rotation=np.asarray(rotation); translation=np.asarray(translation)
        fx,fy,cx,cy=intrinsics
        for oid in list(self.dynamic_ids):
            t=self.tracks[oid]; age=self.stamp-t['seen']
            if age <= .15: continue
            center=t['history'][-1][1]
            # To rule out an object, every possible center must be empty. Testing
            # the expanded body instead would include the floor for grounded boxes.
            half=self.speed_bound*age+.10+2*np.sqrt(np.maximum(np.diag(t['cov'])[:3],0))
            corners=center+np.array(list(product((-1.,1.),repeat=3)))*half
            optical=(corners-translation)@rotation
            if np.min(optical[:,2])<=.2 or np.max(optical[:,2])>=self.sensor_depth_max-.1:continue
            us=fx*optical[:,0]/optical[:,2]+cx;vs=fy*optical[:,1]/optical[:,2]+cy
            x0,x1=int(np.floor(us.min())),int(np.ceil(us.max()))
            y0,y1=int(np.floor(vs.min())),int(np.ceil(vs.max()))
            if x0<1 or y0<1 or x1>=depth.shape[1]-1 or y1>=depth.shape[0]-1:continue
            # Check every pixel, including the boundary, to avoid clearing through holes.
            patch=depth[y0:y1+1,x0:x1+1]
            if (patch.size and np.isfinite(patch).all() and np.max(patch)<self.sensor_depth_max
                    and np.min(patch)>np.max(optical[:,2])+.05):
                self.resolved_ids.add(oid);self.resolved_times[oid]=self.stamp;self.retired_dynamic_ids.append(oid)
                self.retired_dynamic_tracks+=1;del self.tracks[oid]

    def retire_lost(self, now):
        # Only called with fresh visual input; sensor failure never creates an empty scene.
        for oid in list(self.dynamic_ids):
            t=self.tracks[oid];age=now-t['seen'];reason=None
            if age>=3.-1e-9:reason='expired_3s'
            elif age>.1 and t['seen']<self.stamp-1e-9 and self.local_region is not None:
                region_stamp,lo,hi=self.local_region
                if 0<=now-region_stamp<=.5:
                    anchor=t.get('anchor',t['x']);position=anchor[:3]+anchor[3:]*age
                    cap=t['size']+np.array([2*min(t['size'][:2])]*2+[0.])
                    if getattr(self, 'forward_multi', False) and not (
                            t.get('visibility_stamp') == self.stamp and t.get('visibility') == 'out_of_fov'
                            and hasattr(self, 'local_position')
                            and (position-self.local_position) @ anchor[3:] > 0):
                        continue
                    if outside_local_influence(position,anchor[3:],cap,(lo,hi)):
                        reason='out_of_local_range'
            if reason:
                self.retirements[oid]=dict(stamp=now,sequence=self.sequence,reason=reason)
                self.retired_dynamic_ids.append(oid)
                self.retired_dynamic_tracks+=1
                del self.tracks[oid]
        # IDs are never reused. Old contributions have been removed before tombstones expire.
        for oid,r in list(self.retirements.items()):
            if (now-r['stamp']>10. and self.map_ack is not None
                    and self.map_ack[0]>=r['sequence'] and oid not in self.map_ack[2]):
                del self.retirements[oid];self.confirmed_ids.discard(oid)
        for oid,stamp in list(self.resolved_times.items()):
            if (now-stamp>10. and self.map_ack is not None
                    and self.map_ack[1]>=stamp and oid not in self.map_ack[2]):
                del self.resolved_times[oid];self.resolved_ids.discard(oid);self.confirmed_ids.discard(oid)

    def track_state(self, track, now):
        if now-track['seen']<=.1 and not track.get('reacquiring',False):return 'observed'
        if not self.track_lost(track,now) and not track.get('reacquiring',False):return 'coasting'
        if getattr(self, 'forward_multi', False) and track.get('visibility_stamp') == self.stamp:
            return track.get('visibility', 'unresolved')
        return 'unresolved'

    @staticmethod
    def track_lost(track, now):
        return (now-track['seen'] > .5+1e-9
                or np.max(np.diag(track['cov'])[:3]) > .35**2)

    @property
    def dynamic_ids(self):
        return sorted(oid for oid,t in self.tracks.items() if t['dynamic'])

    def predict(self, now):
        pred_ver = (5 if getattr(self, "compact_observed_v5", False)
                    else (4 if getattr(self, "forward_multi", False) else 3))
        out=dict(query_time=now, offsets=self.offsets.copy(), valid=False, status='no_visual_input',
                 obstacles=[], session=(0,0),index=self.sequence,
                 scene_session=self.session,scene_sequence=self.sequence,
                 prediction_version=pred_ver,separation_version=6, resolved_risk_ids=sorted(self.resolved_ids),
                 retirements=dict(self.retirements))
        if self.error:
            out['status']=self.error; return out
        if self.stamp is None or not np.isfinite(now) or not 0<=now-self.stamp<=.2+1e-9:
            out['status']='visual_input_stale'; return out
        self.retire_lost(now)
        out['retirements']=dict(self.retirements)
        for oid in self.dynamic_ids:
            t=self.tracks[oid]; age=now-t['seen']
            if np.linalg.norm(t['x'][3:])>self.speed_bound+.05:
                out['status']='observed_speed_exceeds_reachability_bound';return out
            anchor=t.get('anchor',t['x']);size=t['size'].copy()
            sigma=np.maximum(t.get('anchor_sigma',np.full(3,.04)),t.get('measurement_sigma',np.full(3,.04)))
            cap=float(min(size[:2]));rho0=min(cap,2*float(max(sigma[:2])))
            velocity=anchor[3:].copy()
            position=anchor[:3]+velocity*(now-t['seen'])
            state=self.track_state(t,now)
            if out['prediction_version'] == 5 and state in ('observed', 'coasting'):
                # Covariance-driven compact expansion for actively observed tracks
                # (>= measured + 0.16 m floor, ~1.10-1.17 m at 3 s for 0.6 m pillar);
                # lost/out_of_fov tracks still expand progressively to full 3x cap.
                rho0_v5 = min(cap, max(0.08, rho0))
                v_sigma = float(np.sqrt(max(float(np.max(np.diag(t['cov'])[3:5])), 0.0)))
                obs_cap = min(cap, max(rho0_v5 + 0.12, min(0.26, rho0_v5 + 1.5 * v_sigma)))
                growth = max(0.0, (obs_cap - rho0_v5) / 3.)
                padding = rho0_v5 + growth * min(age, 3.)
                rate = np.array([2 * growth, 2 * growth, 0.])
                box = size + np.array([2 * padding, 2 * padding, 0.])
                size_cap = size + np.array([2 * obs_cap, 2 * obs_cap, 0.])
            else:
                growth=(cap-rho0)/3.
                padding=rho0+growth*min(age,3.)
                rate=np.array([2*growth,2*growth,0.])
                box=size+np.array([2*padding,2*padding,0.])
                size_cap=size+np.array([2*cap,2*cap,0.])
            if out['prediction_version'] in (4, 5) and age > .1 and state not in ('observed', 'coasting'):
                # Filter covariance already includes transport to the last image.
                # Project only the remaining latency, never add V3 padding twice.
                dt = now - self.stamp
                P = t['cov']
                variance = np.diag(P)[:2] + 2*dt*np.diag(P[:3,3:])[:2] + dt*dt*np.diag(P)[3:5]
                xy = np.minimum(cap, np.maximum(padding, 2*np.sqrt(np.maximum(variance, 0))))
                box[:2] = size[:2] + 2*xy
            out['obstacles'].append(dict(id=oid,model_name='depth_track_'+str(oid),radius=0.,
                observation_time=t['seen'],state_time=now,history_count=len(t['history']),
                history_span=t['seen']-t['born'],position=position,velocity=velocity,
                tracking_state=state,bounded_risk=state in ('unresolved','out_of_fov','occluded'),
                risk_speed_bound=self.speed_bound,measured_size=size,
                size=box,size_cap=size_cap,size_rate=rate,
                sizes=np.minimum(box+self.offsets[:,None]*rate,size_cap),
                positions=anchor[:3]+(now+self.offsets-t['seen'])[:,None]*velocity))
        out.update(valid=True,status='ready' if out['obstacles'] else 'empty')
        return out
