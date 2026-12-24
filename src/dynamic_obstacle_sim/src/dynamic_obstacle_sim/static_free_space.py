"""Occupied-voxel avoidance with continuous Bezier hull checks; unknown is traversable."""
from collections import OrderedDict
import math
import time
import threading
from dynamic_obstacle_sim.risk_lifecycle import legal_retired_ids, retirements
import numpy as np
from dynamic_obstacle_sim.static_prior import alignment_map_id, REASON as PRIOR_REASON

STATIC_POLICY = 'occupied_only_unknown_allowed'


def require_raw_depth(msg):
    """Runtime planning accepts sensor evidence only, never simulated free-space priors."""
    if not msg.valid:
        raise ValueError('map_invalid:'+msg.reason)
    if msg.reason not in ('raw_depth_evidence', 'depth_static_separated') or '|gazebo_static_prior:' in msg.map_id:
        raise ValueError('raw_depth_evidence_required')
    if msg.reason == 'depth_static_separated':
        ids=tuple(getattr(msg,'removed_object_ids',()))
        if (not getattr(msg,'scene_session','') or getattr(msg,'scene_sequence',0)<=0
                or len(ids)>4096 or len(ids)!=len(set(ids))
                or any(type(i) is not int or not 0<i<=0x7fffffff for i in ids)):
            raise ValueError('invalid_separated_map_provenance')
        if getattr(msg,'separation_version',0) in (4,5,6):
            active=tuple(msg.active_risk_ids)
            if len(active)>32 or len(active)!=len(set(active)) or not set(active).issubset(ids):
                raise ValueError('invalid_active_risk_ids')
            count=len(getattr(msg,"cells",()))
            if not hasattr(msg,"collision_schema") and (len(msg.static_cells)!=count or len(msg.pending_cells)!=count):
                raise ValueError('invalid_layered_map_shape')
            if msg.separation_version==6:
                records=retirements(msg,lambda stamp:stamp.to_sec())
                if set(records)&set(active) or any(r['sequence']>msg.scene_sequence or r['stamp']>msg.generated_at.to_sec()+1e-9 for r in records.values()):
                    raise ValueError('invalid_map_retirement_provenance')


def require_scene_coverage(grid, prediction):
    if grid.evidence_reason != 'depth_static_separated':
        return
    session = getattr(grid, 'scene_session', '')
    sequence = getattr(grid, 'scene_sequence', 0)
    if prediction is None: raise ValueError('prediction_missing')
    if not prediction.get('valid'): raise ValueError('prediction_invalid:'+str(prediction.get('status')))
    if not session or sequence<=0 or prediction.get('scene_session')!=session:
        raise ValueError('map_prediction_session_mismatch')
    ids = {o['id'] for o in prediction['obstacles']}
    if prediction.get('scene_sequence',0)<sequence:
        # V5 map fusion can finish between prediction timer ticks. A fresh prediction
        # must still carry EVERY active risk; older resolved-ID lists cannot cover it.
        if not (getattr(grid,'separation_version',0)in (5,6) and prediction.get('separation_version')==grid.separation_version
                and set(grid.active_risk_ids).issubset(ids)):
            raise ValueError('prediction_scene_older_than_map')
    if getattr(grid,'separation_version',0) in (4,5,6):
        if prediction.get('separation_version')!=grid.separation_version:raise ValueError('separation_version_mismatch')
        resolved=set(prediction.get('resolved_risk_ids',()))
        if ids & resolved:raise ValueError('contradictory_risk_resolution')
        retired=legal_retired_ids(prediction) if grid.separation_version==6 and prediction.get('scene_sequence',0)>=sequence else set()
        retired={oid for oid in retired if prediction['retirements'][oid]['sequence']>=sequence}
        if not set(grid.active_risk_ids).issubset(ids|resolved|retired):raise ValueError('active_risk_missing_prediction')
        return
    if not set(grid.removed_object_ids).issubset(ids):
        raise ValueError('removed_object_missing_prediction')


def split(controls):
    a = (controls[:-1]+controls[1:])/2
    b = (a[:-1]+a[1:])/2
    c = (b[0]+b[1])/2
    return np.array([controls[0], a[0], b[0], c]), np.array([c, b[1], a[2], controls[3]])


def padded_free(cells, padding):
    """Cubic minimum filter, with occupied exterior and unknown allowed."""
    free = cells != 100
    if padding == 0:
        return free
    out = np.zeros(cells.shape, dtype=bool)
    width = 2*padding+1
    if min(cells.shape) < width:
        return out
    for axis in range(3):
        free = np.moveaxis(free, axis, 0)
        covered = 1
        while covered < width:
            # Join adjacent or overlapping intervals, never skip a voxel.
            shift = min(covered, width-covered)
            free = free[:-shift] & free[shift:]
            covered += shift
        free = np.moveaxis(free, 0, axis)
    out[padding:-padding, padding:-padding, padding:-padding] = free
    return out


class FreeGrid:
    @property
    def last_verify_detail(self):
        return getattr(self._verification_local,'detail',None)

    @last_verify_detail.setter
    def last_verify_detail(self,value):
        self._verification_local.detail=value

    def __init__(self, msg, radius, margin, planning_frame='map', previous=None):
        self._verification_local=threading.local()
        if not msg.valid:
            raise ValueError('map_invalid:'+msg.reason)
        self.frame = msg.header.frame_id
        self.stamp = float(msg.header.stamp.to_sec())
        self.map_id, self.revision = str(msg.map_id), int(msg.revision)
        self.evidence_reason = str(getattr(msg, 'reason', ''))
        self.scene_session = str(getattr(msg, 'scene_session', ''))
        self.scene_sequence = int(getattr(msg, 'scene_sequence', 0))
        self.removed_object_ids = tuple(getattr(msg, 'removed_object_ids', ()))
        self.separation_version = getattr(msg,'separation_version',0)
        self.active_risk_ids = tuple(getattr(msg,'active_risk_ids',()))
        self.alignment_map_id = alignment_map_id(self.map_id, self.evidence_reason)
        self.resolution = float(msg.resolution)
        self.origin = np.array(msg.origin, dtype=float)
        self.shape = np.asarray(msg.shape, dtype=np.int64)
        self.body_extent = float(radius+margin)
        if (msg.header.frame_id != planning_frame or not self.map_id or self.revision <= 0 or
                not math.isfinite(self.stamp) or self.stamp <= 0 or
                not math.isfinite(self.resolution) or self.resolution < .01 or
                self.origin.shape != (3,) or not np.isfinite(self.origin).all() or
                self.shape.shape != (3,) or np.any(self.shape <= 0) or np.any(self.shape > 2000) or
                int(np.prod(self.shape)) > 2000000 or not math.isfinite(self.body_extent) or
                radius <= 0 or margin < 0):
            raise ValueError('map_invalid_metadata')
        self.verify_cache=OrderedDict(); self.verify_cache_hits=0
        self.verify_cache_lock=threading.Lock()
        self.compact=hasattr(msg,'collision_schema')
        if self.compact:
            padding=int(math.ceil(self.body_extent/self.resolution))
            if (msg.collision_schema!=1 or msg.collision_policy!='cube_unknown_allowed_crop_blocked'
                    or not math.isfinite(msg.body_extent) or abs(msg.body_extent-self.body_extent)>1e-9
                    or msg.padding_cells!=padding):
                raise ValueError('collision_contract_mismatch')
            raw=msg.collision
            mask=np.frombuffer(raw,dtype=np.uint8) if isinstance(raw,(bytes,bytearray,memoryview)) else np.asarray(raw)
            if mask.ndim!=1 or mask.size!=int(np.prod(self.shape)) or np.any((mask!=0)&(mask!=1)):
                raise ValueError('invalid_collision_mask')
            mask=mask.reshape(tuple(self.shape))
            for axis in range(3):
                for bounds in (slice(0,padding),slice(max(0,int(self.shape[axis])-padding),None)):
                    region=[slice(None)]*3;region[axis]=bounds
                    if padding and not np.all(mask[tuple(region)]):raise ValueError('collision_crop_boundary_unprotected')
            self.padding=padding;self.eps=1e-6
            self.cells=None;self.static_cells=self.pending_cells=np.empty(0,np.int8)
            self.center_free=(mask==0);self.center_free.flags.writeable=False
            self.prefix=None
            if (previous is not None and previous.map_id==self.map_id and previous.frame==self.frame
                    and previous.body_extent==self.body_extent and previous.resolution==self.resolution
                    and np.array_equal(previous.origin,self.origin) and np.array_equal(previous.shape,self.shape)
                    and np.array_equal(previous.center_free,self.center_free)):
                self.center_free,self.prefix=previous.center_free,previous.prefix
            return
        cells = np.asarray(msg.cells)
        if cells.ndim != 1 or cells.size != int(np.prod(self.shape)) or np.any((cells != -1) & (cells != 0) & (cells != 100)):
            raise ValueError('map_invalid_cells')
        padding = int(math.ceil(self.body_extent/self.resolution))
        if padding > 2000:
            raise ValueError('map_padding_work_limit')
        self.cells = cells.astype(np.int8).reshape(tuple(self.shape))
        self.static_cells=np.asarray(getattr(msg,'static_cells',[]),np.int8)
        self.pending_cells=np.asarray(getattr(msg,'pending_cells',[]),np.int8)
        self.last_verify_detail=None
        self.padding = padding
        if (previous is not None and previous.frame==self.frame and previous.map_id==self.map_id
                and previous.padding==padding and previous.resolution==self.resolution
                and np.array_equal(previous.origin,self.origin) and np.array_equal(previous.shape,self.shape)
                and np.array_equal(previous.cells,self.cells)):
            self.center_free,self.prefix=previous.center_free,previous.prefix
            self.eps=1e-6
            return
        # Match EGO's optimistic unknown-space policy, without rewriting sensor evidence.
        # The cube encloses the body sphere; outside the snapshot remains blocked.
        self.center_free = padded_free(self.cells, padding)
        self.center_free.flags.writeable = False
        self.prefix = None  # same exact slice queries as the compact map
        self.eps = 1e-6

    def body_counts(self, point):
        """Explain a rejected start using exactly the same conservative padding."""
        if self.cells is None:
            return dict(diagnostic_only=True,evidence_layers='not_transmitted',center_free=self.free_box(*self.indices(np.asarray(point).reshape(1,3))))
        lo, hi = self.indices(np.asarray(point, dtype=float).reshape(1, 3))
        lo, hi = lo-self.padding, hi+self.padding
        outside = bool(np.any(lo < 0) or np.any(hi >= self.shape))
        lo, hi = np.maximum(lo, 0), np.minimum(hi, self.shape-1)
        region = self.cells[lo[0]:hi[0]+1, lo[1]:hi[1]+1, lo[2]:hi[2]+1]
        return dict(unknown=int(np.sum(region == -1)), occupied=int(np.sum(region == 100)),
                    free=int(np.sum(region == 0)), outside=outside)

    def body_diagnostics(self, point, map_from_body):
        """Read-only sphere/cube comparison; never changes the certified center grid."""
        if self.cells is None: raise ValueError('diagnostic_evidence_layers_not_transmitted')
        point = np.asarray(point, dtype=float)
        rotation = np.asarray(map_from_body, dtype=float)
        if (point.shape != (3,) or not np.isfinite(point).all() or
                rotation.shape != (3, 3) or not np.isfinite(rotation).all() or
                not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-6, rtol=0) or
                abs(np.linalg.det(rotation)-1.) > 1e-6):
            raise ValueError('invalid_body_diagnostic_pose')
        lo, hi = self.indices(point[None, :])
        lo, hi = np.maximum(lo-self.padding, 0), np.minimum(hi+self.padding, self.shape-1)
        indices = np.indices(tuple(hi-lo+1)).reshape(3, -1).T+lo
        lower = self.origin+indices*self.resolution
        upper = lower+self.resolution
        # Intersect the entire voxel AABB, including contact; center-only tests miss edge cells.
        distance = np.linalg.norm(np.maximum(np.maximum(lower-point, point-upper), 0.), axis=1)
        sphere = distance <= self.body_extent+self.eps
        values = self.cells[tuple(indices.T)]
        outside = bool(np.any(point-self.body_extent <= self.origin+self.eps) or
                       np.any(point+self.body_extent >= self.origin+self.shape*self.resolution-self.eps))
        unknown = values == -1
        centers_body = ((lower+upper)/2-point)@rotation
        halfspaces = {}
        for axis, (positive, negative) in enumerate((('front', 'rear'), ('left', 'right'), ('up', 'down'))):
            halfspaces[positive] = int(np.sum(unknown & sphere & (centers_body[:, axis] >= 0)))
            halfspaces[negative] = int(np.sum(unknown & sphere & (centers_body[:, axis] < 0)))
        return dict(
            diagnostic_only=True,
            sphere_intersecting_cells=dict(
                unknown=int(np.sum(unknown & sphere)), occupied=int(np.sum((values == 100) & sphere)),
                free=int(np.sum((values == 0) & sphere)), outside=outside),
            cube_only_unknown=int(np.sum(unknown & ~sphere)),
            nearest_unknown_voxel_distance_m=float(distance[unknown].min()) if unknown.any() else None,
            sphere_unknown_body_halfspaces=halfspaces,
            direction_note='FLU body axes; voxel centers classify directions; each voxel counts in three halfspaces',
            scope='Current position only; no trajectory, corridor or execution clearance')

    def freshness(self, now, max_age):
        if not math.isfinite(now) or now < self.stamp-1e-9:
            return 'map_from_future_or_clock_reset'
        if now-self.stamp > max_age:
            return 'map_stale'
        return None

    def known_distance(self, position, direction, limit=3.):
        """Voxel traversal along the motion ray. Compact occupancy has no free evidence."""
        if self.cells is None:
            raise ValueError('known_free_evidence_required')
        norm = np.linalg.norm(direction)
        if norm < 1e-9:
            return 0.
        ray = direction / norm
        p = (position - self.origin) / self.resolution
        cell = np.floor(p).astype(int)
        step = np.sign(ray).astype(int)
        stride = np.divide(self.resolution, np.abs(ray), out=np.full(3, np.inf), where=ray!=0)
        edge = cell + (ray > 0)
        next_hit = np.divide((edge-p)*self.resolution, ray, out=np.full(3,np.inf), where=ray!=0)
        distance = 0.
        while distance < limit:
            if np.any(cell < 0) or np.any(cell >= self.shape) or self.cells[tuple(cell)] != 0:
                return distance
            axis = int(np.argmin(next_hit))
            distance = next_hit[axis]
            cell[axis] += step[axis]
            next_hit[axis] += stride[axis]
        return limit

    def free_box(self, lo, hi):
        """True means no recorded occupied voxel or boundary intersects the padded box."""
        if np.any(lo < 0) or np.any(hi >= self.shape) or np.any(lo > hi):
            return False
        if self.prefix is None:
            return bool(np.all(self.center_free[tuple(slice(int(a),int(b)+1) for a,b in zip(lo,hi))]))
        x, y, z = lo; a, b, c = hi+1; p = self.prefix
        return int(p[a,b,c]-p[x,b,c]-p[a,y,c]-p[a,b,z]+p[x,y,c]+p[x,b,z]+p[a,y,z]-p[x,y,z]) == 0

    def indices(self, points):
        points = np.asarray(points)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError('invalid_static_check_points')
        # Include both neighbors of an exact voxel face, so contact is never rounded away.
        low = np.floor((points.min(0)-self.origin-self.eps)/self.resolution)
        high = np.floor((points.max(0)-self.origin+self.eps)/self.resolution)
        if np.any(low < 0) or np.any(high >= self.shape):
            raise ValueError('static_outside_map')
        return low.astype(int), high.astype(int)

    def corridors(self, spans, points, displacement, deadline=None):
        def budget():
            if deadline is not None and time.perf_counter()>=deadline:raise ValueError("compute_budget_exceeded")
        limit=min(int(math.ceil(displacement/self.resolution)),200)
        def grow(lo,hi,box_free=self.free_box):
            for axis in range(3):
                for sign in (-1,1):
                    left,right=0,limit
                    while left<right:
                        budget()
                        distance=(left+right+1)//2;a,b=lo.copy(),hi.copy()
                        if sign<0:a[axis]-=distance
                        else:b[axis]+=distance
                        if box_free(a,b):left=distance
                        else:right=distance-1
                    if sign<0:lo[axis]-=left
                    else:hi[axis]+=left
            return self.origin+lo*self.resolution+2*self.eps,self.origin+(hi+1)*self.resolution-2*self.eps
        # One common free box proves the entire control hull; avoid repeating the
        # same empty-room queries/constraints on every short spline span.
        try:
            lo,hi=self.indices(points)
            if self.free_box(lo,hi):
                lower,upper=grow(lo,hi)
                return [(np.eye(len(points)),lower,upper)]
        except ValueError:pass
        # Build a local 3D prefix sum over only the reachable ROI around points
        # (typically ~60x60x30 voxels, <1 ms vs ~25 ms for a full 240x200x40 grid).
        box_free=self.free_box
        if self.prefix is None:
            try:
                hlo,hhi=self.indices(points)
                roi_lo=np.maximum(0,hlo-limit)
                roi_hi=np.minimum(self.shape,hhi+limit+1)
                sub=~self.center_free[roi_lo[0]:roi_hi[0],roi_lo[1]:roi_hi[1],roi_lo[2]:roi_hi[2]]
                lp=np.zeros(tuple(int(s)+1 for s in sub.shape),dtype=np.int32)
                lp[1:,1:,1:]=sub
                np.cumsum(lp[1:,1:,1:],axis=0,out=lp[1:,1:,1:])
                np.cumsum(lp[1:,1:,1:],axis=1,out=lp[1:,1:,1:])
                np.cumsum(lp[1:,1:,1:],axis=2,out=lp[1:,1:,1:])
                r0,r1,r2=int(roi_lo[0]),int(roi_lo[1]),int(roi_lo[2])
                s0,s1,s2=int(roi_hi[0]),int(roi_hi[1]),int(roi_hi[2])
                def local_free_box(a,b):
                    x,y,z=int(a[0]),int(a[1]),int(a[2])
                    u,v,w=int(b[0])+1,int(b[1])+1,int(b[2])+1
                    if x<0 or y<0 or z<0 or u>self.shape[0] or v>self.shape[1] or w>self.shape[2] or x>=u or y>=v or z>=w:
                        return False
                    if x>=r0 and y>=r1 and z>=r2 and u<=s0 and v<=s1 and w<=s2:
                        x-=r0;y-=r1;z-=r2;u-=r0;v-=r1;w-=r2
                        return int(lp[u,v,w]-lp[x,v,w]-lp[u,y,w]-lp[u,v,z]+lp[x,y,w]+lp[x,v,z]+lp[u,y,z]-lp[x,y,z])==0
                    return self.free_box(a,b)
                box_free=local_free_box
            except ValueError:
                pass
        result = []
        stack = [(matrix, 0) for matrix, _ in reversed(spans)]
        while stack:
            budget()
            matrix, depth = stack.pop()
            lo, hi = self.indices(matrix@points)
            if not box_free(lo, hi):
                if depth >= 4:
                    raise ValueError('static_seed_intersects_occupied_or_boundary')
                left, right = split(matrix)
                stack.extend([(right, depth+1), (left, depth+1)])
                continue
            lower,upper=grow(lo,hi,box_free)
            result.append((matrix, lower, upper))
            if len(result)+len(stack) > 256:
                raise ValueError('static_corridor_work_limit')
        return result

    def verify(self, spans, points):
        # Exact content key, scoped to this immutable map object; no tolerance-based safety reuse.
        spans=list(spans)
        if not spans:
            self.last_verify_detail=None
            return False, 'static_empty_spans'
        key=(np.asarray(points).shape,np.asarray(points,dtype=float).tobytes(),
             tuple((np.asarray(m).shape,np.asarray(m,dtype=float).tobytes(),None if t is None else (np.asarray(t).shape,np.asarray(t,dtype=float).tobytes())) for m,t in spans))
        self.last_verify_detail=None
        with self.verify_cache_lock:
            cached=self.verify_cache.get(key)
            if cached is not None:
                self.verify_cache_hits+=1
                return cached
        stack = [(matrix@points, 0, float(times[0]) if times is not None else 0.,float(times[-1]) if times is not None else 1.) for matrix, times in reversed(spans)]
        checked = 0
        while stack:
            control, depth, t0,t1 = stack.pop(); checked += 1
            if checked > 2048:
                return False, 'static_check_work_limit'
            try:
                lo, hi = self.indices(control)
                free = self.free_box(lo, hi)
            except ValueError:
                free = False
            if free: continue
            if depth >= 8:
                detail=dict(time_interval=[t0,t1],hull_min=control.min(0).tolist(),hull_max=control.max(0).tolist(),
                    map_id=self.map_id,map_revision=self.revision,map_stamp=self.stamp,body_padding=self.padding,
                    layer='boundary',voxel=None)
                low=np.floor((control.min(0)-self.origin)/self.resolution).astype(int)-self.padding
                high=np.floor((control.max(0)-self.origin)/self.resolution).astype(int)+self.padding
                a=np.maximum(low,0);b=np.minimum(high+1,self.shape)
                if self.cells is None:
                    if np.all(low>=0) and np.all(high<self.shape):detail['layer']='collision_mask'
                    self.last_verify_detail=detail
                    return False,'static_intersects_occupied_or_boundary'
                region=self.cells[tuple(slice(x,y) for x,y in zip(a,b))]
                hits=np.argwhere(region==100)
                if len(hits):
                    idx=a+hits[0];flat=np.ravel_multi_index(tuple(idx),self.shape)
                    layer='occupied'
                    if self.pending_cells.size==self.cells.size and self.pending_cells[flat]==100:layer='pending'
                    elif self.static_cells.size==self.cells.size and self.static_cells[flat]==100:layer='static'
                    detail.update(layer=layer,voxel=idx.tolist(),voxel_center=(self.origin+(idx+.5)*self.resolution).tolist())
                self.last_verify_detail=detail
                return False, 'static_intersects_occupied_or_boundary'
            left, right = split(control)
            mid=(t0+t1)/2
            stack.extend([(right, depth+1,mid,t1), (left, depth+1,t0,mid)])
        reason = 'continuous_occupied_clear_hulls_unknown_allowed'
        result=(True,reason+('_with_gazebo_static_prior' if self.evidence_reason == PRIOR_REASON else ''))
        with self.verify_cache_lock:
            if len(self.verify_cache)>=16:self.verify_cache.popitem(last=False)
            self.verify_cache[key]=result
        return result
