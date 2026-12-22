"""OpenArm lab measurement in metres. No ROS publishers or motion commands."""
from pathlib import Path
import hashlib
import json
from time import perf_counter_ns
from xml.etree import ElementTree as ET
import numpy as np

from collision_guard import CollisionGuard, origin, SIDES

EPS = 1.e-12


def dot(a,b):
    return np.einsum('...i,...i->...',a,b)


def segment_pairs(left,right):
    """All finite segment pairs. Each input is (n,2,3). Return d, P_L, P_R.

    A minimum on the unit square is either on one of four edges (project
    and clamp) or at the common perpendicular of the two supporting lines.
    Cross products avoid subtracting nearly equal squared lengths.
    """
    left,right=np.asarray(left,float),np.asarray(right,float)
    for group in (left,right):
        if group.ndim!=3 or group.shape[1:]!=(2,3) or not len(group) or not np.isfinite(group).all():
            raise ValueError('bad segments')
    a,b=left[:,None,0,:],left[:,None,1,:]
    c,d=right[None,:,0,:],right[None,:,1,:]
    u,v,w=b-a,d-c,c-a
    uu,vv=dot(u,u),dot(v,v)
    def ratio(n,z):
        return np.divide(n,z,out=np.zeros_like(n),where=z>EPS**2)
    normal=np.cross(u,v)
    nn=dot(normal,normal)
    ok=(uu>EPS**2)&(vv>EPS**2)&(nn>1.e-28*uu*vv)
    den=np.where(ok,nn,1.)
    s=dot(np.cross(w,v),normal)/den
    t=dot(np.cross(w,u),normal)/den
    inside=ok&(s>=0.)&(s<=1.)&(t>=0.)&(t<=1.)
    zero=np.zeros_like(s)
    S=np.stack([zero,zero+1,ratio(dot(w,u),uu),ratio(dot(d-a,u),uu),s]).clip(0,1)
    T=np.stack([ratio(dot(-w,v),vv),ratio(dot(b-c,v),vv),zero,zero+1,t]).clip(0,1)
    x=a+S[...,None]*u
    y=c+T[...,None]*v
    d2=dot(y-x,y-x)
    d2[-1,~inside]=np.inf
    best=(np.argmin(d2,axis=0),*np.indices(s.shape))
    return np.sqrt(d2[best]),x[best],y[best]


def direction(delta):
    d=np.linalg.norm(delta)
    return (delta/d).tolist() if d>EPS else None


class Geometry:
    def __init__(self,folder):
        folder=Path(folder)
        arms=json.loads((folder/'arms.json').read_text())
        self.guard=CollisionGuard(folder,arms)
        if not self.guard.lab:raise ValueError('lab geometry required')
        self.names=self.guard.names
        self.limits=np.vstack([arms[s]['limits'] for s in SIDES])
        robot=ET.parse(folder/'OpenArm.urdf')
        meshes={Path(m.get('filename')) for m in robot.findall('link/collision/geometry/mesh')}
        base=next(iter(meshes)).parent
        cfg=json.loads((base.parent/'capsules.json').read_text())
        actual={m.name:hashlib.sha256(m.read_bytes()).hexdigest() for m in meshes
                if any(m.name.startswith('openarm_'+s+'_') for s in SIDES)
                and ('_base_link' not in m.name or '_ee_base_link' in m.name)}
        if actual!=cfg['collision_sha256']:raise ValueError('refit lab capsules')
        self.parts=cfg['arms']
        self.indices={}
        self.r={}
        self.local={}
        self.tip={}
        self.link_names={}
        for offset,s in enumerate(SIDES):
            names=[robot.find(f"joint[@name='{n}']/child").get('link') for n in arms[s]['names']]
            self.link_names[s]=names
            parts=self.parts[s]
            assert set(p['link'] for p in parts)==set(names)
            self.indices[s]=np.array([1+offset*7+names.index(p['link']) for p in parts])
            self.r[s]=np.array([p['radius'] for p in parts])
            self.local[s]=np.array([[p['a'],p['b']] for p in parts])
            tcp='a725_palm_reference' if s=='right' else 'left_palm_reference'
            self.tip[s]=origin(robot.find(f"joint/child[@link='{tcp}']/.."))
        self.group=(self.indices['left'][:,None]-8)*7+self.indices['right'][None,:]-1

    def fk(self,q):
        q=np.asarray(q,float)
        if q.shape!=(14,) or not np.isfinite(q).all():raise ValueError('invalid joint data')
        F=self.guard.frames(q[None,:])[0]
        segments,tcp={},{}
        for k,s in enumerate(SIDES):
            A=F[self.indices[s]]
            segments[s]=self.local[s]@A[:,:,:3].transpose(0,2,1)+A[:,None,:,3]
            tcp[s]=F[(k+1)*7]@self.tip[s]
        return F,segments,tcp

    def measure(self,q,stamp=0):
        start=perf_counter_ns()
        F,segments,tcp=self.fk(q)
        D,X,Y=segment_pairs(segments['left'],segments['right'])
        gap=D-self.r['left'][:,None]-self.r['right'][None,:]
        def witness(matrix,surface):
            i,j=np.unravel_index(matrix.argmin(),matrix.shape)
            a,b=X[i,j],Y[i,j]
            u=direction(b-a)
            if surface and u is not None:
                x=a+self.r['left'][i]*np.array(u)
                y=b-self.r['right'][j]*np.array(u)
            else:
                x,y=a,b
            return dict(distance_m=float(matrix[i,j]),index=[int(i),int(j)],
                        links=[self.parts['left'][i]['link'],self.parts['right'][j]['link']],
                        points_m=None if surface and u is None else [x.tolist(),y.tolist()],
                        center_points_m=[a.tolist(),b.tolist()],normal_lr=u,
                        direction_lr=direction(y-x) if u is not None else None)
        def by_link(matrix):
            out=np.full(49,np.inf)
            np.minimum.at(out,self.group,matrix)
            return out.reshape(7,7).tolist()
        # Independent Bullet convex hull check at the measured posture only.
        # This marker is not a PhysX contact sensor or a controller input.
        hit=np.empty(2,dtype=np.int32)
        g=self.guard
        contact=g.lib.first_contact(g.handle,F,1,g.parents,len(g.parents),0.,hit)
        pair=[g.labels[i] for i in hit] if contact>=0 else None
        result=dict(valid=True,frame='world',stamp_ns=int(stamp),q_rad=np.asarray(q).tolist(),
                    joint_names=self.names,link_order=self.link_names,
                    parts={s:[p['link']+'/'+p['part'] for p in self.parts[s]] for s in SIDES},
                    line=witness(D,False),capsule=witness(gap,True),hull_contact_or_unknown=pair,
                    tcp_m={s:T[:,3].tolist() for s,T in tcp.items()},
                    tcp_direction_lr=direction(tcp['right'][:,3]-tcp['left'][:,3]),
                    link_line_m=by_link(D),link_surface_m=by_link(gap),
                    segment_line_m=D.tolist(),segment_surface_m=gap.tolist())
        result['compute_ms']=(perf_counter_ns()-start)*1.e-6
        return result,segments


class Feedback:
    """Only accept a complete, simultaneous, recent sample. No goal fallback."""
    def __init__(self,geometry):
        self.geom=geometry
        self.last=0
        self.received=None

    def accept(self,names,positions,velocities,stamp,clock,wall):
        if stamp<=0 or stamp<=self.last:raise ValueError('stamp order')
        if clock<=0 or not -20000000<=clock-stamp<=50000000:raise ValueError('clock skew')
        if len(names)!=14 or set(names)!=set(self.geom.names):raise ValueError('incomplete pair')
        if len(positions)!=14 or len(velocities) not in (0,14):raise ValueError('array lengths')
        q=np.asarray(positions)[[names.index(n) for n in self.geom.names]]
        if not np.isfinite(q).all() or not np.isfinite(velocities).all():raise ValueError('nonfinite')
        lo,hi=self.geom.limits.T
        if np.any(q<lo-.001) or np.any(q>hi+.001):raise ValueError('joint limits')
        self.received,self.last=wall,stamp
        return q

    def stale(self,clock,wall):
        return (self.received is None or wall-self.received>.25 or
                clock-self.last>100000000 or self.last-clock>20000000)
