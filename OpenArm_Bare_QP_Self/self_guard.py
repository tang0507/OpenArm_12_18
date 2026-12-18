"""Self-distance constraints for the right arm. SI units. Simulation only."""
import itertools, math
from xml.etree import ElementTree as ET
from pathlib import Path
import numpy as np

def rot(axis, angle):
    x,y,z=axis
    sk=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3)+math.sin(angle)*sk+(1-math.cos(angle))*(sk@sk)

def vec(s):
    return np.fromstring(s,sep=" ")

def origin(element):
    o=element.find("origin")
    if o is None: return np.eye(3),np.zeros(3)
    r,p,y=vec(o.get("rpy","0 0 0"))
    X,Y,Z=np.eye(3)
    return rot(Z,y)@rot(Y,p)@rot(X,r),vec(o.get("xyz","0 0 0"))

def vertices(geometry,folder):
    g=geometry[0]
    if g.tag=="box":
        return np.array(list(itertools.product([-.5,.5],repeat=3)))*vec(g.get("size"))
    if g.tag=="cylinder":
        n=32
        r=float(g.get("radius"))/math.cos(math.pi/n)
        return np.array([[r*math.cos(a),r*math.sin(a),z*float(g.get("length"))]
                         for a in np.arange(n)*(2*math.pi/n) for z in (-.5,.5)])
    if g.tag!="mesh": raise ValueError(g.tag)
    p=folder/g.get("filename")
    b=p.read_bytes()
    n=int.from_bytes(b[80:84],"little")
    if len(b)!=84+50*n: raise ValueError(f"Expected binary STL {p}")
    v=np.ndarray((n,3,3),dtype='<f4',buffer=b,offset=96,strides=(50,12,4)).reshape(-1,3)
    return np.unique(v,axis=0)*vec(g.get("scale","1 1 1"))

def key(a,b):
    return tuple(sorted((a,b)))

class Guard:
    def __init__(self,urdf):
        path=Path(urdf)
        tree=ET.parse(path)
        self.chain=[]
        self.skip=set()
        self.body={"world":"world"}
        for j in tree.findall("joint"):
            parent=j.find("parent").get("link")
            link=j.find("child").get("link")
            R,p=origin(j)
            if j.get("type")=="fixed":
                self.body[link]=self.body[parent]
                self.chain.append((link,parent,R,p,None,None,0))
            else:
                m=j.find("mimic")
                i=int((j.get("name") if m is None else m.get("joint")).split("_")[-1])-1
                mul=1 if m is None else float(m.get("multiplier"))
                self.chain.append((link,parent,R,p,vec(j.find("axis").get("xyz")),i,mul))
                self.body[link]=link
                self.skip.add(key(self.body[parent],link))
        self.parts=[]
        for l in tree.findall("link"):
            name=l.get("name")
            for shape in l.findall("collision"):
                R,p=origin(shape)
                v=vertices(shape.find("geometry"),path.parent)@R.T+p
                self.parts.append((name,shape.get("name"),v))
        self.bodies=sorted(set(self.body.values()))
        self.adjacent=set(self.skip)
        # The two bars share the wrist drive and intersect the stock simplified hulls in normal motion.
        self.skip.update({key("right_link6_bar",f"right_link{i}") for i in (5,6)})
        self.pairs=[k for k in itertools.combinations(self.bodies,2) if k not in self.skip]
        self.ij=np.array([(i,j) for i,j in itertools.combinations(range(len(self.parts)),2)
                        if key(self.body[self.parts[i][0]],self.body[self.parts[j][0]]) in self.pairs])
        bounds=np.array([(v.min(0),v.max(0)) for _,_,v in self.parts])
        self.centers=bounds.mean(1)
        self.half=(bounds[:,1]-bounds[:,0])*.5
        self.order=list(self.body)
        self.index=np.array([self.order.index(name) for name,_,_ in self.parts])
        self.margin=.006
        self.tracking_allowance=.00075
        self.active=.021
        self.warm={}

    def frames(self,q):
        self.tf={"world":(np.eye(3),np.zeros(3),[])}
        for name,parent,R,p,axis,i,mul in self.chain:
            A,b,axes=self.tf[parent]
            C,t=A@R,A@p+b
            if i is not None:
                axes=axes+[(i,t,mul*(C@axis))]
                C=C@rot(axis,mul*q[i])
            self.tf[name]=(C,t,axes)
        return self.tf
    def gradient(self,name,x,n):
        grad=np.zeros(7)
        for i,p,a in self.tf[name][2]:
            grad[i]+=np.cross(a,x-p)@n
        return grad

    def evaluate(self,q):
        """Conservative lower bound per nearby convex pair, directional derivative in radian coordinates."""
        tf=self.frames(q)
        Rs=np.array([tf[n][0] for n in self.order])[self.index]
        ts=np.array([tf[n][1] for n in self.order])[self.index]
        c=(Rs@self.centers[...,None]).squeeze(-1)+ts
        r=(abs(Rs)@self.half[...,None]).squeeze(-1)
        ii,jj=self.ij.T
        sep=np.maximum(0,abs(c[ii]-c[jj])-r[ii]-r[jj])
        near=np.einsum('ij,ij->i',sep,sep)<self.active**2
        transformed={}
        rows=[]
        nearest=(self.active,None)
        for i,j in self.ij[near]:
            for k in (i,j):
                if k not in transformed: transformed[k]=self.parts[k][2]@Rs[k].T+ts[k]
            a=self.parts[i][0]
            b=self.parts[j][0]
            n0=self.warm.get((i,j),c[i]-c[j])
            gap,n,pa,pb=separate(transformed[i],transformed[j],n0,self.active)
            self.warm[i,j]=n
            if gap>=self.active:continue
            if gap<nearest[0]:
                nearest=(gap,key(self.body[a],self.body[b]))
            grad=self.gradient(a,pa,n)-self.gradient(b,pb,n)
            if np.linalg.norm(grad)>1e-7:
                rows.append((grad,-5.0*(gap-self.margin-self.tracking_allowance),"self"))
        return rows,nearest

def closest(simplex):
    # Closest point on the convex simplex. Only faces containing the latest support
    # point can improve on the solution of the preceding iteration.
    P=np.array([x[0]-x[1] for x in simplex])
    end=len(P)-1
    best=(P[-1]@P[-1],[end],np.ones(1))
    for size in range(1,min(3,end)+1):
        for ids in itertools.combinations(range(end),size):
            idx=list(ids)+[end]
            D=P[list(ids)]-P[-1]
            try: a=np.linalg.solve(D@D.T,-D@P[-1])
            except np.linalg.LinAlgError: continue
            if min(a)<-1e-9 or a.sum()>1.000000001:continue
            proj=P[-1]+a@D
            dist=proj@proj
            if dist<best[0]:
                best=(dist,idx,np.append(a,1.-a.sum()))
    _,idx,w=best
    active=[simplex[k] for k in idx]
    return active,w@np.array([x[0] for x in active]),w@np.array([x[1] for x in active])

def separate(A,B,initial,cutoff):
    """Gilbert distance search. Only a support-plane lower bound can declare clearance."""
    n=initial/max(np.linalg.norm(initial),1e-12)
    if np.linalg.norm(n)<.9:n=np.array([1.,0.,0.])
    simplex=[]
    bound=-math.inf
    normal=n.copy()
    for _ in range(35):
        a=A[(A@n).argmin()]
        b=B[(B@n).argmax()]
        h=float((a-b)@n)
        if h>bound:bound,normal=h,n.copy()
        if h>=cutoff:return h,n,a,b
        simplex.append((a,b))
        simplex,pa,pb=closest(simplex)
        distance=np.linalg.norm(pa-pb)
        if distance<1e-9 or distance-bound<2e-6:break
        n=(pa-pb)/distance
    return max(0.,bound),normal,pa,pb


