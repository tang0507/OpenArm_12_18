"""Offline, kinematic comparisons at a logged contact. No hardware or physics commands."""
from pathlib import Path
from xml.etree import ElementTree
import sys, math, json
import numpy as np

ROOT=Path(__file__).resolve().parent
URDF=ElementTree.parse(ROOT/"model/openarm_right_bare.urdf")
by_child={j.find("child").get("link"):j for j in URDF.findall("joint")}
def rot(axis,t):
    x,y,z=axis
    K=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3)+math.sin(t)*K+(1-math.cos(t))*K@K

def load_chain():
    link="right_link7"
    chain=[]
    while link in by_child:
        j=by_child[link]
        o=j.find("origin")
        xyz=np.fromstring(o.get("xyz"),sep=" ")
        r,p,y=np.fromstring(o.get("rpy"),sep=" ")
        xaxis,yaxis,zaxis=np.eye(3)
        R=rot(zaxis,y)@rot(yaxis,p)@rot(xaxis,r)
        ax=limits=None
        if j.get("type")=="revolute":
            ax=np.fromstring(j.find("axis").get("xyz"),sep=" ")
            limits=[float(j.find("limit").get(k)) for k in ("lower","upper")]
        chain.append((xyz,R,ax,limits))
        link=j.find("parent").get("link")
    return chain[::-1]
chain=load_chain()
lo,hi=np.array([a[-1] for a in chain if a[2] is not None]).T
def fk(q):
    p=np.zeros(3)
    R=np.eye(3)
    pivots,axes=[],[]
    for xyz,frame,ax,_ in chain:
        p=p+R@xyz
        R=R@frame
        if ax is not None:
            pivots.append(p.copy())
            axes.append(R@ax)
            R=R@rot(ax,q[len(axes)-1])
    # Center of visible flange face in the bare wrist mesh, parallel local axes.
    p=p+R@np.array([.00115,.00020,.04910])
    J=np.vstack((np.cross(axes,p-pivots).T,np.array(axes).T))
    return p,R,J,pivots[3]

def compare(folder,case):
    report=json.loads((folder/"integrated_control_report.json").read_text())
    rows=json.loads((folder/"integrated_control_trace.json").read_text())[case]
    ref=json.loads((folder/"baseline.json").read_text())
    t=report["cases"][case]["trigger_frame"]
    if t is None:
        raise ValueError("No trigger to examine")
    q=np.array(rows[t]["q_rad"])
    p,R,J,e=fk(q)
    # Same six-dimensional task, orientation weight 0.20 m/rad, regularizer 0.015.
    W=np.diag([1.,1.,1.,.20,.20,.20])
    A=W@J
    lam=.015
    b=W@np.array([.005,0,0,0,0,0])
    dls=A.T@np.linalg.solve(A@A.T+lam**2*np.eye(6),b)
    qp=np.linalg.solve(A.T@A+lam**2*np.eye(7),A.T@b)
    dt=report["dt"]
    assert np.max(abs(qp))<.95 and np.all((lo<=q+dt*qp)&(q+dt*qp<=hi))
    assert np.max(abs(qp-dls))<1e-10
    # Separate diagnostic: largest achievable instantaneous unloading in ker(J).
    # It uses ONLY synchronized torque differences from the last two samples.
    g=-np.mean([np.array(rows[i]["tau_nm"])-ref[i]["tau_nm"] for i in (t-1,t)],axis=0)
    g/=np.linalg.norm(g)
    rank=int(np.linalg.matrix_rank(J))
    N=np.linalg.svd(J,full_matrices=True)[2][rank:].T
    projected=N@(N.T@g)
    # For fixed ||dq||<=0.43, g.T dq is maximized along this projection.
    # Show also the least-squares projection of the original preference.
    v=.43*projected
    assert np.linalg.norm(J@v)<1e-10
    assert np.all((lo<=q+dt*v)&(q+dt*v<=hi))
    p1,R1,_,e1=fk(q+dt*v)
    return dict(case=case,frame=t,rank=rank,free_dimensions=7-rank,
                sample_q_rad=q.tolist(),dls_rad_s=dls.tolist(),unconstrained_qp_rad_s=qp.tolist(),
                largest_difference_rad_s=float(max(abs(qp-dls))),
                fixed_pose_projected_preference_rad_s=v.tolist(),
                projection_norm_ratio=float(np.linalg.norm(projected)),
                elbow_pivot_one_step_mm=float(np.linalg.norm(e1-e)*1000),
                flange_one_step_mm=float(np.linalg.norm(p1-p)*1000),
                flange_one_step_deg=math.degrees(math.acos(float(np.clip((np.trace(R1@R.T)-1)/2,-1,1)))),
                scope="Local tangent estimate only. No physical force relief, path feasibility or safety claim.")
# Same waypoint tracking objective before and after the joint velocity projection.
def check_avoid(folder):
    r=json.loads((folder/"integrated_control_report.json").read_text())
    z=json.loads((folder/"integrated_control_trace.json").read_text())["avoid_qp"]
    start=np.deg2rad([0,24,0,40,0,0,0])
    goal=start.copy()
    goal[0]=-1.27
    offset=np.array(r["waypoint_rad"])-(start+goal)*.5
    first,last=start+offset,goal+offset
    q=start.copy()
    diffs=[]
    for x in z:
        a=np.clip(x['frame']*.65/135,0.,1.)
        a=a*a*(3-2*a)
        if a<.28:
            mid=start+a/.28*(first-start)
        elif a<.73:
            mid=first+(a-.28)/.45*(last-first)
        else:
            mid=last+(a-.73)/.27*(goal-last)
        nominal=5*(mid-q)
        cmd=np.array(x["target_rad"])
        diffs.append(float(np.max(abs((cmd-q)/r['dt']-nominal))))
        q=cmd
    return dict(frames=len(diffs),frames_changed_over_1e_6_rad_s=sum(e>1e-6 for e in diffs),
                max_component_change_rad_s=max(diffs),
                scope="Waypoint tracker vs recorded command including QP, limits and clipping. No camera.")

if __name__=="__main__":
    folder=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/"reference"
    print(json.dumps(dict(ik=compare(folder,"unmapped"),route=check_avoid(folder)),indent=2,allow_nan=False))


