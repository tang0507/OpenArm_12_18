"""Offline check of the four PhysX self-contact trials. Requires numpy, has no ROS or actuator interface."""
import sys, json, hashlib
import numpy as np
from pathlib import Path
from self_guard import Guard
BASE=Path(__file__).resolve().parent
def require(ok,msg):
    if not ok:raise ValueError(msg)
def audit_self(folder):
    g=Guard(BASE/"model/openarm_right_bare.urdf")
    info=json.loads((folder/"self_report.json").read_text())
    data=json.loads((folder/"self_trace.json").read_text())
    report=json.loads((folder/"integrated_control_report.json").read_text())
    require(info["enabled"] and info["baseline_contacts"]==0,"articulation or baseline")
    require(info["guard_sha256"]==hashlib.sha256((BASE/"self_guard.py").read_bytes()).hexdigest(),"guard version")
    require(len(g.pairs)==34 and len(g.parts)==65 and info["pairs"]==[list(z) for z in g.pairs],"collision policy")
    require(len(info["adjacent"])==9 and len(info["wrist_exceptions"])==2,"exceptions")
    require(all(x["self_contact_frames"]==0 for x in report["cases"].values()),"self contact in original tests")
    require(set(data)=={f"self_{k}_{j}" for k in ("column","fold") for j in ("raw","qp")},"missing trials")
    for tag,rows in data.items():
        g.warm.clear()
        r=info["tests"][tag]
        q=np.array([x["q_rad"] for x in rows])
        require(len(rows)==r["frames"] and q.shape==(len(rows),7) and np.isfinite(q).all(),tag)
        hits=[x["frame"] for x in rows if x["self_contact_pairs"]]
        require(r["first_contact_frame"]==(hits[0] if hits else None),"contact timing")
        require(all(x["frame"]==i and abs(x["time_s"]-(i+1)/60)<1.e-8 for i,x in enumerate(rows)),tag)
        require(np.allclose(q[:-1],[x["q_before_rad"] for x in rows[1:]],atol=1.e-7),"sample alignment")
        # Check selected frames independently of the search warm start, including the closest approach.
        indices=sorted(set(range(0,len(rows),25))|{int(np.argmin([x["self_gap_bound_m"] for x in rows])),len(rows)-1})
        for t in indices:
            _,(dist,_)=g.evaluate(rows[t]["q_before_rad"])
            require(abs(dist-rows[t]["self_gap_bound_m"])<.0001,tag+" geometry check")
        if tag.endswith("_qp"):
            require(not hits and r["steps_limited"]>0 and r["min_gap_bound_m"]>0,"guard did not prevent contact")
            require(r["qp_violation_peak"]<=.002,"QP feasibility")
            raw=info["tests"][tag[:-2]+"raw"]
            require(r["desired_end_rad"]==raw["desired_end_rad"],"comparison endpoint")
            require(r["min_gap_bound_m"]>raw["min_gap_bound_m"],"clearance gain")
        if tag=="self_column_raw":
            require(hits and r["peak_self_normal_load_n"]>0,"positive contact control failed")
        print(tag,"contact frames",len(hits),"min estimated gap mm",round(r["min_gap_bound_m"]*1000,3))
    return True
if __name__=="__main__":
    audit_self(Path(sys.argv[1]) if len(sys.argv)>1 else BASE/"reference")

