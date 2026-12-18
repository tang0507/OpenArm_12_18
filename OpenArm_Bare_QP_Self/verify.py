"""Audit the supplied trace or a fresh run without Isaac Sim. Needs Python 3 + numpy."""
from pathlib import Path
import csv, json, hashlib, sys
import numpy as np
from compare_ik import compare, lo, hi, URDF

ROOT=Path(__file__).resolve().parent
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):
    return json.loads(p.read_text(encoding="utf-8"))
def check(ok,msg):
    if not ok:
        raise ValueError(msg)
def audit(folder):
    report=read(folder/"integrated_control_report.json")
    traces=read(folder/"integrated_control_trace.json")
    b=read(folder/"baseline.json")
    for field,file in (("model","model/openarm_right_bare.urdf"),("source","OpenArm_Bare_QP.py"),
                       ("layout","simulation_layout.json")):
        check(digest(ROOT/file)==report[field+"_sha256"],"Version differs: "+file)
    names=[f"right_joint_{i}" for i in range(1,8)]
    check(report["joints"]==names,"Joint sequence")
    check(report["modeled_arm"]==[f"right_link{i}" for i in range(1,8)],"envelopes")
    check([j.get("name") for j in URDF.findall("joint") if j.get("type")!="fixed" and j.find("mimic") is None]==names,"URDF inputs")
    for g in URDF.findall(".//mesh"):
        check((ROOT/"model"/g.get("filename")).is_file(),g.get("filename"))
    check(len(b)==185 and max(x["arm_force_n"] for x in b)==0,"baseline contact")
    check(set(traces)==set(report["cases"])=={"avoid_straight","avoid_qp","unmapped","wall_escape","wall_blocked"},"cases")
    summary={}
    for case,rows in traces.items():
        c=report["cases"][case]
        check(len(rows)==c["frame_count"]==(285 if case.startswith("avoid") else 185),case)
        for field in ("q_rad","q_before_rad","tau_nm","target_rad"):
            v=np.array([x[field] for x in rows])
            check(v.shape==(len(rows),7) and np.isfinite(v).all(),case+":"+field)
        check(np.all((lo-1e-5<=v)&(v<=hi+1e-5)),case+" targets outside model limits")
        check(np.allclose([x["time_s"] for x in rows],(np.arange(len(rows))+1)*report["dt"]),case+" time")
        f=np.array([x["arm_force_n"] for x in rows])
        check(abs(max(f)-c["peak_arm_force_n"])<1e-8 and abs(f[-20:].mean()-c["final_mean_force_n"])<1e-8,case+" metrics")
        extra={}
        if case in ("unmapped","wall_escape","wall_blocked"):
            state=np.zeros(7)
            count=0
            trigger=None
            for i,r in enumerate(rows):
                check(r["target_rad"]==b[i]["target_rad"],case+" unexpected pretrigger change")
                state=.6*(np.array(r["tau_nm"])-b[i]["tau_nm"])+.4*state
                check(abs(np.linalg.norm(state)-r["torque_residual_nm"])<1e-8,case+" residual")
                count=count+1 if np.linalg.norm(state)>.035 else 0
                if count>=2:
                    trigger=i
                    break
            check(trigger==c["trigger_frame"],case+" trigger")
            onset=next((i for i,x in enumerate(f) if x>1e-6),None)
            extra=dict(first_force_over_1uN_frame=onset,trigger_frame=trigger,
                       same_targets_as_empty_scene_through_trigger=True,
                       reaction=next((r["state"] for r in rows if r["state"] in ("Torque-guided QP unload","Protective hold")),"none"))
        summary[case]=dict(samples=len(rows),peak_N=float(max(f)),last_20_mean_N=float(np.mean(f[-20:])),**extra)
    return summary

if __name__=="__main__":
    folder=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/"reference"
    print(json.dumps(audit(folder),indent=2))
    print("Physics log checks complete. This is not hardware qualification.")

