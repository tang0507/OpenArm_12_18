"""Postprocess only the positions, reactions and per-collider impulses returned by PhysX."""
from pathlib import Path
import numpy as np, json,csv
HERE=Path(__file__).resolve().parent
def mat(p):
    p=p.astype(float)
    x,y,z,w=(p[:,3:]/np.linalg.norm(p[:,3:],axis=1)[:,None]).T
    R=np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]).transpose(2,0,1)
    return np.concatenate([R,p[:,:3,None]*1000],axis=2)
def analyze(folder,tag):
    d=np.load(folder/(tag+'.npz'))
    shape=np.load(HERE/'Forceps_support.npz')
    settings=json.loads(str(d['params']));hz=settings['hz']
    t=d['rows'][:,0];T=np.arange(len(d['fullF']))/hz;kk=np.rint(t*hz).astype(int)
    hold=(t>=3.6)&(t<=4.7);full=(T>=3.6)&(T<=4.7)
    poses={name:mat(x) for name,x in zip(list(d['links'])+['Instrument'],d['poses'].transpose(1,0,2))}
    tool=poses['Instrument'];palm=poses['palm']
    def floor(m,v):return (m[:,2,:3]@shape[v].T).min(1)+m[:,2,3]-392.15
    z=floor(tool,'instrument')
    low=np.stack([floor(poses['f%d_tip'%i],'tip') for i in range(1,6)],axis=1)
    loop=np.stack([np.linalg.norm(poses[a]@np.r_[np.array(pa)*1000,1]-poses[b]@np.r_[np.array(pb)*1000,1],axis=1) for a,b,pa,pb in json.loads(str(shape['loops']))])
    tilt=np.degrees(np.arccos(np.clip(tool[:,2,2],-1,1)))
    rel=np.einsum('nji,nj->ni',palm[:,:,:3],tool[:,:,3]-palm[:,:,3])
    move=rel-rel[np.argmin(abs(t-2.58))]
    drift=rel-rel[np.argmin(abs(t-3.60))]
    F=d['fullF'];N=np.linalg.norm(F,axis=2);TT=np.linalg.norm(d['fullT'],axis=2)
    normal=np.zeros((len(T),5,2));unknown=set()
    for frame,name,fn in d['reports']:
        if name=='/Tray':continue
        if not name.startswith('/A725Mounted/f') or '_tip/' not in name:
            unknown.add(name);continue
        idx=int(name.split('/')[2][1])-1
        if not name.endswith('cap') and 'wedge' not in name:unknown.add(name);continue
        normal[int(frame),idx,int(name.endswith('cap'))]+=float(fn)
    fn=normal.sum(1)
    vert=np.zeros((len(t),2))
    for j,pts in enumerate([d['points'],d['frictions']]):
        if not len(pts): continue
        valid=pts[pts[:,1]<=5]
        np.add.at(vert[:,j],np.rint(valid[:,0]*120).astype(int),valid[:,5]*valid[:,8] if j==0 else valid[:,7])
    touch=fn>.005
    ti=lambda mask:float(T[np.argmax(mask)]) if np.any(mask) else None
    both=np.all(touch,axis=1)
    err=np.linalg.norm(palm[:,:,3]-1000*d['goals'][:,:3],axis=1)
    result=dict(file=tag,physics_Hz=hz,hold_s=[3.6,4.7],mass_kg=.062,gravity_m_s2=9.81,
        minimum_visual_bottom_clearance_mm=float(z[hold].min()),settled_visual_bottom_mm=float(np.median(z[(t>.3)&(t<1.0)])),
        minimum_lift_from_settled_mm=float(z[hold].min()-np.median(z[(t>.3)&(t<1.0)])),
        minimum_origin_rise_mm=float(tool[hold,2,3].min()-np.median(tool[(t>.3)&(t<1.0),2,3])),
        max_tilt_from_world_deg=float(tilt[hold].max()),tray_reaction_peak_hold_N=float(N[full,5].max()),
        tray_reaction_before_N=float(N[(T>.4)&(T<1.),5].mean()),
        tray_reaction_last_0p2s_N=float(N[T>T[-1]-.2,5].mean()),
        all_five_contact_fraction=float((N[full,:5]>.005).all(1).mean()),
        nail_pad_simultaneous_fraction=float(both[full].mean()),force_threshold_N=.005,
        first_nail_s=ti(touch[:,0]),first_pad_s=ti(touch[:,1]),
        tray_unloaded_s=ti((T>2.58)&(N[:,5]<.005)),
        mean_normal_load_N_by_finger_F1_to_F5=dict(nail=normal[full,:,0].mean(0).tolist(),pad=normal[full,:,1].mean(0).tolist()),
        mean_upward_normal_N=float(vert[hold,0].mean()),mean_upward_friction_N=float(vert[hold,1].mean()),
        weight_N=.062*9.81,other_contact_paths=sorted(unknown),max_fingertip_tray_N=float(TT.max()),
        min_visual_fingertip_clearance_mm=float(low.min()),max_hand_loop_error_mm=float(loop.max()),
        max_hand_relative_translation_from_lift_mm=float(np.linalg.norm(move[hold],axis=1).max()),
        max_hand_relative_translation_during_hold_mm=float(np.linalg.norm(drift[hold],axis=1).max()),
        max_IK_target_residual_mm=float(d['ik_error_m']*1000),max_dynamic_palm_error_mm=float(err.max()),
        released_at_end=bool(N[-1,5]>.3 and N[-1,:5].max()<.005) if T[-1]>7. else None)
    samples=np.c_[t,z,tilt,N[kk,5],fn[kk],vert,move,err,N[kk,:5],d['rows'][:,2:7],low.min(1),TT[kk].max(1)]
    header='time_s,bottom_above_tray_mm,tilt_deg,tray_reaction_N,nail_normal_sum_N,pad_normal_sum_N,vertical_normal_N,vertical_friction_N,relative_x_mm,relative_y_mm,relative_z_mm,palm_error_mm,F1_N,F2_N,F3_N,F4_N,F5_N,M1_deg,M2_deg,M3_deg,M4_deg,M5_deg,min_tip_height_mm,tip_tray_peak_N'
    np.savetxt(folder/(tag+'_trace.csv'),samples,fmt='%.7f',header=header,comments='',delimiter=',')
    return result
def summarize(folder=HERE):
    reports=[analyze(folder,tag) for tag in ['A725_Forceps','OpenControl','Fine'] if (folder/(tag+'.npz')).is_file()]
    (folder/'Forceps_results.json').write_text(json.dumps(reports,indent=2),encoding='utf8')
    print(json.dumps(reports[0],indent=2))
    return reports
if __name__=='__main__':summarize()
