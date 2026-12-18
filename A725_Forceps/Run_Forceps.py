"""OpenArm right arm with a rigidly mounted A725 five-drive hand.
The requested palm path is solved at 100 Hz and interpolated in joint space.
Only the robot is initialized and driven. The forceps are a free massive body.
The measured poses are written for inspection after each simulation.
"""
import traceback,sys,math
from pathlib import Path
out=Path(__file__).resolve().parent
work=out/'Rerun'
work.mkdir(exist_ok=True)
checks='--checks' in sys.argv
from isaacsim import SimulationApp
app=SimulationApp({"headless":True,"disable_viewport_updates":True,"width":64,"height":64,"anti_aliasing":0})
import omni.kit.app
for ext in ('omni.physx','omni.physics.tensors'):
 omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate(ext,True)
import omni.physx,omni.physics.tensors as tensors
from pxr import Usd,UsdUtils,UsdGeom as G,UsdPhysics as P,PhysxSchema as S,Gf
import numpy as np,json
sim=omni.physx.get_physx_simulation_interface()
cache=UsdUtils.StageCache.Get()

from xml.etree import ElementTree
SOURCE=out/"OpenArm_IK_chain.urdf"
urdf = ElementTree.parse(SOURCE)
by_child = {joint.find("child").get("link"): joint for joint in urdf.findall("joint")}

def rotation(axis, angle):
    x, y, z = axis
    skew = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + math.sin(angle) * skew + (1 - math.cos(angle)) * (skew @ skew)

def rpy(angles):
    roll, pitch, yaw = angles
    x, y, z = np.eye(3)
    return rotation(z, yaw) @ rotation(y, pitch) @ rotation(x, roll)

def chain_to(link):
    chain = []
    while link in by_child:
        joint = by_child[link]
        origin = joint.find("origin")
        translation = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        orientation = rpy(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))
        axis = joint.find("axis")
        axis = np.fromstring(axis.get("xyz"), sep=" ") if joint.get("type") == "revolute" else None
        chain.append((translation, orientation, axis))
        link = joint.find("parent").get("link")
    return chain[::-1]

chains = [chain_to("right_link7")+[(np.array([.00115,.0002,.0476]),rotation([1,0,0],math.pi/2),None)]]
limits = np.array([[[float(by_child[f"right_link{i}"].find("limit").get(v)) for v in ("lower","upper")]for i in range(1,8)]])

def kinematics(side, q):
    p, frame = np.zeros(3), np.eye(3)
    pivots, axes = [], []
    for translation, orientation, axis in chains[side]:
        p = p + frame @ translation
        frame = frame @ orientation
        if axis is not None:
            pivots.append(p)
            axes.append(frame @ axis)
            frame = frame @ rotation(axis, q[len(axes) - 1])
    return p, frame, np.vstack((np.cross(axes, p - pivots).T, np.array(axes).T))

def rotation_error(current, target):
    relative = target @ current.T
    angle = math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1)))
    axis_sine = 0.5 * np.cross(current.T, target.T).sum(axis=0)
    if angle < 1e-5:
        return axis_sine
    if math.pi - angle < 1e-4:
        _, axes = np.linalg.eigh((relative + relative.T) * 0.5)
        axis = axes[:, -1]
        return angle * (axis if np.dot(axis, axis_sine) >= 0 else -axis)
    return axis_sine * (angle / math.sin(angle))

def solve(side, target_p, target_R, seed):
    q = seed.copy()
    lo, hi = limits[side].T
    weight = 0.20
    for _ in range(90):
        p, R, J = kinematics(side, q)
        dx = target_p - p
        dw = rotation_error(R, target_R)
        if np.linalg.norm(dx) < 0.000001 and np.linalg.norm(dw) < 0.000005:
            return q
        J[3:] *= weight
        delta = J.T @ np.linalg.solve(J @ J.T + 0.015**2 * np.eye(6), np.r_[dx, weight * dw])
        q = np.clip(q + np.clip(delta, -0.12, 0.12), lo, hi)
    return None



from pxr import Sdf,UsdShade as U,PhysicsSchemaTools
hand='/A725Mounted'
root='/openarm_v2/root_joint'
obj='/Instrument'
tips=[hand+'/f%d_tip'%j for j in range(1,6)]
base=np.array([.352,-.380,.39215])
rot=rotation([0,0,1],-np.pi/2)
def addv(pos):
 return Gf.Vec3d(*map(float,pos))
def smooth(u):
 u=min(1.,max(0.,u))
 return u*u*(3-2*u)
# A source USD copy keeps the flange and closed-chain mechanisms intact.
def make(c):
 s=Usd.Stage.Open(Usd.Stage.Open(str(out/'OpenArm_A725_Right.usd')).Flatten())
 phys=P.Scene.Get(s,'/Physics')
 phys.CreateGravityMagnitudeAttr().Set(9.81)
 scene=S.PhysxSceneAPI.Apply(phys.GetPrim())
 scene.CreateEnableGPUDynamicsAttr().Set(False)
 scene.CreateBroadphaseTypeAttr().Set('MBP')
 scene.CreateSolverTypeAttr().Set('TGS')
 scene.CreateTimeStepsPerSecondAttr().Set(c['hz'])
 scene.CreateEnableCCDAttr().Set(True)
 art=S.PhysxArticulationAPI.Apply(s.GetPrimAtPath(root))
 art.CreateSolverPositionIterationCountAttr().Set(c['it'])
 art.CreateSolverVelocityIterationCountAttr().Set(6)
 art.CreateEnabledSelfCollisionsAttr().Set(False)
 for p in s.Traverse():
  if p.HasAPI(P.RigidBodyAPI):S.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr().Set(True)
  if p.GetName().startswith('right_joint_') and p.IsA(P.RevoluteJoint):
   d=P.DriveAPI.Apply(p,'angular')
   d.CreateStiffnessAttr().Set(c['kp'])
   d.CreateDampingAttr().Set(c['kd'])
 # Replace only the coarse distal hull. Cap is the rounded pad.
 # The five wedge pieces preserve the profile of the original mechanical nail.
 if c['split']:
  n=Usd.Stage.Open(str(out/'A725_Nail_Collision.usda'))
  for path in tips:
   s.RemovePrim(path+'/tip_h0')
   for p in n.GetDefaultPrim().GetChildren():
    Sdf.CopySpec(n.GetRootLayer(),p.GetPath(),s.GetRootLayer(),path+'/'+p.GetName())
 tray=G.Cube.Define(s,'/Tray')
 tray.CreateSizeAttr(1.)
 tray.AddTranslateOp().Set(addv(base+[.0845,0,-.006]))
 tray.AddScaleOp().Set(Gf.Vec3f(.225,.28,.012))
 tray.CreateDisplayColorAttr([Gf.Vec3f(.025,.23,.29)])
 P.CollisionAPI.Apply(tray.GetPrim())
 t=G.Xform.Define(s,obj)
 t.GetPrim().GetReferences().AddReference((out/'big_forceps/big_forceps.usda').as_posix())
 assert t.GetPrim().HasAPI(P.RigidBodyAPI)
 assert not P.RigidBodyAPI(t).GetKinematicEnabledAttr().Get()
 S.PhysxRigidBodyAPI.Apply(t.GetPrim()).CreateSleepThresholdAttr().Set(0.)
 assert abs(P.MassAPI(t).GetMassAttr().Get()-.062)<1e-6
 t.AddTranslateOp().Set(addv(base+rot@np.array([-c['x']*.001,.0845+c['dy']*.001,.0058])))
 t.AddRotateZOp().Set(-90.+c['yaw'])
 for path,mu in [('finger',c['mu']),('tray',.35)]:
  mat=U.Material.Define(s,'/Contact/'+path)
  m=P.MaterialAPI.Apply(mat.GetPrim())
  m.CreateDynamicFrictionAttr(mu);m.CreateStaticFrictionAttr(mu+.1);m.CreateRestitutionAttr(0)
 for p in s.Traverse():
  name=str(p.GetPath())
  if p.IsA(P.Joint):
   assert not any(str(path).startswith(obj) for path in P.Joint(p).GetBody0Rel().GetTargets()+P.Joint(p).GetBody1Rel().GetTargets())
  if p.HasAPI(P.CollisionAPI) and name.startswith((hand,obj,'/Tray')):
   cl=S.PhysxCollisionAPI.Apply(p);cl.CreateRestOffsetAttr().Set(0.);cl.CreateContactOffsetAttr().Set(c['offset'])
   if not name.startswith(obj):
    U.MaterialBindingAPI.Apply(p).Bind(U.Material.Get(s,'/Contact/'+('tray' if name=='/Tray' else 'finger')),materialPurpose='physics')
 for path in [obj,'/Tray',*tips]:S.PhysxContactReportAPI.Apply(s.GetPrimAtPath(path)).CreateThresholdAttr().Set(0.)
 return s
def path_at(t,c):
 down=smooth((t-1.15)/.86)
 lift=smooth((t-2.58)/.78)-smooth((t-4.8)/.78)
 back=smooth((t-6.08)/.72)
 z=c['z']+(c['start']-c['z'])*(1-down+back)+c['lift']*lift
 angle=54*smooth((t-.12)/1.0)+(c['close']-54)*smooth((t-1.54)/.76)
 angle-=(c['close']-53)*smooth((t-5.78)/.63)
 angle-=23*smooth((t-7.18)/.54)
 xy=base[:2]+np.array([c.get('dx_mm',0.),c.get('dy_mm',0.)])*.001*lift
 return np.array([*xy,base[2]+z*.001]),(0. if c.get("open_only") else angle)
# Keep the dorsal surface horizontal. The redundant IK solution at the
# previous waypoint seeds the next 10 ms Cartesian waypoint.
def plan(c):
 q=np.deg2rad([56,47,-84,31,-85,28,-20])
 cmds=[];errors=[]
 for t in np.arange(0,c['duration']+.02,.01):
  pt,angle=path_at(t,c)
  q=solve(0,pt,rot,q)
  if q is None: raise RuntimeError('IK at %.3f'%t)
  cmds.append(q.copy()); errors.append(np.linalg.norm(kinematics(0,q)[0]-pt))
 return np.array(cmds),max(errors)
def single(overrides):
 c=dict(tag='A725_Forceps',hz=600,it=64,kp=9800.,kd=195.,offset=.00003,split=True,mu=.55,x=3.,dy=0.,yaw=0.,start=130.,z=98.65,close=62.98,lift=32.,duration=7.9)
 c.update(overrides); tag=c['tag']
 print('START',c,flush=True)
 dt=1./c['hz']
 cmds,err=plan(c)
 s=make(c);sid=cache.Insert(s)
 try:
  assert sim.attach_stage(sid.ToLongInt())
  sim.simulate(dt,0.);sim.fetch_results()
  sv=tensors.create_simulation_view('numpy',stage_id=sid.ToLongInt(),backend='physx')
  a=sv.create_articulation_view(root);o=sv.create_rigid_body_view(obj)
  assert a.count==o.count==1
  names=list(a.shared_metatype.dof_names);links=list(a.shared_metatype.link_names)
  assert all(name in links for name in ('palm','right_link7','f4_tip'))
  arm=[names.index('right_joint_'+str(k)) for k in range(1,8)]
  ids=[names.index('motor_'+str(k)) for k in range(1,6)]
  idx=np.array([0],dtype=np.uint32)
  tg=a.get_dof_position_targets().copy()
  tg[0,arm]=cmds[0]
  # Set the initial configuration of the robot once. Subsequent steps
  # change only drive targets. No instrument pose or force is commanded.
  actual=a.get_dof_positions().copy()
  actual[0,arm]=cmds[0]
  for name,sign in [('right_link6_crank_joint',1),('right_link6_bar_joint',-1)]:
   if name in names:actual[0,names.index(name)]=cmds[0,5]*sign
  a.set_dof_positions(actual,idx)
  a.set_dof_velocities(np.zeros_like(actual),idx)
  a.set_dof_position_targets(tg,idx)
  contact=sv.create_rigid_contact_view(obj,filter_patterns=tips+['/Tray'],max_contact_data_count=512)
  table=sv.create_rigid_contact_view('/Tray',filter_patterns=tips)
  assert contact.sensor_count==1 and contact.filter_count==6
  rows=[];pose=[];qs=[];points=[];frictions=[];F=[];T=[];goals=[]
  reports=[];paths={}
  def path(id):
   if id not in paths:paths[id]=str(PhysicsSchemaTools.intToSdfPath(id))
   return paths[id]
  for k in range(int(c['duration']*c['hz'])+1):
   t=k*dt
   xyz,deg=path_at(t,c)
   i=int(t*100);f=t*100-i
   tg[0,arm]=cmds[i]*(1-f)+cmds[i+1]*f
   tg[0,ids]=np.deg2rad(deg)
   a.set_dof_position_targets(tg,idx)
   sim.simulate(dt,t+dt);sim.fetch_results()
   fi=contact.get_contact_force_matrix(dt)[0].copy()
   ft=table.get_contact_force_matrix(dt)[0].copy()
   F.append(fi);T.append(ft)
   if c.get('reports',True):
    headers,data=sim.get_contact_report()
    for h in headers:
     if not h.num_contact_data:continue
     ca,cb=path(h.collider0),path(h.collider1)
     if ca.startswith('/Instrument/'):other=cb
     elif cb.startswith('/Instrument/'):other=ca
     else:continue
     for r in range(h.contact_data_offset,h.contact_data_offset+h.num_contact_data):
      imp=data[r].impulse
      n=(imp.x**2+imp.y**2+imp.z**2)**.5/dt
      if n>1e-6:reports.append((k,other,n))
   if k%max(1,int(c['hz']/120)):continue
   def detail(arr,record):
    vals,pts,counts,starts=arr[0],arr[1],arr[-2],arr[-1]
    for j in range(6):
     start=int(starts[0,j]);end=start+int(counts[0,j])
     for z in range(start,end):
      v=np.ravel(vals[z])
      if np.linalg.norm(v)<1.e-6:continue
      if len(arr)==6:record.append([t,j+1,*pts[z],v[0],*arr[2][z],*np.ravel(arr[3][z])])
      else:record.append([t,j+1,*pts[z],*v])
   detail(contact.get_contact_data(dt),points)
   if hasattr(contact,'get_friction_data'):detail(contact.get_friction_data(dt),frictions)
   q=a.get_dof_positions()[0].copy();p=a.get_link_transforms()[0].copy();x=o.get_transforms()[0].copy()
   palm=p[links.index('palm')]
   row=[t,deg,*np.rad2deg(q[ids]),*((palm[:3]-base)*1000),*((x[:3]-base)*1000),*np.linalg.norm(fi,axis=1)]
   rows.append(row);pose.append(np.vstack([p,x]));qs.append(q);goals.append(np.r_[xyz,tg[0,arm]])
   if k%(c['hz']//2)==0:print(tag,np.round(row,3),flush=True)
   assert np.isfinite(p).all()
  print('REPORTS',len(reports),set(r[1] for r in reports),flush=True)
  np.savez_compressed(work/(tag+'.npz'),reports=reports,points=points,frictions=frictions,fullF=F,fullT=T,goals=goals,rows=rows,poses=pose,angles=qs,links=links,names=names,params=json.dumps(c),ik_error_m=err)
  if c.get('export'):s.Export(str(work/(tag+'_Physics.usdc')))
 finally:
  sim.detach_stage();cache.Erase(sid)


if __name__=='__main__':
 try:
  single(dict(tag='A725_Forceps',export=True))
  if checks:
   single(dict(tag='OpenControl',duration=4.8,open_only=True))
   single(dict(tag='Fine',duration=4.8,hz=1200))
  import runpy
  runpy.run_path(str(out/'Forceps_Metrics.py'))['summarize'](work)
  runpy.run_path(str(out/'Forceps_Replay.py'))['build'](work)
  print('Finished. Results are in',work,flush=True)
 except Exception:
  traceback.print_exc()
  app.close()
  raise
 app.close()
