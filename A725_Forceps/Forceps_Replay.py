"""Build an inspection-only replay of the measured PhysX poses. No dynamics are run here."""
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom as G,UsdPhysics as P,UsdLux,Gf,Vt
OUT=Path(__file__).resolve().parent
def vec(x):return Gf.Vec3d(*map(float,x))
def build(out=OUT):
 d=np.load(out/'A725_Forceps.npz');names=list(d['links'])+['Instrument']; poses=d['poses'];n=len(poses)
 src=Usd.Stage.Open(str(out/'A725_Forceps_Physics.usdc'))
 s=Usd.Stage.CreateNew(str(out/'A725_Forceps_Replay.usdc'))
 G.SetStageMetersPerUnit(s,1);G.SetStageUpAxis(s,G.Tokens.z)
 s.SetTimeCodesPerSecond(120);s.SetFramesPerSecond(30);s.SetStartTimeCode(0);s.SetEndTimeCode(n-1)
 top=G.Xform.Define(s,'/Recorded');s.SetDefaultPrim(top.GetPrim())
 top.GetPrim().SetDocumentation('Pose samples from Isaac Sim PhysX at 120 Hz. Use the simulation script for new trials.')
 c=G.XformCache()
 for i,key in enumerate(names):
  path='/Recorded/'+key
  source='/Instrument' if key=='Instrument' else ('/openarm_v2/' if key.startswith(('world','right_','left_')) else '/A725Mounted/')+key
  prim=src.GetPrimAtPath(source)
  assert prim and prim.HasAPI(P.RigidBodyAPI),source
  b=G.Xform.Define(s,path)
  tr=b.AddTranslateOp();ori=b.AddOrientOp()
  prev=None
  for k,p in enumerate(poses[:,i]):
   q=p[3:]/np.linalg.norm(p[3:])
   if prev is not None and q@prev<0:q=-q
   prev=q
   quat=Gf.Quatf(float(q[3]),Gf.Vec3f(*map(float,q[:3])))
   if k==0:tr.Set(vec(p[:3]));ori.Set(quat)
   tr.Set(vec(p[:3]),k);ori.Set(quat,k)
  inv=c.GetLocalToWorldTransform(prim).GetInverse()
  count=0
  for v in Usd.PrimRange(prim,Usd.TraverseInstanceProxies()):
   if not v.IsA(G.Mesh) or v.HasAPI(P.CollisionAPI):continue
   if source.startswith('/openarm_v2') and '/visuals/' not in str(v.GetPath()):continue
   name=v.GetParent().GetName()
   g=G.Mesh(v);m=G.Mesh.Define(s,path+'/geom_%02d'%count)
   m.AddTransformOp().Set(c.GetLocalToWorldTransform(v)*inv)
   for a in ['Points','FaceVertexCounts','FaceVertexIndices','Normals','Extent','Orientation']:
    attr=getattr(g,'Get'+a+'Attr')()
    if attr.HasAuthoredValueOpinion():getattr(m,'Create'+a+'Attr')(attr.Get())
   if g.GetNormalsAttr().HasAuthoredValueOpinion():m.SetNormalsInterpolation(g.GetNormalsInterpolation())
   m.CreateSubdivisionSchemeAttr('none')
   m.CreateDoubleSidedAttr(True)
   col=(.51,.56,.61)
   if key=='Instrument':col=(.16,.31,.50)
   elif 'black' in name:col=(.068,.091,.124)
   elif 'white' in name:col=(.74,.78,.8)
   elif 'dark' in name:col=(.23,.27,.31)
   elif 'cc1a14' in name:col=(.65,.075,.035)
   if source.startswith('/A725Mounted/'):
    colors=g.GetDisplayColorAttr().Get()
    if key.endswith('_tip') and g.GetDisplayColorPrimvar().GetInterpolation()=='uniform':
     vtx=np.array(g.GetPointsAttr().Get())
     f=np.array(g.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
     nail=(vtx[f,1].max(axis=1)>.0428)&(np.abs(vtx[f,0]).max(axis=1)<.00362)
     rgb=np.array(colors);rgb[nail]=[.98,.29,.05];colors=Vt.Vec3fArray.FromNumpy(rgb.astype('f'))
    m.CreateDisplayColorAttr(colors)
    m.GetDisplayColorPrimvar().SetInterpolation(g.GetDisplayColorPrimvar().GetInterpolation())
   else:m.CreateDisplayColorAttr([Gf.Vec3f(*col)])
   count+=1
  assert count,key
 tray=G.Cube.Define(s,'/Recorded/Tray');tray.CreateSizeAttr(1.)
 tray.AddTranslateOp().Set(Gf.Vec3d(.4365,-.38,.38615))
 tray.AddScaleOp().Set(Gf.Vec3f(.225,.28,.012))
 tray.CreateDisplayColorAttr([Gf.Vec3f(.036,.145,.19)])
 UsdLux.DomeLight.Define(s,'/Sky').CreateIntensityAttr(605)
 key=UsdLux.DistantLight.Define(s,'/Key');key.CreateIntensityAttr(1520);key.AddRotateXYZOp().Set(Gf.Vec3f(28,-32,-20));key.CreateAngleAttr(8.)
 G.Scope.Define(s,'/Views')
 def cam(name,eye,target,focal,near=.001):
  view=G.Camera.Define(s,'/Views/'+name)
  view.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(vec(eye),vec(target),Gf.Vec3d(0,0,1)).GetInverse())
  view.CreateFocalLengthAttr(focal);view.CreateClippingRangeAttr(Gf.Vec2f(near,6.))
  view.CreateHorizontalApertureAttr(36.0);view.CreateVerticalApertureAttr(20.25)
 cam('Arm',(.96,-1.55,.84),(.215,-.245,.535),63)
 cam('Hand',(.855,-.68,.565),(.412,-.38,.455),59)
 cam('Grip',(.781,-.504,.457),(.435,-.38,.430),62)
 cam('End',(.449,-.595,.433),(.436,-.4147,.421),87)
 cam('Side',(.692,-.39,.44),(.436,-.378,.424),47)
 cam('Contact',(.441,-.577,.429),(.436,-.4147,.4275),141)
 cam('Under',(.472,-.405,.12),(.436,-.38,.416),53,.279)
 s.GetRootLayer().Save()
 print('REPLAY',len(names),n,flush=True)
if __name__=='__main__':build()
