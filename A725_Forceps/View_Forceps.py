"""Isaac Sim viewer for a recorded dynamic seven-axis pick. Use Run_Forceps_Physics.cmd to simulate again."""
from pathlib import Path
import time,sys,json
from isaacsim import SimulationApp
HERE=Path(__file__).resolve().parent
if '--rerun' in sys.argv: HERE=HERE/'Rerun'
once='--once' in sys.argv
sys.argv=[arg for arg in sys.argv if arg not in ('--rerun','--once')]
if not (HERE/'A725_Forceps_Replay.usdc').is_file():
 raise SystemExit('Replay missing. Run ./openarm.sh sim first.')
app=SimulationApp({"headless":False,"hide_ui":False,"width":1280,"height":720,
                   "window_width":1560,"window_height":980,"multi_gpu":False,"anti_aliasing":2,
                   "extra_args":["--/app/vulkan=false"] if sys.platform=="win32" else []})
import omni.usd,omni.timeline,omni.ui as ui
import numpy as np
from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
from pxr import Sdf, Gf
ctx=omni.usd.get_context()
ctx.open_stage((HERE/'A725_Forceps_Replay.usdc').as_posix())
for i in range(30):app.update()
timeline=omni.timeline.get_timeline_interface()
timeline.pause()
# Clip only the tray in the inspection view from below.
under=ctx.get_stage().GetPrimAtPath('/Views/Under')
under.GetAttribute('xformOp:transform').Set(Gf.Matrix4d().SetLookAt(
 Gf.Vec3d(.4365,-.38,.12),Gf.Vec3d(.4365,-.38,.416),Gf.Vec3d(1,0,0)).GetInverse())
under.GetAttribute('clippingRange').Set(Gf.Vec2f(.273,6.))
under.GetAttribute('focalLength').Set(45.)
viewport=get_active_viewport()
data=np.load(HERE/'A725_Forceps.npz')
r=data['rows']; hz=json.loads(str(data['params']))['hz']
forces=data['fullF'];rep=data['reports']
contacts=np.zeros((len(forces),2))
for k,path,n in rep:
 if '/A725Mounted/' in path: contacts[int(k),int('wedge' not in path)]+=float(n)
d=np.load(Path(__file__).resolve().with_name('Forceps_support.npz'))['instrument']
p=data['poses'][:,-1].astype(float)
x,y,z,w=p[:,3:].T
bottom=(np.column_stack([2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)])@d.T).min(1)+1000*(p[:,2]-.39215)
state={'playing':True,'t':0.,'speed':1.0,'loop':True}
def view(key):
 viewport.camera_path=Sdf.Path('/Views/'+key)
def seek(t,run=False):
 state.update(t=t,playing=run)
def draw(t):
 timeline.set_current_time(t)
 k=min(len(r)-1,round(t*120));j=round(t*hz)
 label=['Pre-shape','Approach','Pinch','Lift','Hold','Lower','Release','Retract'][np.searchsorted([1.15,1.94,2.58,3.36,4.8,5.78,6.15],t)]
 status.text=f'{label}    {t:4.2f} s   /   7.90 s'
 level.text=f'Lowest point above tray    {bottom[k]:.2f} mm'
 a,b=contacts[j]
 force.text=f'Nails  {a:.2f} N   |   Pads  {b:.2f} N'
 tray.text=f'Tray reaction    {np.linalg.norm(forces[j,5]):.3f} N'
 touch.text='Fingertips    '+'  '.join('F'+str(i+1) for i,f in enumerate(forces[j,:5]) if np.linalg.norm(f)>.005)
def toggle():state.update(playing=not state['playing'])
def speed():state.update(speed=.22 if state['speed']>.3 else 1.0)
box=ui.Window('OpenArm | A725 | Forceps',width=304,height=340)
with box.frame:
 with ui.VStack(spacing=5):
  ui.Label('PHYSX REPLAY    /    7-DOF IK    /    62 g',height=22)
  status=ui.Label('',height=21)
  level=ui.Label('',height=20)
  ui.Label('Normal force by contact region',height=18)
  force=ui.Label('',height=19)
  tray=ui.Label('',height=18)
  touch=ui.Label('',height=18)
  with ui.HStack(height=26,spacing=4):
   ui.Button('Replay',clicked_fn=lambda:seek(0.,True))
   ui.Button('Pause / Play',clicked_fn=toggle)
   ui.Button('Slow / 1x',clicked_fn=speed)
  with ui.HStack(height=26,spacing=4):
   for name,t in [('Pinch',2.44),('Lift',3.0),('Hold',4.15),('Release',6.18)]:
    ui.Button(name,clicked_fn=lambda a=t:seek(a))
  with ui.HStack(height=25,spacing=4):
   for name in ['Arm','Hand','Grip','End']:
    ui.Button(name,clicked_fn=lambda a=name:view(a))
  with ui.HStack(height=25,spacing=4):
   for name in ['Contact','Side','Under']:
    ui.Button(name,clicked_fn=lambda a=name:view(a))
def ticks(n):
 for _ in range(n):app.update()
view('Grip');draw(4.0);ticks(28)
print('VIEW_READY',flush=True)
view('Grip');seek(0.,True)
last=time.monotonic()
while app.is_running():
 now=time.monotonic()
 if state['playing']:
  state['t']+=state['speed']*min(.075,now-last)
  if state['t']>7.9:
   if once:
    print('REPLAY_COMPLETE',flush=True)
    break
   seek(0.,True)
 last=now
 if not timeline.is_playing():
  draw(state['t'])
 else:
  state.update(t=timeline.get_current_time(),playing=False)
 app.update()
app.close()
