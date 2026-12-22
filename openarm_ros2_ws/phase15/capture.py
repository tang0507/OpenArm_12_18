"""Save only the named simulation window. Requires the local X11 display."""
from pathlib import Path
import subprocess
import re
import sys
import time
from PyQt5.QtWidgets import QApplication
import ctypes as c

kind,dest = sys.argv[1:]
assert kind in ('rviz','isaac')
assert dest.endswith('.png') and Path(dest).resolve().is_relative_to(Path('evidence').resolve())
app=QApplication([])
rows=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
regex=r'(?:bimanual.rviz|openarm_ik_view).*RViz' if kind=='rviz' else r'Isaac Sim Python 6\.0\.1'
ids=[int(row.split()[0],16) for row in rows.splitlines() if re.search(regex,row,re.I) and '0x' in row]
if len(ids)!=1:
    print([r.strip()[:155] for r in rows.splitlines() if re.search('rviz2|Isaac Sim Python',r,re.I)][:8])
    raise ValueError((kind,ids))
lib=c.CDLL('libX11.so.6')
lib.XOpenDisplay.restype=c.c_void_p
d=c.c_void_p(lib.XOpenDisplay(None))
# Ask the WM to activate the client even if its decoration has a separate XID.
lib.XDefaultRootWindow.restype=c.c_ulong
root=c.c_ulong(lib.XDefaultRootWindow(d))
lib.XInternAtom.restype=c.c_ulong
atom=lib.XInternAtom(d,b'_NET_ACTIVE_WINDOW',0)
event=(c.c_long*24)()
event[0]=33
event[3]=d.value
event[4]=ids[0]
event[5]=atom
event[6]=32
event[7]=2
lib.XSendEvent(d,root,0,(1<<20)|(1<<19),c.byref(event))
lib.XRaiseWindow(d,c.c_ulong(ids[0]))
lib.XFlush(d)
time.sleep(.65)
shot=app.primaryScreen().grabWindow(ids[0])
if shot.width()<500 or shot.height()<400 or not shot.save(dest):
    raise RuntimeError('Window capture failed')
print(kind,shot.size(),dest)
