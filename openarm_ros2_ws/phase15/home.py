"""Apply the confirmed mount-only translation to the original regression targets."""
from pathlib import Path
import json
import sys
from geometry_msgs.msg import Point
import numpy as np

LAB = '--lab' in sys.argv
right = np.array([.2, -152.348, 214.4])
left = np.array([.2, 151.35, 213.4])
folder = 'log/'
if LAB:
    path=Path(__file__).resolve().parents[1]/'src/openarm_custom_ik/lab/geometry.json'
    cfg=json.loads(path.read_text())
    right += np.array(cfg['delta_m']['right'])*1000
    left += np.array(cfg['delta_m']['left'])*1000
    folder='evidence/phase15/'


def point(start,dz=0.,dx=0.,meters=False):
    x,y,z=(start+[dx,0.,dz])/(1000. if meters else 1.)
    return Point(x=x,y=y,z=z)
