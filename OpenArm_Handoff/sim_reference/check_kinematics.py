"""Kinematic reference from the A725 Isaac Sim pick. This program checks files only."""
from pathlib import Path
import csv, math
import numpy as np
from xml.etree import ElementTree
SOURCE=Path(__file__).with_name("sim_chain_only.urdf")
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




def check():
    with Path(__file__).with_name('A725_Forceps_IK.csv').open(encoding='utf-8-sig') as f:
        table=list(csv.DictReader(f))
    target=rotation([0,0,1],-math.pi/2)
    errors=[];angles=[];tracking=[]
    for row in table:
        xyz=np.array([float(row['palm_'+axis+'_mm']) for axis in 'xyz'])/1000
        q=np.deg2rad([float(row[f'J{k}_cmd_deg']) for k in range(1,8)])
        measured=np.deg2rad([float(row[f'J{k}_measured_deg']) for k in range(1,8)])
        if not (np.isfinite(q).all() and np.isfinite(measured).all() and np.isfinite(xyz).all()):
            raise ValueError('Non-finite reference sample')
        if np.any(q<limits[0,:,0]) or np.any(q>limits[0,:,1]):
            raise ValueError('Command outside simulation joint limits')
        p,R,_=kinematics(0,q)
        errors.append(float(np.linalg.norm(p-xyz)*1000))
        angles.append(float(np.rad2deg(np.linalg.norm(rotation_error(R,target)))))
        tracking.append(float(np.linalg.norm(kinematics(0,measured)[0]-xyz)*1000))
    print('Simulation only. No hardware access.')
    print('rows',len(table),'max FK error (mm)',round(max(errors),5),
          'max orientation error (deg)',round(max(angles),5))
    print('max simulated tracking error from recorded joints (mm)',round(max(tracking),5))
    if len(table)!=949 or max(errors)>.01 or max(angles)>.01:
        raise ValueError('Unexpected offline regression result')
if __name__=='__main__':
    check()
