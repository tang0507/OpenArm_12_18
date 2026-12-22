"""Generate an independent, relocatable xacro from the expanded stock V2 tree."""
from xml.etree import ElementTree as E
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
from model import build_robot, PALM, LEFT_PALM
from collision_guard import origin

lab=Path(__file__).resolve().parents[1]/'src/openarm_custom_ik/lab'
cfg=json.loads((lab/'geometry.json').read_text())
uri='package://openarm_custom_ik/lab/meshes/'


def vec(values):
    return ' '.join(format(x,'.15g') for x in values)


def fixed(r,name,parent,p,rpy='0 0 0'):
    link=E.SubElement(r,'link',name=name)
    j=E.SubElement(r,'joint',name=name+'_joint',type='fixed')
    E.SubElement(j,'parent',link=parent)
    E.SubElement(j,'child',link=name)
    E.SubElement(j,'origin',xyz=vec(p),rpy=rpy)
    return link


def visual(l,part,color):
    v=E.SubElement(l,'visual')
    E.SubElement(E.SubElement(v,'geometry'),'mesh',filename=uri+part['visual'])
    E.SubElement(E.SubElement(v,'material',name='lab_'+l.get('name')),'color',rgba=color+' 1')


def write(r,path):
    E.indent(r)
    E.ElementTree(r).write(lab/path,encoding='utf-8',xml_declaration=True)


def main():
    r,_=build_robot(mock=False)
    r.set('xmlns:xacro','http://www.ros.org/wiki/xacro')
    r.set('name','openarm_lab')
    active=set(cfg['parts'])|{'world',PALM,LEFT_PALM,'openarm_body_arm_origin'}
    for j in list(r.findall('joint')):
        if j.find('child').get('link') not in active:r.remove(j)
    for l in list(r.findall('link')):
        name=l.get('name')
        if name not in active:
            r.remove(l)
            continue
        if name not in cfg['parts']:continue
        part=cfg['parts'][name]
        for el in list(l):
            if el.tag!='inertial' or name.endswith('ee_base_link'):l.remove(el)
        visual(l,part,'0.56 0.60 0.66' if 'ee_base' in name else '0.19 0.215 0.25')
        for i,c in enumerate(part['collision']):
            col=E.SubElement(l,'collision',name=name+'_'+str(i))
            E.SubElement(E.SubElement(col,'geometry'),'mesh',filename=uri+c)
    for s,tool in cfg['flanges'].items():
        name='openarm_'+s+'_ee_base_link'
        r.find(f"joint[@name='openarm_{s}_base_link_mount_joint']/origin").set('xyz',vec(cfg['mounts'][s]))
        l=r.find(f"link[@name='{name}']")
        mass=E.SubElement(l,'inertial')
        E.SubElement(mass,'origin',xyz=vec(tool['com_m']),rpy='0 0 0')
        E.SubElement(mass,'mass',value=str(tool['mass_kg']))
        I=tool['inertia_kg_m2']
        E.SubElement(mass,'inertia',**{'i'+a+b:str(I[i][j]) for i,a in enumerate('xyz')
                                      for j,b in enumerate('xyz') if j>=i})
        T=np.array(tool['T_J7_F'])
        fixed(r,'openarm_'+s+'_flange',name,T[:3,3],vec(Rotation.from_matrix(T[:3,:3]).as_euler('xyz')))
    from caps import subtract
    subtract(r)
    env=E.Element('robot',{'xmlns:xacro':'http://www.ros.org/wiki/xacro'})
    for n,color in [('optical_table','0.31 0.35 0.39'),('mount_plate','0.61 0.64 0.68')]:
        part=cfg['parts'][n]
        l=fixed(env,n,'world',part['center'])
        visual(l,part,color)
        E.SubElement(E.SubElement(E.SubElement(l,'collision',name=n+'_box'),'geometry'),'box',size=vec(part['size']))
    E.SubElement(r,'xacro:include',filename='environment.xacro')
    write(env,'environment.xacro')
    write(r,'openarm_lab.urdf.xacro')


if __name__=='__main__':main()
