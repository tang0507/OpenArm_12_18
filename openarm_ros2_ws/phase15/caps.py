"""Provisional *subtraction* only. Neither cap material nor its inclusion in
the nominal V2 link aggregate has been measured. Replace with measured kg."""
from pathlib import Path
import csv
import json
from xml.etree import ElementTree as E
import numpy as np
import trimesh

WS=Path(__file__).resolve().parents[1]


def subtract(r, measured_kg=None):
    dae=WS/'src/openarm_description/assets/arm/openarm_v2.0/meshes/visual/link4.dae'
    tree=E.parse(dae)
    assert tree.find('.//{*}unit').get('meter')=='1'
    assert all(np.allclose(np.fromstring(x.text,sep=' '),np.eye(4).ravel()) for x in tree.findall('.//{*}matrix'))
    # J1-J2 cover density is a sensitivity proxy only.
    rho={float(x[26])*1e6 for x in csv.reader((WS/'log/phase15/cad/tree.tsv').open(),delimiter='\t') if int(x[0]) in (45,46)}
    assert rho=={1000.}
    caps=[]
    for g in tree.findall('.//{*}geometry'):
        if g.get('name') not in ('link4_03','link4_04'):continue
        data={a.get('id'):a.text for a in g.findall('.//{*}float_array')}
        v=np.fromstring(data[g.get('id')+'-positions-array'],sep=' ').reshape(-1,3)
        f=g.find('{*}mesh/{*}triangles')
        idx=np.fromstring(f.find('{*}p').text,dtype=int,sep=' ').reshape(-1,len(f.findall('{*}input')))
        m=trimesh.Trimesh(v,idx[:,0].reshape(-1,3))
        assert m.is_volume and np.min(np.abs(v[:,1]))>.033
        m.density=next(iter(rho)) if measured_kg is None else measured_kg[g.get('name')]/m.volume
        caps.append(m)
    assert len(caps)==2
    def shift(x):return (x@x)*np.eye(3)-np.outer(x,x)
    report=dict(source='J1-J2 cover density proxy; assumes V2 nominal includes both side caps',
                measured_kg=measured_kg,parts=[dict(volume_m3=m.volume,com_m=m.center_mass.tolist(),mass_kg=m.mass) for m in caps])
    for side in ('right','left'):
        node=r.find(f"link[@name='openarm_{side}_link4']/inertial")
        report[side+'_original']=E.tostring(node,encoding='unicode')
        mass=node.find('mass')
        o=node.find('origin')
        I=node.find('inertia')
        assert np.allclose(np.fromstring(o.get('rpy'),sep=' '),0)
        c=np.fromstring(o.get('xyz'),sep=' ')
        mi=float(mass.get('value'))
        mnew=mi-sum(m.mass for m in caps)
        tensor=np.array([[float(I.get('i'+''.join(sorted((a,b))))) for a in 'xyz'] for b in 'xyz'])
        # The pair is nearly mirror symmetric. Mirror the two actual mesh contributions.
        S=np.diag([1.,1. if side=='right' else -1.,1.])
        cnew=(mi*c-sum(m.mass*S@m.center_mass for m in caps))/mnew
        updated=tensor+mi*shift(c)-mnew*shift(cnew)-sum(S@(m.moment_inertia+m.mass*shift(m.center_mass))@S for m in caps)
        vals=np.linalg.eigvalsh(updated)
        assert mnew>0 and vals.min()>0 and vals[-1]<sum(vals[:2])
        for i,a in enumerate('xyz'):
            for j,b in enumerate('xyz'):
                if j>=i:I.set('i'+a+b,str(updated[i,j]))
        mass.set('value',str(mnew))
        o.set('xyz',' '.join(map(str,cnew)))
        report[side+'_estimated']=E.tostring(node,encoding='unicode')
    (WS/'evidence/phase15/elbow.json').write_text(json.dumps(report,indent=2)+'\n')
