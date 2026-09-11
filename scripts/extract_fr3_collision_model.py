#!/usr/bin/env python3
"""离线提取官方 coarse primitives；仅使用标准库，合并 fixed transform，绝不加载 mesh。"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

SHA = '7aeeddc449edf8d62b594f9e36a81da53e7796f9'

def multiply(a, b):
    x,y,z,w=a; X,Y,Z,W=b
    return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]

def rotate(q, v):
    return multiply(multiply(q, list(v)+[0.0]), [-q[0],-q[1],-q[2],q[3]])[:3]

def origin(node):
    if node is None: return [0.0]*3, [0.0,0.0,0.0,1.0]
    xyz=[float(x) for x in node.get('xyz','0 0 0').split()]
    r,p,y=[float(x)/2 for x in node.get('rpy','0 0 0').split()]
    quat=multiply(multiply([0,0,math.sin(y),math.cos(y)], [0,math.sin(p),0,math.cos(p)]), [math.sin(r),0,0,math.cos(r)])
    if len(xyz)!=3 or not all(math.isfinite(x) for x in xyz+quat): raise ValueError('Invalid origin')
    return xyz,quat

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent.parent)
    args=parser.parse_args(); project=args.project.resolve()
    upstream=project/'.cache/franka_description/franka_description'
    actual=subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip()
    if actual!=SHA: raise ValueError('Unexpected upstream SHA')
    if subprocess.check_output(['git','-C',str(upstream),'status','--porcelain'],text=True).strip(): raise ValueError('Dirty upstream')
    urdf=project/'models/fr3/generated/fr3_sc.urdf'; root=ET.parse(urdf).getroot()
    default=ET.parse(upstream/'robots/fr3/fr3.urdf.xacro').getroot().find("{http://www.ros.org/wiki/xacro}arg[@name='safety_distance']")
    inflation=float(default.get('default'))
    if inflation!=0.03: raise ValueError('Review changed upstream safety inflation')
    primitives=[]; owners=set(); parent_joints={j.find('child').get('link'):j for j in root.findall('joint')}
    for link in root.findall('link'):
        name=link.get('name')
        if not name.endswith('_sc'): continue
        owner=name[:-3]; owners.add(owner); joint=parent_joints[name]
        if joint.get('type')!='fixed' or joint.find('parent').get('link')!=owner: raise ValueError('Unexpected coarse parent')
        pos,quat=origin(joint.find('origin'))
        for index,collision in enumerate(link.findall('collision')):
            geometry=list(collision.find('geometry'))
            if len(geometry)!=1 or geometry[0].tag not in ('sphere','cylinder'): raise ValueError('Only official sphere/cylinder supported')
            shape=geometry[0]; local,q=origin(collision.find('origin')); delta=rotate(quat,local)
            item=dict(id=f'{name}_{shape.tag}_{index}',owner_link=owner,frame=owner,type=shape.tag,
                      local_position=[pos[i]+delta[i] for i in range(3)],local_orientation_xyzw=multiply(quat,q),radius=float(shape.get('radius')))
            if shape.tag=='cylinder': item['length']=float(shape.get('length'))
            if item['radius']<=0 or item.get('length',1)<=0: raise ValueError('Invalid geometry')
            primitives.append(item)
    if len(primitives)!=30 or len(owners)!=8: raise ValueError('Unexpected fixed-version primitive inventory')
    source=dict(robot='fr3',upstream_tag='2.9.0',upstream_commit=SHA,
                generated_sc_urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),coarse_geometry=True,mesh_geometry=False,safety_inflation_m=inflation)
    adjacent=[]
    for joint in root.findall('joint'):
        a=joint.find('parent').get('link'); b=joint.find('child').get('link')
        if a in owners and b in owners:
            adjacent.append(dict(link_a=a,link_b=b,reason='directly connected kinematic neighbors'))
    # JSON 是 YAML 1.2 的子集，不为离线工具引入 PyYAML/Conda。
    output=project/'config/fr3'; output.mkdir(parents=True,exist_ok=True)
    (output/'collision_model.yaml').write_text(json.dumps(dict(source=source,collision_objects=primitives),indent=2)+'\n')
    (output/'collision_pairs.yaml').write_text(json.dumps(dict(disabled_pairs=adjacent),indent=2)+'\n')
    print('Official safety inflation:',inflation,'m')
    print('Primitives:',len(primitives),'spheres:',sum(p['type']=='sphere' for p in primitives),'cylinders:',sum(p['type']=='cylinder' for p in primitives))
    print('SC URDF SHA256:',source['generated_sc_urdf_sha256'])
    print('Disabled owner pairs:',len(adjacent),'(direct neighbors only)')

if __name__=='__main__': main()
