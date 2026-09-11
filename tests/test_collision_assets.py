#!/usr/bin/env python3
"""离线独立核对 XML 尺寸/变换及破坏 mesh URI 后的实际运行；仅使用标准库。"""
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

def mm(a,b):return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def mv(a,v):return [sum(a[i][k]*v[k] for k in range(3)) for i in range(3)]
def origin(node):
    if node is None:xyz=[0.]*3;r=p=y=0.
    else:
        xyz=list(map(float,node.get('xyz','0 0 0').split()));r,p,y=map(float,node.get('rpy','0 0 0').split())
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return xyz,[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
def quaternion_matrix(q):
    x,y,z,w=q
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
root=Path(sys.argv[1]);program=Path(sys.argv[2])
sc=root/'models/fr3/generated/fr3_sc.urdf'
config=json.loads((root/'config/fr3/collision_model.yaml').read_text());xml=ET.parse(sc).getroot()
assert hashlib.sha256(sc.read_bytes()).hexdigest()==config['source']['generated_sc_urdf_sha256']
assert config['source']['safety_inflation_m']==.03
srdf=root/'models/fr3/generated/fr3.srdf'
assert srdf.is_file() and not srdf.is_symlink()
srdf_hash=hashlib.sha256(srdf.read_bytes()).hexdigest()
pair_config=json.loads((root/'config/fr3/collision_pairs.yaml').read_text())
assert pair_config['source']['srdf_sha256']==srdf_hash
assert pair_config['source']['type']=='official_srdf'
for name in ['model_manifest.yaml','collision_model_manifest.yaml']:
    manifest={key:json.loads(value) for key,value in (line.split(': ',1) for line in (root/'models/fr3'/name).read_text().splitlines() if line)}
    assert manifest['srdf_sha256']==srdf_hash
    assert manifest['self_collision_semantics']=='official_generated_srdf'
print('SRDF regular file, both manifests and pair provenance hashes: PASS')
max_position=max_rotation=0.
for p in config['collision_objects']:
    name,kind,index=p['id'].rsplit('_',2);index=int(index)
    link=xml.find(f"link[@name='{name}']");collision=link.findall('collision')[index]
    joint=xml.find(f"joint[@name='{name}_joint']")
    assert p['owner_link']==joint.find('parent').get('link')==p['frame']
    shape=collision.find('geometry')[0];assert shape.tag==kind==p['type']
    assert float(shape.get('radius'))==p['radius']
    if kind=='cylinder':assert float(shape.get('length'))==p['length']
    a,A=origin(joint.find('origin'));b,B=origin(collision.find('origin'));v=mv(A,b);expected=[a[i]+v[i] for i in range(3)]
    actual_R=quaternion_matrix(p['local_orientation_xyzw']);expected_R=mm(A,B)
    max_position=max(max_position,max(abs(x-y) for x,y in zip(expected,p['local_position'])))
    max_rotation=max(max_rotation,max(abs(actual_R[i][j]-expected_R[i][j]) for i in range(3) for j in range(3)))
assert max_position<1e-12 and max_rotation<1e-12
print('Independent XML -> YAML transform check:',max_position,max_rotation,'PASS')
with tempfile.TemporaryDirectory(prefix='fr3-no-mesh-') as directory:
    target=Path(directory)
    for path in ['config/fr3/robot.yaml','config/fr3/collision_model.yaml','config/fr3/collision_pairs.yaml','models/fr3/generated/fr3.urdf']:
        dest=target/path;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(root/path,dest)
    urdf=target/'models/fr3/generated/fr3.urdf';tree=ET.parse(urdf)
    meshes=tree.findall('.//mesh');assert len(meshes)>0
    for mesh in meshes:mesh.set('filename','/nonexistent_phase3_mesh/invalid.stl')
    tree.write(urdf)
    completed=subprocess.run([str(program),str(target)],cwd='/tmp',env={'PATH':'/usr/bin:/bin','LANG':'C.UTF-8'},text=True,capture_output=True,check=True,timeout=30)
    assert 'Runtime mesh loading: NO' in completed.stdout
    print('Relocated YAML+URDF, broken',len(meshes),'mesh URIs, no ROS/cache environment: PASS')
