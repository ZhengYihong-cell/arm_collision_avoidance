#!/usr/bin/env bash
set -euo pipefail
MODE="${1:-}"
[[ $# -le 1 && ( -z "$MODE" || "$MODE" == --with-sc ) ]] || { echo 'Usage: fetch_fr3_model.sh [--with-sc]' >&2; exit 1; }

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
CACHE_DIR="$PROJECT_ROOT/.cache/franka_description"
# 官方 create_urdf.py 检查物理目录名必须为 franka_description，不能使用 upstream 作为末级名。
UPSTREAM_DIR="$CACHE_DIR/franka_description"
CACHE_PREFIX="$PROJECT_ROOT/.cache/fr3_xacro_prefix"
UPSTREAM_URL="https://github.com/frankarobotics/franka_description.git"
UPSTREAM_TAG="2.9.0"
EXPECTED_SHA="7aeeddc449edf8d62b594f9e36a81da53e7796f9"
mkdir -p "$CACHE_DIR"
if [[ ! -e "$UPSTREAM_DIR" && -d "$CACHE_DIR/upstream/.git" ]]; then
    mv -- "$CACHE_DIR/upstream" "$UPSTREAM_DIR"
fi
if [[ -e "$UPSTREAM_DIR" ]]; then
    [[ -d "$UPSTREAM_DIR/.git" ]] || { echo 'ERROR: Invalid upstream cache.' >&2; exit 1; }
    [[ "$(git -C "$UPSTREAM_DIR" remote get-url origin)" == "$UPSTREAM_URL" ]] || {
        echo 'ERROR: Upstream origin differs from the approved repository.' >&2; exit 1;
    }
    [[ -z "$(git -C "$UPSTREAM_DIR" status --porcelain)" ]] || {
        echo 'ERROR: Upstream has local changes; refusing to overwrite.' >&2; exit 1;
    }
    git -C "$UPSTREAM_DIR" fetch --depth 1 origin tag "$UPSTREAM_TAG"
else
    git clone --depth 1 --branch "$UPSTREAM_TAG" "$UPSTREAM_URL" "$UPSTREAM_DIR"
fi
UPSTREAM_SHA="$(git -C "$UPSTREAM_DIR" rev-parse "refs/tags/${UPSTREAM_TAG}^{commit}")"
[[ "$UPSTREAM_SHA" == "$EXPECTED_SHA" ]] || {
    printf 'ERROR: Unexpected tag SHA: %s\n' "$UPSTREAM_SHA" >&2; exit 1;
}
git -C "$UPSTREAM_DIR" checkout --detach "$UPSTREAM_SHA"
printf '%s\n' "$UPSTREAM_SHA" > "$CACHE_DIR/upstream_commit.txt"
printf 'Official tag: %s\nFull SHA: %s\n' "$UPSTREAM_TAG" "$UPSTREAM_SHA"

# 所有 ROS 环境仅在干净子进程中生效；始终使用系统 Python，不读写 Conda 配置。
/usr/bin/env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH -u AMENT_PREFIX_PATH \
    -u CMAKE_PREFIX_PATH -u COLCON_PREFIX_PATH PATH=/usr/bin:/bin \
    /bin/bash --noprofile --norc -s -- "$UPSTREAM_DIR" "$CACHE_PREFIX" "$MODE" <<'GENERATOR'
set -euo pipefail
upstream_dir="$1"
cache_prefix="$2"
mode="$3"
# ROS setup 脚本本身会读取可能未定义的变量，临时关闭 nounset，仅作用于本子进程。
set +u
source /opt/ros/humble/setup.bash
set -u
[[ "$(command -v xacro)" == /opt/ros/humble/bin/xacro ]] || {
    echo 'ERROR: Expected the system Humble xacro.' >&2; exit 1;
}
command -v xacro
if ! xacro --version; then
    echo 'NOTE: This xacro CLI has no --version option; checking installed package and module.'
    dpkg-query -W ros-humble-xacro
fi
/usr/bin/python3 -c 'import xacro; print("xacro python module: OK", xacro.__file__)'
mkdir -p "$cache_prefix/share/ament_index/resource_index/packages"
: > "$cache_prefix/share/ament_index/resource_index/packages/franka_description"
if [[ -e "$cache_prefix/share/franka_description" && ! -L "$cache_prefix/share/franka_description" ]]; then
    echo 'ERROR: Refusing to replace a non-symlink package directory.' >&2; exit 1
fi
ln -sfn -- "$upstream_dir" "$cache_prefix/share/franka_description"
export AMENT_PREFIX_PATH="$cache_prefix:${AMENT_PREFIX_PATH:-}"
/usr/bin/python3 - "$upstream_dir" "$cache_prefix" <<'CHECK_INDEX'
import sys
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
actual=Path(get_package_share_directory('franka_description'))
expected=Path(sys.argv[2])/'share/franka_description'
if actual != expected or actual.resolve() != Path(sys.argv[1]).resolve():
    raise SystemExit('ERROR: ament index does not resolve to the verified checkout')
print('Temporary package share:', actual)
print('Resolved official checkout:', actual.resolve())
CHECK_INDEX
cd -- "$upstream_dir"
args=(--no-ee --no-prefix)
if [[ "$mode" == --with-sc ]]; then args+=(--with-sc); fi
/usr/bin/python3 scripts/create_urdf.py "${args[@]}" fr3
test -s urdfs/fr3.urdf
test -s urdfs/fr3.srdf
GENERATOR

# 只解析 XML 验证结构和版本特征，不修改官方输出，也不加载任何 mesh 或碰撞对象。
/usr/bin/python3 - "$UPSTREAM_DIR" "$PROJECT_ROOT" "$UPSTREAM_SHA" "$MODE" <<'VALIDATE'
import sys,hashlib,shutil,json,datetime
from pathlib import Path
import xml.etree.ElementTree as ET
upstream,project=map(Path,sys.argv[1:3]); sha=sys.argv[3]; with_sc=sys.argv[4]=="--with-sc"
srdf_source=upstream/'urdfs/fr3.srdf'
srdf_root=ET.parse(srdf_source).getroot()
if srdf_root.tag!='robot' or srdf_root.get('name')!='fr3' or not srdf_root.findall('disable_collisions'):
    raise SystemExit('ERROR: Invalid official generated SRDF')
source=upstream/'urdfs/fr3.urdf'
root=ET.parse(source).getroot()
if root.tag!='robot' or root.get('name')!='fr3': raise SystemExit('ERROR: Expected robot fr3')
links=[x.get('name') for x in root.findall('link')]
joints=root.findall('joint')
active=[j.get('name') for j in joints if j.get('type')!='fixed']
expected=[f'joint{i}' for i in range(1,8)]
if active!=expected or any(j.get('type')!='revolute' for j in joints if j.get('name') in active):
    raise SystemExit(f'ERROR: Unexpected active joints: {active}')
if not set(f'link{i}' for i in range(9)).issubset(links): raise SystemExit('ERROR: Missing link0..link8')
if root.findall('.//gazebo') or root.findall('.//ros2_control') or 'world' in links:
    raise SystemExit('ERROR: Unexpected Gazebo/world/control structure')
if any((not with_sc and '_sc' in name) or 'hand' in name or 'finger' in name for name in links+active):
    raise SystemExit('ERROR: Unexpected self-collision/hand structure')
for joint in joints:
    parent=joint.find('parent').get('link');child=joint.find('child').get('link')
    if parent not in links or child not in links: raise SystemExit('ERROR: Invalid joint endpoints')
    print('Joint:',joint.get('name'),joint.get('type'),parent,'->',child)
print('Robot:',root.get('name'));print('Links:',', '.join(links));print('Active joints:',', '.join(active))
filename='fr3_sc.urdf' if with_sc else 'fr3.urdf'
if with_sc and set(x for x in links if x.endswith('_sc')) != {f'link{i}_sc' for i in range(8)}: raise SystemExit('ERROR: Unexpected coarse links')
target=project/'models/fr3/generated'/filename;target.parent.mkdir(parents=True,exist_ok=True)
shutil.copyfile(source,target)
srdf_target=project/'models/fr3/generated/fr3.srdf'
if srdf_target.is_symlink(): raise SystemExit('ERROR: SRDF must be a regular file')
shutil.copyfile(srdf_source,srdf_target)
srdf_digest=hashlib.sha256(srdf_target.read_bytes()).hexdigest()
print('Generated SRDF SHA256:',srdf_digest)
digest=hashlib.sha256(target.read_bytes()).hexdigest()
print('Generated URDF SHA256:',digest)
metadata={'robot':'fr3','hardware_name':'Arm3R','upstream_repository':'https://github.com/frankarobotics/franka_description.git',
          'upstream_tag':'2.9.0','upstream_commit':sha,'generated_urdf':'generated/'+filename,'urdf_sha256':digest,
          'end_effector':False,'prefix':False,'self_collision_geometry':with_sc,'gazebo':False,'ros2_control':False,
          'generated_at_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
          'generation_method':'official scripts/create_urdf.py --no-ee --no-prefix '+('--with-sc ' if with_sc else '')+'fr3',
          'xacro_executable':'/opt/ros/humble/bin/xacro','ros_runtime_dependency':False,
          'generated_srdf':'generated/fr3.srdf','srdf_sha256':srdf_digest,
          'self_collision_semantics':'official_generated_srdf'}
# JSON 标量也是合法 YAML；避免为生成工具添加 PyYAML 或任何 Conda 依赖。
manifest=''.join(k+': '+json.dumps(v,ensure_ascii=False)+'\n' for k,v in metadata.items())
(project/'models/fr3'/('collision_model_manifest.yaml' if with_sc else 'model_manifest.yaml')).write_text(manifest)
# 两个 manifest 指向同一官方 SRDF；只更新相关语义字段，保留各自 URDF 的哈希和生成记录。
for name in ['model_manifest.yaml','collision_model_manifest.yaml']:
    existing=project/'models/fr3'/name
    if existing.exists():
        values={key:json.loads(value) for key,value in (line.split(': ',1) for line in existing.read_text().splitlines() if line)}
        values.update(generated_srdf='generated/fr3.srdf',srdf_sha256=srdf_digest,self_collision_semantics='official_generated_srdf')
        existing.write_text(''.join(key+': '+json.dumps(value,ensure_ascii=False)+'\n' for key,value in values.items()))
licences=project/'models/fr3/upstream';licences.mkdir(parents=True,exist_ok=True)
for name in ['LICENSE','NOTICE']:
    if (upstream/name).is_file():shutil.copyfile(upstream/name,licences/name)
VALIDATE
git -C "$UPSTREAM_DIR" diff --exit-code
[[ -z "$(git -C "$UPSTREAM_DIR" status --porcelain)" ]] || {
    echo 'ERROR: Official tracked sources changed during generation.' >&2; exit 1;
}
echo 'Official sources unchanged. Generated URDF is a standalone regular file.'

if [[ "$MODE" == --with-sc ]]; then
    /usr/bin/python3 "$PROJECT_ROOT/scripts/extract_fr3_collision_model.py" --project "$PROJECT_ROOT"
fi

/usr/bin/python3 "$PROJECT_ROOT/scripts/extract_fr3_collision_pairs.py" --project "$PROJECT_ROOT"
