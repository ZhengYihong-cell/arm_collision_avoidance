#!/usr/bin/env python3
"""离线从官方 generated SRDF 提取禁用对；保留完整范围、reason 和可追溯哈希。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

TAG = '2.9.0'
COMMIT = '7aeeddc449edf8d62b594f9e36a81da53e7796f9'


def extract_pairs(srdf):
    """使用 ElementTree 解析真实 XML；不读取碰撞结果或猜测相邻关系。"""
    root = ET.parse(srdf).getroot()
    if root.tag != 'robot' or root.get('name') != 'fr3':
        raise ValueError('Expected official fr3 SRDF')
    pairs = {}
    for node in root.findall('disable_collisions'):
        a, b, reason = (node.get(key, '') for key in ('link1', 'link2', 'reason'))
        if not a or not b or not reason or a == b:
            raise ValueError('Invalid disable_collisions entry')
        key = tuple(sorted((a, b)))
        if key in pairs:
            raise ValueError('Duplicate canonical SRDF pair: ' + repr(key))
        pairs[key] = reason
    if not pairs:
        raise ValueError('SRDF has no disable_collisions entries')
    return [dict(link_a=a, link_b=b, reason=reason)
            for (a, b), reason in sorted(pairs.items())]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parent.parent)
    parser.add_argument('--input', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    project = args.project.resolve()
    srdf = (args.input or project / 'models/fr3/generated/fr3.srdf').resolve()
    output = (args.output or project / 'config/fr3/collision_pairs.yaml').resolve()
    pairs = extract_pairs(srdf)
    source = dict(type='official_srdf', robot='fr3', upstream_tag=TAG,
                  upstream_commit=COMMIT, srdf_path=os.path.relpath(srdf, output.parent),
                  srdf_sha256=hashlib.sha256(srdf.read_bytes()).hexdigest())
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(dict(source=source, disabled_pairs=pairs), indent=2) + '\n')
    print('Official generated SRDF:', srdf)
    print('SRDF SHA256:', source['srdf_sha256'])
    print('Official disable_collisions entries:', len(pairs))
    print('Pair semantics: official_srdf; all owners retained, canonical A/B and original reasons')


if __name__ == '__main__':
    main()
